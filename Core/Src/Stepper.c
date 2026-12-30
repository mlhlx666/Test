/**
  ******************************************************************************
  * @file    Stepper.c
  * @brief   TMC2209 + 42BYGH48S 剪叉升降驱动
  *
  * 实现思路
  * ---------------------------------------------------------------------------
  * 四个定时器都已被占用（TIM1/TIM2 编码器、TIM3 电机+舵机、TIM4 电机PWM），
  * 没有空闲 PWM 通道给 STEP 用。所以借用 **TIM4 的更新中断**（10kHz）当节拍器：
  *
  *   每 100us 中断一次 → 累计到半个脉冲周期就翻转一次 STEP
  *   步频 = 10kHz / (2 × 半周期计数值)
  *
  * 加减速：
  *   每 1ms 调整一次当前步频：
  *     - 没到目标频率 → 每 ms 加 RAMP_HZ
  *     - 剩余步数少于"半秒行程" → 每 ms 减 RAMP_HZ（梯形减速）
  *   这样剪叉启动/停止都不会猛顿，也不会丢步。
  *
  * 限位：
  *   PC13 = 上限位、PC14 = 下限位（低电平有效，内部上拉）。
  *   往某个方向走时碰到对应限位立即停。
  ******************************************************************************
  */
#include "Stepper.h"
#include "main.h"

/* ---------------- 引脚 ---------------- */
#define ST_STEP_PORT        GPIOB
#define ST_STEP_PIN         GPIO_PIN_4

#define ST_DIR_PORT         GPIOB
#define ST_DIR_PIN          GPIO_PIN_3

/* 细分选择：MS1=PC13、MS2=PC14（1/4：MS1 低、MS2 高） */
#define ST_MS1_PORT         GPIOC
#define ST_MS1_PIN          GPIO_PIN_13

#define ST_MS2_PORT         GPIOC
#define ST_MS2_PIN          GPIO_PIN_14

/* 限位开关（PC13/PC14 已被 MS 占用，限位暂时关闭） */
#define ST_UPPER_PORT       GPIOC
#define ST_UPPER_PIN        GPIO_PIN_13

#define ST_LOWER_PORT       GPIOC
#define ST_LOWER_PIN        GPIO_PIN_14

/* ---------------- 参数 ---------------- */
#define ST_TIMER_HZ         10000U      /* TIM4 更新频率 */
#define ST_MIN_HZ           120U        /* 起步/收尾的最低步频 */
#define ST_RAMP_HZ_PER_MS   80U         /* 每毫秒变化多少 Hz（起步更快） */
#define ST_CONTINUOUS       0xFFFFFFFFU /* 剩余步数 = 无限 */

/* ---------------- 状态 ---------------- */
static volatile uint8_t  s_run;         /* 1 = 正在输出脉冲 */
static volatile int8_t   s_dir;         /* +1 上 / -1 下 */
static volatile uint32_t s_remaining;   /* 剩余步数 */
static volatile uint16_t s_cur_hz;      /* 当前步频 */
static volatile uint16_t s_tgt_hz;      /* 目标步频 */
static volatile uint16_t s_half;        /* 半个脉冲周期 = 多少个 100us */
static volatile uint16_t s_cnt;         /* 当前半周期计数 */
static volatile uint8_t  s_level;       /* STEP 电平 */
static volatile uint16_t s_ms_cnt;      /* 1ms 计数器 */
static volatile uint32_t s_run_ms;      /* 连续运行时长（ms） */
static volatile uint16_t s_max_run_ms;  /* 超时上限，0 = 不限制 */
static volatile int8_t   s_run_dir;     /* 计时对应的方向 */
static volatile int32_t  s_pos;         /* 累计位置（步） */
static uint8_t  s_micro = 2U;            /* 0=1/8 1=1/2 2=1/4 3=1/16（默认 1/4） */

/* 命令编码 -> 实际写出的 MS 电平（实测这台模块的表和手册不一致，按实测校正）
 * 命令: 0=1/2  1=1/4  2=1/8  3=1/16
 * 实测速度顺序（快->慢）：1/8 > 1/16 > 1/4 > 1/2
 * 反推得到 hardware code：
 *   1/2  -> 00
 *   1/4  -> 11
 *   1/8  -> 10
 *   1/16 -> 01
 * 如果以后换了模块，改这张表即可。 */
static const uint8_t k_ms_hw[4] = { 0U, 3U, 2U, 1U };
static volatile uint32_t s_home_ms;     /* 回零计时（ms），0 = 不是回零模式 */
static volatile uint32_t s_home_limit;  /* 回零超时时间（ms） */

/* -------------------------------------------------------------------------- */
/*                              内部函数                                      */
/* -------------------------------------------------------------------------- */

/* 统一的 DIR 极性：s_dir > 0 = 上升（实测原来的接线是反的，这里翻转） */
static void stepper_write_dir(void)
{
    HAL_GPIO_WritePin(ST_DIR_PORT, ST_DIR_PIN,
                      (s_dir > 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void stepper_update_half(void)
{
    uint32_t hz = s_cur_hz;

    if (hz < ST_MIN_HZ)
    {
        hz = ST_MIN_HZ;
    }

    s_half = (uint16_t)(ST_TIMER_HZ / (2U * hz));

    if (s_half == 0U)
    {
        s_half = 1U;
    }
}

/* 每 100us 调用一次 */
static void stepper_tick(void)
{
    if (s_run == 0U)
    {
        return;
    }

#if STEPPER_USE_LIMITS
    /* 限位保护：往某个方向走时碰到对应开关立即停（低电平=碰到） */
    if ((s_dir > 0) && (HAL_GPIO_ReadPin(ST_UPPER_PORT, ST_UPPER_PIN) == GPIO_PIN_RESET))
    {
        s_run = 0U;
        TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
        return;
    }
    if ((s_dir < 0) && (HAL_GPIO_ReadPin(ST_LOWER_PORT, ST_LOWER_PIN) == GPIO_PIN_RESET))
    {
        s_run = 0U;
        TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
        return;
    }
#endif

    /* ---- 1ms 一次：更新加减速 ---- */
    s_ms_cnt++;
    if (s_ms_cnt >= 10U)
    {
        s_ms_cnt = 0U;

        /* 同方向连续运行超时保护：
         * 方向一变就重新计时；同方向超过 STEPPER_MAX_RUN_MS 就自动停。 */
        if (s_max_run_ms != 0U)
        {
            if (s_dir != s_run_dir)
            {
                s_run_dir = s_dir;
                s_run_ms  = 0U;
            }
            else
            {
                s_run_ms++;
                if (s_run_ms > s_max_run_ms)
                {
                    s_run = 0U;
                    TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
                    return;
                }
            }
        }

        if (s_cur_hz < s_tgt_hz)                    /* 加速 */
        {
            s_cur_hz = (uint16_t)(s_cur_hz + ST_RAMP_HZ_PER_MS);
            if (s_cur_hz > s_tgt_hz)
            {
                s_cur_hz = s_tgt_hz;
            }
        }
        else if ((s_remaining != ST_CONTINUOUS) &&
                 (s_remaining < (uint32_t)(s_cur_hz / 2U)))   /* 快到了：减速 */
        {
            if (s_cur_hz > (uint16_t)(ST_MIN_HZ + ST_RAMP_HZ_PER_MS))
            {
                s_cur_hz = (uint16_t)(s_cur_hz - ST_RAMP_HZ_PER_MS);
            }
            else
            {
                s_cur_hz = ST_MIN_HZ;
            }
        }
        else
        {
            /* 保持 */
        }

        stepper_update_half();

        /* 定时回零：超时就把当前位置清零 */
        if (s_home_ms != 0U)
        {
            s_home_ms++;
            if (s_home_ms >= s_home_limit)
            {
                s_run     = 0U;
                s_home_ms = 0U;
                s_pos     = 0;
                TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
                return;
            }
        }
    }

    /* ---- 输出脉冲 ---- */
    s_cnt++;
    if (s_cnt < s_half)
    {
        return;
    }
    s_cnt = 0U;

    s_level = (uint8_t)(s_level ^ 1U);
    HAL_GPIO_WritePin(ST_STEP_PORT, ST_STEP_PIN,
                      (s_level != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 上升沿算一步 */
    if (s_level != 0U)
    {
        s_pos += (int32_t)s_dir;

        if (s_remaining != ST_CONTINUOUS)
        {
            if (s_remaining > 0U)
            {
                s_remaining--;
            }
            if (s_remaining == 0U)
            {
                s_run = 0U;                         /* 走完自动停 */
                TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
            }
        }
    }
}

/* TIM4 更新中断：10kHz，借来当步进节拍 */
void TIM4_IRQHandler(void)
{
    if ((TIM4->SR & TIM_SR_UIF) != 0U)
    {
        TIM4->SR = (uint32_t)~TIM_SR_UIF;           /* 清标志 */
        stepper_tick();
    }
}

/* -------------------------------------------------------------------------- */
/*                              对外接口                                      */
/* -------------------------------------------------------------------------- */

void Stepper_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* STEP / DIR：推挽输出 */
    gpio.Pin   = ST_STEP_PIN | ST_DIR_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(ST_STEP_PORT, ST_STEP_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ST_DIR_PORT, ST_DIR_PIN, GPIO_PIN_RESET);

#if STEPPER_MS_SOFT
    /* 软件切换细分：推挽输出，默认 1/4（按校准表 k_ms_hw[2] = 3，两个都高） */
    gpio.Pin   = ST_MS1_PIN | ST_MS2_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);

    HAL_GPIO_WritePin(ST_MS1_PORT, ST_MS1_PIN,
                      ((k_ms_hw[2] & 1U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ST_MS2_PORT, ST_MS2_PIN,
                      ((k_ms_hw[2] & 2U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    /* 固定 1/4：只用内部上下拉，不占输出、不需要外部电阻
     *   MS1 = 输入下拉（低）
     *   MS2 = 输入上拉（高） */
    gpio.Pin  = ST_MS1_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin  = ST_MS2_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);
#endif

#if STEPPER_USE_LIMITS
    /* 限位开关：上拉输入（不接开关时为高，不会误触发） */
    gpio.Pin  = ST_UPPER_PIN | ST_LOWER_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);
#endif

    s_run       = 0U;
    s_dir       = 1;
    s_remaining = 0U;
    s_cur_hz    = ST_MIN_HZ;
    s_tgt_hz    = ST_MIN_HZ;
    s_cnt       = 0U;
    s_level     = 0U;
    s_ms_cnt    = 0U;
    s_pos       = 0;
    stepper_update_half();

    /* TIM4 已经在 Motor_Init 里以 10kHz 跑起来了；
     * 更新中断只在"正在走"时打开，空闲时不占 CPU */
    TIM4->SR = (uint32_t)~TIM_SR_UIF;

    HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

/**
  * @brief  切换细分（改变 MS1/MS2 电平）
  * @param  code 0=1/8  1=1/2  2=1/4  3=1/16
  * @note   必须先停止；切换后"每圈步数"变了，位置记录要重新回零
  */
void Stepper_SetMicrostep(uint8_t code)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t hw;

    if (code > 3U)
    {
        code = 3U;
    }

    hw = k_ms_hw[code];

    Stepper_Stop();
    HAL_Delay(20);

#if STEPPER_MS_SOFT
    /* 推挽输出：电平由 MCU 直接驱动，最可靠 */
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = ST_MS1_PIN;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = ST_MS2_PIN;
    HAL_GPIO_Init(GPIOC, &gpio);

    HAL_GPIO_WritePin(ST_MS1_PORT, ST_MS1_PIN,
                      ((hw & 1U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ST_MS2_PORT, ST_MS2_PIN,
                      ((hw & 2U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    /* 只改内部上下拉：需要高 -> 上拉，需要低 -> 下拉 */
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin  = ST_MS1_PIN;
    gpio.Pull = ((hw & 1U) != 0U) ? GPIO_PULLUP : GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin  = ST_MS2_PIN;
    gpio.Pull = ((hw & 2U) != 0U) ? GPIO_PULLUP : GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &gpio);
#endif

    s_micro = code;
    HAL_Delay(10);
}

uint8_t Stepper_GetMicrostep(void)
{
    return s_micro;
}

void Stepper_MoveBy(int32_t steps, uint16_t max_hz)
{
    if (steps == 0)
    {
        return;
    }

    if (max_hz < ST_MIN_HZ)
    {
        max_hz = ST_MIN_HZ;
    }

    s_dir = (steps > 0) ? 1 : -1;
    stepper_write_dir();

    s_home_ms   = 0U;
    s_remaining = (uint32_t)((steps > 0) ? steps : -steps);
    s_tgt_hz    = max_hz;
    s_run_ms    = 0U;
    s_run_dir   = s_dir;
    s_max_run_ms = STEPPER_MAX_RUN_MS;
    s_cur_hz    = ST_MIN_HZ;
    s_cnt       = 0U;
    s_level     = 0U;
    s_ms_cnt    = 0U;
    stepper_update_half();

    s_run = 1U;
    TIM4->DIER |= TIM_DIER_UIE;
}

void Stepper_Run(int8_t dir, uint16_t max_hz)
{
    if (dir == 0)
    {
        Stepper_Stop();
        return;
    }

    if (max_hz < ST_MIN_HZ)
    {
        max_hz = ST_MIN_HZ;
    }

    s_dir = (dir > 0) ? 1 : -1;
    stepper_write_dir();

    s_home_ms   = 0U;
    s_remaining = ST_CONTINUOUS;
    s_tgt_hz    = max_hz;
    s_run_ms    = 0U;
    s_run_dir   = s_dir;
    s_max_run_ms = STEPPER_MAX_RUN_MS;
    s_cur_hz    = ST_MIN_HZ;
    s_cnt       = 0U;
    s_level     = 0U;
    s_ms_cnt    = 0U;
    stepper_update_half();

    s_run = 1U;
    TIM4->DIER |= TIM_DIER_UIE;
}

void Stepper_Home(uint16_t hz, uint32_t timeout_ms)
{
    if (hz < ST_MIN_HZ)
    {
        hz = ST_MIN_HZ;
    }
    if (timeout_ms < 500U)
    {
        timeout_ms = 500U;
    }

    /* 向下走，靠机械底限位；走满 timeout 就认为到底了 */
    s_dir       = -1;
    stepper_write_dir();
    s_remaining = ST_CONTINUOUS;
    s_tgt_hz    = hz;
    s_cur_hz    = ST_MIN_HZ;
    s_cnt       = 0U;
    s_level     = 0U;
    s_ms_cnt    = 0U;
    s_home_ms   = 1U;
    s_home_limit = timeout_ms;
    s_run_ms    = 0U;
    s_run_dir   = s_dir;
    s_max_run_ms = 0U;        /* 回零不受超时限制 */
    stepper_update_half();

    s_run = 1U;
    TIM4->DIER |= TIM_DIER_UIE;
}

void Stepper_Stop(void)
{
    s_run       = 0U;
    TIM4->DIER &= (uint32_t)~TIM_DIER_UIE;
    s_remaining = 0U;
    HAL_GPIO_WritePin(ST_STEP_PORT, ST_STEP_PIN, GPIO_PIN_RESET);
}


uint8_t Stepper_IsBusy(void)
{
    return (uint8_t)(s_run != 0U);
}

int32_t Stepper_GetPos(void)
{
    return s_pos;
}
