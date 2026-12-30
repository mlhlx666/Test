/**
  ******************************************************************************
  * @file    motor.c
  * @brief   四路 MG310 电机驱动：4 路 PWM + 8 个方向脚 + 共用 STBY
  *
  * ---------------------------------------------------------------------------
  * PWM 分配（重要：RL 的 PWM 不在 PB0 上）
  * ---------------------------------------------------------------------------
  *     FL  PA6  TIM3_CH1
  *     FR  PA7  TIM3_CH2
  *     RL  PB8  TIM4_CH3     ← 原 PB0 实测无输出，换到空闲的 TIM4_CH3
  *     RR  PB1  TIM3_CH4
  *
  * 方向脚（每个电机 IN1/IN2）：
  *     FL  PB12/PB13    FR  PB14/PB15
  *     RL  PB10/PB11    RR  PB5 /PA12
  *     STBY 两片共用 PB9
  *
  * 驱动方式（TB6612FNG）：
  *     正转：IN1=1，IN2=0，PWMA=PWM
  *     反转：IN1=0，IN2=1，PWMA=PWM
  *     停止：IN1=0，IN2=0，PWMA=0（滑行）
  *     刹车：IN1=1，IN2=1，PWMA=0（Motor_BrakeAll）
  *
  * PWM 频率：8MHz / (PSC+1) / (ARR+1) = 8MHz / 8 / 100 = 10kHz
  *
  * 低速处理（见 app_config.h）：
  *   1) 死区补偿：用户速度 1~100% 映射到 MOTOR_MIN_DUTY~100% 占空比；
  *   2) 起步助推：从静止起步先给 100% 持续 MOTOR_KICK_MS，再落到目标占空比。
  *   每个电机独立维护助推状态，四个轮子互不影响。
  ******************************************************************************
  */
#include "motor.h"
#include "app_config.h"
#include "tim.h"

/* TIM3 由 CubeMX 初始化（CH1/CH2 已配好，CH4 在本文件补配），
 * TIM4 完全由本文件初始化，只用来给 RL 出 PWM。 */
static TIM_HandleTypeDef s_htim4;

/* 每个电机的硬件连接：定时器 + 通道 + IN1/IN2 方向脚 */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    GPIO_TypeDef      *in1_port;
    uint16_t           in1_pin;
    GPIO_TypeDef      *in2_port;
    uint16_t           in2_pin;
} MotorHW_t;

/* 顺序必须和 MotorID 一致：FL, FR, RL, RR */
static const MotorHW_t s_hw[MOTOR_COUNT] =
{
    { &htim3,   TIM_CHANNEL_1, MOTOR_FL_IN1_PORT, MOTOR_FL_IN1_PIN, MOTOR_FL_IN2_PORT, MOTOR_FL_IN2_PIN },
    { &htim3,   TIM_CHANNEL_2, MOTOR_FR_IN1_PORT, MOTOR_FR_IN1_PIN, MOTOR_FR_IN2_PORT, MOTOR_FR_IN2_PIN },
    { &s_htim4, TIM_CHANNEL_3, MOTOR_RL_IN1_PORT, MOTOR_RL_IN1_PIN, MOTOR_RL_IN2_PORT, MOTOR_RL_IN2_PIN },
    { &s_htim4, TIM_CHANNEL_4, MOTOR_RR_IN1_PORT, MOTOR_RR_IN1_PIN, MOTOR_RR_IN2_PORT, MOTOR_RR_IN2_PIN },
};

static int16_t  s_speed[MOTOR_COUNT];       /* 用户速度 -100 ~ +100 */
static uint8_t  s_kick[MOTOR_COUNT];        /* 1 = 该电机正在起步助推 */
static uint8_t  s_target[MOTOR_COUNT];     /* 目标占空比 */
static uint8_t  s_applied[MOTOR_COUNT];    /* 当前实际占空比（斜坡逼近 target） */
static uint32_t s_ramp_tick;              /* 上次斜坡更新的时刻 */


static uint32_t s_kick_start[MOTOR_COUNT];  /* 助推开始的 tick */

/* 单路占空比补偿（%）：某个通道的轮子天生偏慢时加一点，见 app_config.h */
static int8_t s_trim[MOTOR_COUNT] =
{
    MOTOR_TRIM_FL, MOTOR_TRIM_FR, MOTOR_TRIM_RL, MOTOR_TRIM_RR
};

/* 速度环（PID）输出的占空比修正，由 sync.c 每 50ms 更新一次 */
static int8_t s_pid[MOTOR_COUNT];

/* -------------------------------------------------------------------------- */
/*                              内部工具                                      */
/* -------------------------------------------------------------------------- */

/* 用户速度百分比 -> 实际 PWM 占空比（死区补偿） */
static uint8_t motor_duty_from_speed(uint8_t pct)
{
    uint16_t duty;

    if (pct == 0U)
    {
        return 0U;
    }

    duty = (uint16_t)MOTOR_MIN_DUTY
         + ((uint16_t)(100U - MOTOR_MIN_DUTY) * (uint16_t)pct) / 100U;

    if (duty > 100U)
    {
        duty = 100U;
    }
    return (uint8_t)duty;
}

/* 把"方向 + 占空比"写进一个电机 */
static void motor_write(uint8_t id, uint8_t duty)
{
    const MotorHW_t *hw = &s_hw[id];
    int16_t          sp = s_speed[id];
    uint32_t         ccr = (uint32_t)duty * (MOTOR_PWM_ARR + 1U) / 100U;

    if (sp == 0)
    {
#if MOTOR_STOP_BRAKE
        /* 刹车：两路方向都拉高，绕组短接，电机立刻被拖住 */
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_SET);
#else
        /* 滑行：两路拉低，电机自由减速 */
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
#endif
        __HAL_TIM_SET_COMPARE(hw->htim, hw->channel, 0U);
        return;
    }

    if (sp > 0)
    {
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_SET);
    }

    __HAL_TIM_SET_COMPARE(hw->htim, hw->channel, ccr);
}

/* 按当前状态（速度 / 助推）算出目标占空比，然后交给斜坡慢慢逼近 */
static void motor_apply(uint8_t id)
{
    uint8_t pct = (uint8_t)((s_speed[id] < 0) ? -s_speed[id] : s_speed[id]);

    if (pct == 0U)
    {
        /* 停车：立即断，不做斜坡（安全优先） */
        s_kick[id]    = 0U;
        s_target[id]  = 0U;
        s_applied[id] = 0U;
        motor_write(id, 0U);
    }
    else if (s_kick[id] != 0U)
    {
        s_target[id] = MOTOR_KICK_DUTY;
        motor_write(id, s_applied[id]);      /* 方向立即生效，占空比走斜坡 */
    }
    else
    {
        /* 死区补偿 + 单路补偿 + 速度环修正 */
        int16_t duty = (int16_t)motor_duty_from_speed(pct)
                     + (int16_t)s_trim[id]
                     + (int16_t)s_pid[id];

        if (duty > 100)
        {
            duty = 100;
        }
        else if (duty < 0)
        {
            duty = 0;
        }
        s_target[id] = (uint8_t)duty;
        motor_write(id, s_applied[id]);
    }
}

/* 让某一路的占空比向目标逼近 steps 个台阶（软启动） */
static void motor_ramp(uint8_t id, uint8_t steps)
{
    uint16_t step = (uint16_t)MOTOR_RAMP_STEP * (uint16_t)steps;
    uint8_t  a    = s_applied[id];
    uint8_t  t    = s_target[id];

    if (a == t)
    {
        return;
    }

    if (a < t)
    {
        a = (uint8_t)((uint16_t)a + step);
        if (a > t) { a = t; }
    }
    else
    {
        a = (a > (uint8_t)step) ? (uint8_t)(a - (uint8_t)step) : 0U;
        if (a < t) { a = t; }
    }

    s_applied[id] = a;
    motor_write(id, a);
}

/* -------------------------------------------------------------------------- */
/*                              对外接口                                      */
/* -------------------------------------------------------------------------- */

/**
  * @brief  初始化：STBY 拉低 -> 方向脚 -> TIM3/TIM4 的 PWM -> 启动 -> 放开 STBY
  */
void Motor_Init(void)
{
    GPIO_InitTypeDef   gpio = {0};
    TIM_OC_InitTypeDef oc   = {0};
    uint8_t            i;

    /* ---- 1. 时钟 ---- */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PA15 是 JTDI：关掉 JTAG 才能当普通 IO；SWD（PA13/PA14）保留，
     * 下载调试不受影响。（不管 STBY 是否软件控制，这一步都要做） */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

#if MOTOR_STBY_SOFT
    /* STBY 由 MCU 控制：先拉低让驱动待机 */
    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN, GPIO_PIN_RESET);

    gpio.Pin   = MOTOR_STBY_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MOTOR_STBY_PORT, &gpio);
#endif

    /* ---- 2. 8 个方向脚：推挽输出，先全部拉低 ---- */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        HAL_GPIO_WritePin(s_hw[i].in1_port, s_hw[i].in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(s_hw[i].in2_port, s_hw[i].in2_pin, GPIO_PIN_RESET);

        gpio.Pin  = s_hw[i].in1_pin;
        gpio.Mode = GPIO_MODE_OUTPUT_PP;
        HAL_GPIO_Init(s_hw[i].in1_port, &gpio);

        gpio.Pin  = s_hw[i].in2_pin;
        HAL_GPIO_Init(s_hw[i].in2_port, &gpio);
    }

    /* ---- 3. TIM3：10kHz + 两通道（CH1/CH2） ---- */
    __HAL_TIM_SET_PRESCALER(&htim3, MOTOR_PWM_PSC);
    __HAL_TIM_SET_AUTORELOAD(&htim3, MOTOR_PWM_ARR);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);

    htim3.Instance->EGR = TIM_EGR_UG;               /* 让 PSC/ARR 立即生效 */
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    (void)HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_2);

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);

    /* ---- 4. TIM4：RL + RR 的 PWM（PB8 = CH3，PB9 = CH4，10kHz） ---- */
    __HAL_RCC_TIM4_CLK_ENABLE();

    gpio.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    s_htim4.Instance               = TIM4;
    s_htim4.Init.Prescaler         = MOTOR_PWM_PSC;
    s_htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim4.Init.Period            = MOTOR_PWM_ARR;
    s_htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    (void)HAL_TIM_PWM_Init(&s_htim4);

    (void)HAL_TIM_PWM_ConfigChannel(&s_htim4, &oc, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim4, &oc, TIM_CHANNEL_4);

    __HAL_TIM_SET_COMPARE(&s_htim4, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim4, TIM_CHANNEL_4, 0U);

    /* ---- 5. 启动四路 PWM，然后放开 STBY（软件控制时才需要） ---- */
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&s_htim4, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&s_htim4, TIM_CHANNEL_4);

#if MOTOR_STBY_SOFT
    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN, GPIO_PIN_SET);
#endif

    for (i = 0; i < MOTOR_COUNT; i++)
    {
        s_speed[i]      = 0;
        s_kick[i]       = 0U;
        s_kick_start[i] = 0U;
        s_target[i]     = 0U;
        s_applied[i]    = 0U;
        motor_apply(i);
    }

    s_ramp_tick = HAL_GetTick();
}

/**
  * @brief  主循环任务：软启动斜坡 + 结束起步助推
  */
/**
  * @brief  重新把 8 个方向脚配置成推挽输出，并按当前速度恢复电平
  * @note   有些外设初始化会覆盖 PB12~PB15 的配置（实测），
  *         所以在所有初始化跑完后调用一次，确保方向脚还是输出。
  */
void Motor_RefreshPins(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t          i;

    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    for (i = 0; i < MOTOR_COUNT; i++)
    {
        gpio.Pin = s_hw[i].in1_pin;
        HAL_GPIO_Init(s_hw[i].in1_port, &gpio);

        gpio.Pin = s_hw[i].in2_pin;
        HAL_GPIO_Init(s_hw[i].in2_port, &gpio);

        motor_write(i, s_applied[i]);       /* 把当前电平/占空比重新写一遍 */
    }
}
void Motor_Task(void)
{
    uint8_t  i;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed;

    /* ---- 1. 先结束到期的助推：让目标占空比降回正常值 ---- */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        if ((s_kick[i] != 0U) && ((now - s_kick_start[i]) >= MOTOR_KICK_MS))
        {
            s_kick[i] = 0U;
            motor_apply(i);
        }
    }

    /* ---- 2. 软启动斜坡：每 MOTOR_RAMP_MS 让占空比向目标靠近一步 ---- */
    elapsed = now - s_ramp_tick;
    if (elapsed >= MOTOR_RAMP_MS)
    {
        uint32_t steps = elapsed / MOTOR_RAMP_MS;

        if (steps > 20U) { steps = 20U; }   /* 避免长时间不调用后一次跳完 */
        s_ramp_tick = now;

        for (i = 0; i < MOTOR_COUNT; i++)
        {
            motor_ramp(i, (uint8_t)steps);
        }
    }
}

/**
  * @brief  设置某个电机的速度
  * @param  id      MOTOR_FL / FR / RL / RR
  * @param  percent -100 ~ +100（%），正数正转、负数反转、0 停转
  */
void Motor_Set(MotorID id, int16_t percent)
{
    uint8_t was_stopped;

    if ((uint8_t)id >= MOTOR_COUNT)
    {
        return;
    }

    if (percent > MOTOR_SPEED_MAX)
    {
        percent = MOTOR_SPEED_MAX;
    }
    else if (percent < -MOTOR_SPEED_MAX)
    {
        percent = (int16_t)(-MOTOR_SPEED_MAX);
    }

    was_stopped = (s_speed[id] == 0) ? 1U : 0U;
    s_speed[id] = percent;

    if (percent == 0)
    {
        s_kick[id] = 0U;                        /* 停车，取消助推 */
    }
    else if ((was_stopped != 0U) && (MOTOR_KICK_MS > 0U))
    {
        s_kick[id]       = 1U;                  /* 从静止起步：开始助推 */
        s_kick_start[id] = HAL_GetTick();
    }
    else
    {
        /* 一直在转，只是改速度：保持现状（助推中就让助推跑完） */
    }

    motor_apply((uint8_t)id);
}

/**
  * @brief  四路全停（滑行）
  */
void Motor_StopAll(void)
{
    uint8_t i;

    for (i = 0; i < MOTOR_COUNT; i++)
    {
        s_speed[i] = 0;
        s_kick[i]     = 0U;
        s_target[i]   = 0U;
        s_applied[i]  = 0U;
        motor_apply(i);
    }
}

/**
  * @brief  四路刹车（IN1=IN2=1，绕组短接，立刻停住）
  * @note   'P' 命令用的是滑行停止；需要急停就在这里调用。
  */
void Motor_BrakeAll(void)
{
    uint8_t i;

    for (i = 0; i < MOTOR_COUNT; i++)
    {
        s_speed[i]    = 0;
        s_kick[i]     = 0U;
        s_target[i]   = 0U;
        s_applied[i]  = 0U;

        __HAL_TIM_SET_COMPARE(s_hw[i].htim, s_hw[i].channel, 0U);
        HAL_GPIO_WritePin(s_hw[i].in1_port, s_hw[i].in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(s_hw[i].in2_port, s_hw[i].in2_pin, GPIO_PIN_SET);
    }
}

int16_t Motor_GetSpeed(MotorID id)
{
    if ((uint8_t)id >= MOTOR_COUNT)
    {
        return 0;
    }
    return s_speed[id];
}

uint8_t Motor_GetPercent(MotorID id)
{
    if ((uint8_t)id >= MOTOR_COUNT)
    {
        return 0U;
    }
    return (uint8_t)((s_speed[id] < 0) ? -s_speed[id] : s_speed[id]);
}

/**
  * @brief  运行时微调某一路的占空比（+ 更猛，- 更弱），立即生效
  * @note   用来现场找"哪一路对应哪个轮子"、以及给偏慢的轮子做补偿，
  *         不用改代码重新烧录。断电不保存。
  */
void Motor_TrimStep(uint8_t id, int8_t delta)
{
    int16_t v;

    if (id >= (uint8_t)MOTOR_COUNT)
    {
        return;
    }

    v = (int16_t)s_trim[id] + (int16_t)delta;

    if (v > 60)
    {
        v = 60;
    }
    else if (v < -30)
    {
        v = -30;
    }

    s_trim[id] = (int8_t)v;
    motor_apply(id);
}

int8_t Motor_GetTrim(uint8_t id)
{
    if (id >= (uint8_t)MOTOR_COUNT)
    {
        return 0;
    }
    return s_trim[id];
}

/**
  * @brief  设置速度环（PID）的占空比修正
  * @param  id   电机编号
  * @param  delta 修正量（%），内部限幅 ±MOTOR_PID_MAX
  * @note   由 sync.c 每 50ms 调用一次
  */
void Motor_SetPidTrim(uint8_t id, int8_t delta)
{
    if (id >= (uint8_t)MOTOR_COUNT)
    {
        return;
    }

    if (delta > (int8_t)MOTOR_PID_MAX)
    {
        delta = (int8_t)MOTOR_PID_MAX;
    }
    else if (delta < (int8_t)(-MOTOR_PID_MAX))
    {
        delta = (int8_t)(-MOTOR_PID_MAX);
    }

    if (s_pid[id] != delta)
    {
        s_pid[id] = delta;
        motor_apply(id);
    }
}

int8_t Motor_GetPidTrim(uint8_t id)
{
    if (id >= (uint8_t)MOTOR_COUNT)
    {
        return 0;
    }
    return s_pid[id];
}
