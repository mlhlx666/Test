/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   四路 MG310 霍尔编码器
  *
  * ---------------------------------------------------------------------------
  * 为什么两路用硬件、两路用 EXTI
  * ---------------------------------------------------------------------------
  * STM32F103C8T6 只有 TIM1~TIM4 四个定时器，一个定时器不能同时做 PWM 和编码器。
  * 本工程 4 路电机 PWM 已经把 TIM3 的 4 个通道全占了，只剩 TIM2、TIM1 可以做
  * 硬件正交解码；剩下 RL/RR 两路就用 EXTI 做软件四倍频。
  *
  *   FL：PA0/PA1   -> TIM2_CH1/CH2（硬件，CPU 零开销）
  *   FR：PA8/PA9   -> TIM1_CH1/CH2（硬件，CPU 零开销）
  *   RL：PA4/PA5   -> EXTI4 / EXTI9_5（软件，两次边沿都进中断）
  *   RR：PA10/PA11 -> EXTI15_10（软件，两次边沿都进中断）
  *
  * 软件四倍频用的是标准正交状态机：把 (A,B) 两相的当前电平组成 2 位状态，
  * 和上一次状态拼成 4 位索引查表，表里是 +1/-1/0。
  * 这个表的方向和 STM32 定时器编码器模式（TI1=A, TI2=B）完全一致，
  * 所以四路的符号约定统一，ENCODER 的 CPR / 转速算法不用分两套。
  *
  * 计数关系：输出轴一圈 = 13 线 × 30 减速比 × 4（四倍频） = 1560 个计数
  ******************************************************************************
  */
#include "encoder.h"
#include "Sonar.h"
#include "app_config.h"
#include "main.h"

#define ENC_HW_COUNT        2U      /* 前两路是硬件编码器 */
#define ENC_EXTI_COUNT      2U      /* 后两路是 EXTI 编码器 */

/* 两路硬件编码器句柄 */
static TIM_HandleTypeDef s_htim2;   /* FL */
static TIM_HandleTypeDef s_htim1;   /* FR */

static uint16_t s_hw_last[ENC_HW_COUNT];    /* 上次读到的 16 位 CNT */
static int32_t  s_hw_total[ENC_HW_COUNT];   /* 扩展成 32 位后的累计值 */

/* 两路 EXTI 编码器（下标 0=RL, 1=RR） */
static volatile int32_t s_exti_count[ENC_EXTI_COUNT];
static volatile uint8_t s_exti_prev[ENC_EXTI_COUNT];   /* 上一次 (A<<1)|B */

/* 四路通用统计 */
static int32_t  s_last_raw[ENC_COUNT];
static int32_t  s_total[ENC_COUNT];
static int32_t  s_delta[ENC_COUNT];
static int32_t  s_rpm10[ENC_COUNT];
static int32_t  s_rev100[ENC_COUNT];
static int8_t   s_dir[ENC_COUNT];

/* 正交解码状态表：索引 = (上次状态 << 2) | 本次状态，状态 = (A << 1) | B */
static const int8_t k_quad_table[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

/* ========================================================================== */
/*                              硬件编码器                                    */
/* ========================================================================== */

/**
  * @brief  TIM 的 MSP 初始化（HAL 里是 __weak，这里覆盖）
  * @note   TIM2 -> PA0/PA1，TIM1 -> PA8/PA9，都配成上拉输入。
  *         F1 的定时器输入只要把引脚配成输入即可，不需要 AF 复用。
  */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef gpio = {0};

    if (htim->Instance == TIM2)
    {
        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        gpio.Pin  = GPIO_PIN_0 | GPIO_PIN_1;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (htim->Instance == TIM1)
    {
        __HAL_RCC_TIM1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        gpio.Pin  = GPIO_PIN_8 | GPIO_PIN_9;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
}

/**
  * @brief  把一个定时器配成编码器接口模式（TI1+TI2 四倍频）
  */
static void hw_encoder_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef cfg = {0};

    htim->Instance               = instance;
    htim->Init.Prescaler         = 0;                       /* 8MHz 采样 */
    htim->Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim->Init.Period            = 0xFFFF;                  /* 16 位满量程 */
    htim->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    cfg.EncoderMode  = TIM_ENCODERMODE_TI12;                /* 四倍频 */
    cfg.IC1Polarity  = TIM_ICPOLARITY_RISING;
    cfg.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    cfg.IC1Prescaler = TIM_ICPSC_DIV1;
    cfg.IC1Filter    = ENC_FILTER;
    cfg.IC2Polarity  = TIM_ICPOLARITY_RISING;
    cfg.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    cfg.IC2Prescaler = TIM_ICPSC_DIV1;
    cfg.IC2Filter    = ENC_FILTER;

    if (HAL_TIM_Encoder_Init(htim, &cfg) != HAL_OK)
    {
        Error_Handler();
    }

    (void)HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
}

/* 读硬件编码器：把 16 位 CNT 的回绕扩展成 32 位累计值 */
static int32_t hw_encoder_raw(uint8_t k)
{
    TIM_HandleTypeDef *ht  = (k == 0U) ? &s_htim2 : &s_htim1;
    uint16_t           cnt = (uint16_t)__HAL_TIM_GET_COUNTER(ht);
    int16_t            d   = (int16_t)((uint16_t)(cnt - s_hw_last[k]));

    s_hw_last[k] = cnt;
    s_hw_total[k] += d;
    return s_hw_total[k];
}

/* ========================================================================== */
/*                              EXTI 编码器                                   */
/* ========================================================================== */

static void exti_encoder_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PA4/PA5 = RL 的 A/B，PA10/PA11 = RR 的 A/B，双边沿中断 */
    gpio.Pin  = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 编码器中断优先级低于串口（2），高于 SysTick（15） */
    HAL_NVIC_SetPriority(EXTI4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* 根据新状态更新计数（在中断里调用） */
static void exti_decode(uint8_t idx, uint8_t state)
{
    uint8_t prev = s_exti_prev[idx];
    uint8_t index = (uint8_t)((prev << 2) | state);

    s_exti_count[idx] += (int32_t)k_quad_table[index];
    s_exti_prev[idx] = state;
}

/* RL：PA4 = A，PA5 = B */
void EXTI4_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_PR_PR4) != 0U)
    {
        EXTI->PR = EXTI_PR_PR4;
        exti_decode(0U, (uint8_t)((GPIOA->IDR >> 4) & 0x03U));
    }
}

void EXTI9_5_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_PR_PR5) != 0U)
    {
        EXTI->PR = EXTI_PR_PR5;
        exti_decode(0U, (uint8_t)((GPIOA->IDR >> 4) & 0x03U));
    }
}

/* RR：PA10 = A，PA11 = B；PC15 = 超声波 Echo（共用 EXTI15_10） */
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending = EXTI->PR;

    if ((pending & EXTI_PR_PR10) != 0U)
    {
        EXTI->PR = EXTI_PR_PR10;
        exti_decode(1U, (uint8_t)((GPIOA->IDR >> 10) & 0x03U));
    }
    if ((pending & EXTI_PR_PR11) != 0U)
    {
        EXTI->PR = EXTI_PR_PR11;
        exti_decode(1U, (uint8_t)((GPIOA->IDR >> 10) & 0x03U));
    }
    if ((pending & EXTI_PR_PR15) != 0U)
    {
        EXTI->PR = EXTI_PR_PR15;
        Sonar_EchoEdge();               /* 超声波回波边沿 */
    }
}

/* ========================================================================== */
/*                              对外接口                                      */
/* ========================================================================== */

void Encoder_Init(void)
{
    hw_encoder_init(&s_htim2, TIM2);    /* FL */
    hw_encoder_init(&s_htim1, TIM1);    /* FR */
    exti_encoder_init();                /* RL / RR */

    Encoder_Reset();
}

void Encoder_Reset(void)
{
    uint8_t i;

    __HAL_TIM_SET_COUNTER(&s_htim2, 0U);
    __HAL_TIM_SET_COUNTER(&s_htim1, 0U);

    s_hw_last[0]  = 0U;
    s_hw_last[1]  = 0U;
    s_hw_total[0] = 0;
    s_hw_total[1] = 0;

    s_exti_count[0] = 0;
    s_exti_count[1] = 0;
    s_exti_prev[0]  = (uint8_t)((GPIOA->IDR >> 4) & 0x03U);
    s_exti_prev[1]  = (uint8_t)((GPIOA->IDR >> 10) & 0x03U);

    for (i = 0; i < ENC_COUNT; i++)
    {
        s_last_raw[i] = 0;
        s_total[i]    = 0;
        s_delta[i]    = 0;
        s_rpm10[i]    = 0;
        s_rev100[i]   = 0;
        s_dir[i]      = 0;
    }
}

/**
  * @brief  采样一次四路编码器
  * @param  dt_ms 距上次调用的毫秒数（用实际差值，抖动不影响精度）
  *
  * 转速公式：rpm = 脉冲数 × 60000 / (CPR × dt_ms)，用 ×10 整数保存。
  */
void Encoder_Update(uint32_t dt_ms)
{
    uint8_t i;

    for (i = 0; i < ENC_COUNT; i++)
    {
        int32_t now;
        int32_t delta;

        if (i < ENC_HW_COUNT)
        {
            now = hw_encoder_raw((uint8_t)i);
        }
        else
        {
            now = s_exti_count[i - ENC_HW_COUNT];
        }

        delta = now - s_last_raw[i];
        s_last_raw[i] = now;

        /* 方向校正：某个轮子 A/B 接反了就把它对应的位置 1 */
        if ((ENC_INVERT_MASK & (uint16_t)(1U << i)) != 0U)
        {
            delta = -delta;
        }

        s_total[i] += delta;
        s_delta[i]  = delta;
        s_dir[i]    = (delta > 0) ? 1 : ((delta < 0) ? -1 : 0);

        if (dt_ms > 0U)
        {
            int64_t num = (int64_t)delta * 600000LL;
            int64_t den = (int64_t)ENC_CPR * (int64_t)dt_ms;
            int32_t rpm10;

            if (num >= 0)
            {
                rpm10 = (int32_t)((num + (den / 2)) / den);
            }
            else
            {
                rpm10 = (int32_t)((num - (den / 2)) / den);
            }

            /* 一阶低通：新旧各一半，数字不抖，约 100ms 跟上 */
            s_rpm10[i] = (s_rpm10[i] + rpm10) / 2;
        }

        s_rev100[i] = (int32_t)(((int64_t)s_total[i] * 100LL) / (int64_t)ENC_CPR);
    }
}

int32_t Encoder_GetCount(EncoderID id)
{
    return ((uint8_t)id < ENC_COUNT) ? s_total[id] : 0;
}

int32_t Encoder_GetDelta(EncoderID id)
{
    return ((uint8_t)id < ENC_COUNT) ? s_delta[id] : 0;
}

int32_t Encoder_GetRpmX10(EncoderID id)
{
    return ((uint8_t)id < ENC_COUNT) ? s_rpm10[id] : 0;
}

int32_t Encoder_GetRevX100(EncoderID id)
{
    return ((uint8_t)id < ENC_COUNT) ? s_rev100[id] : 0;
}

int8_t Encoder_GetDirection(EncoderID id)
{
    return ((uint8_t)id < ENC_COUNT) ? s_dir[id] : 0;
}
