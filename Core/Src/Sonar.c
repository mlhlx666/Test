/**
  ******************************************************************************
  * @file    Sonar.c
  * @brief   HC-SR04 测距（Trig=PA15，Echo=PC15）—— 完全非阻塞
  *
  * 原理
  * ---------------------------------------------------------------------------
  *   1. Sonar_Task() 每 100ms 发一次 10us 触发脉冲，立刻返回
  *   2. Echo 的上升沿/下降沿进 EXTI15_10 中断（和 RR 编码器共用一个中断）
  *   3. 中断里用 DWT 周期计数器记时间戳，算出高电平宽度 -> 距离
  *   4. 主循环用 Sonar_GetCm() 取最近一次结果，不做任何等待
  *
  * 中断优先级 3：低于蓝牙（2），高于 SysTick（15）
  ******************************************************************************
  */
#include "Sonar.h"
#include "main.h"

#define SONAR_TRIG_PORT     GPIOA
#define SONAR_TRIG_PIN      GPIO_PIN_15

#define SONAR_ECHO_PORT     GPIOC
#define SONAR_ECHO_PIN      GPIO_PIN_15

#define SONAR_TIMEOUT_US    20000U      /* 20ms 没回波就作废（约 3.4m） */
#define SONAR_PERIOD_MS     100U        /* 每 100ms 测一次 */

static uint32_t s_cyc_per_us;

static volatile uint8_t  s_state;       /* 0=空闲 1=等上升沿 2=等下降沿 */
static volatile uint32_t s_rise_cyc;    /* 上升沿时刻 */
static volatile uint32_t s_trig_cyc;    /* 触发时刻（算超时用） */
static volatile uint16_t s_cm;          /* 最近一次距离 */
static volatile uint8_t  s_new;         /* 1 = 有新结果 */

static uint32_t s_last_ms;

static void sonar_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_cyc_per_us = SystemCoreClock / 1000000U;
    if (s_cyc_per_us == 0U)
    {
        s_cyc_per_us = 8U;
    }
}

void Sonar_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* Trig：推挽输出，空闲低 */
    gpio.Pin   = SONAR_TRIG_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SONAR_TRIG_PORT, &gpio);
    HAL_GPIO_WritePin(SONAR_TRIG_PORT, SONAR_TRIG_PIN, GPIO_PIN_RESET);

    /* Echo：双边沿中断输入（模块若是 5V 版，这一脚前面必须加分压！） */
    gpio.Pin  = SONAR_ECHO_PIN;
    gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(SONAR_ECHO_PORT, &gpio);

    EXTI->IMR &= ~EXTI_IMR_MR15;   /* 平时关闭，测距时才打开 */

    /* 和 RR 编码器共用 EXTI15_10，优先级 3（低于蓝牙 2） */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    s_state   = 0U;
    s_cm      = 0U;
    s_new     = 0U;
    s_last_ms = 0U;

    sonar_dwt_init();
}

/**
  * @brief  Echo 边沿处理（由 EXTI15_10_IRQHandler 调用，中断上下文）
  */
void Sonar_EchoEdge(void)
{
    if (HAL_GPIO_ReadPin(SONAR_ECHO_PORT, SONAR_ECHO_PIN) == GPIO_PIN_SET)
    {
        s_rise_cyc = DWT->CYCCNT;
        s_state    = 2U;                 /* 等下降沿 */
    }
    else if (s_state == 2U)
    {
        uint32_t width = DWT->CYCCNT - s_rise_cyc;
        uint32_t us    = width / s_cyc_per_us;

        s_cm    = (uint16_t)(us / 58U);  /* us / 58 = cm */
        s_new   = 1U;
        s_state = 0U;

        EXTI->IMR &= ~EXTI_IMR_MR15;     /* 测完就关中断，防悬空噪声 */
    }
    else
    {
        /* 上升沿没抓到（超时后才来的边沿）：忽略 */
    }
}

static void sonar_trigger(void)
{
    uint32_t t0;

    HAL_GPIO_WritePin(SONAR_TRIG_PORT, SONAR_TRIG_PIN, GPIO_PIN_SET);

    t0 = DWT->CYCCNT;
    while ((DWT->CYCCNT - t0) < (10U * s_cyc_per_us))
    {
    }

    HAL_GPIO_WritePin(SONAR_TRIG_PORT, SONAR_TRIG_PIN, GPIO_PIN_RESET);

    /* 触发之后才打开 EXTI15，平时保持关闭（Echo 悬空/受干扰也不会进中断） */
    EXTI->PR   = EXTI_PR_PR15;               /* 先清掉可能的挂起位 */
    EXTI->IMR |= EXTI_IMR_MR15;

    s_trig_cyc = DWT->CYCCNT;
    s_state    = 1U;
}

/**
  * @brief  主循环任务：触发测量 + 超时处理，全程不等待
  */
void Sonar_Task(void)
{
    uint32_t now = HAL_GetTick();

    /* 等回波超时：作废这次测量，给个 0（0 = 无回波，不参与避障判断） */
    if ((s_state != 0U) &&
        ((DWT->CYCCNT - s_trig_cyc) > (SONAR_TIMEOUT_US * s_cyc_per_us)))
    {
        s_state = 0U;
        s_cm    = 0U;
        s_new   = 1U;

        EXTI->IMR &= ~EXTI_IMR_MR15;         /* 超时也关中断 */
    }

    if ((s_state == 0U) && ((now - s_last_ms) >= SONAR_PERIOD_MS))
    {
        s_last_ms = now;
        sonar_trigger();
    }
}

/**
  * @brief  最近一次距离（cm），0 = 无回波
  */
uint16_t Sonar_GetCm(void)
{
    return s_cm;
}

/**
  * @brief  取"新结果"标志（读后清零）
  */
uint8_t Sonar_TakeNew(void)
{
    if (s_new != 0U)
    {
        s_new = 0U;
        return 1U;
    }
    return 0U;
}

/**
  * @brief  兼容旧接口：返回最近一次距离（不再阻塞）
  */
uint16_t Sonar_ReadCm(void)
{
    return s_cm;
}
