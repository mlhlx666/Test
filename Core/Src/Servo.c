/**
  ******************************************************************************
  * @file    Servo.c
  * @brief   两路舵机软件 PWM（PB0 / PB1，50Hz）
  ******************************************************************************
  */
#include "Servo.h"
#include "main.h"

#define SERVO1_PORT         GPIOB
#define SERVO1_PIN          GPIO_PIN_0

#define SERVO2_PORT         GPIOB
#define SERVO2_PIN          GPIO_PIN_1

#define SERVO_PERIOD_MS     20U         /* 50Hz */
#define SERVO_MIN_US        500U        /* 0 度 */
#define SERVO_MAX_US        2500U       /* 180 度 */

static uint8_t  s_angle[2] = { SERVO1_START_DEG, SERVO2_START_DEG };   /* 上电起始角度 */
static uint32_t s_last_ms;
static uint32_t s_cyc_per_us;

static void servo_dwt_init(void)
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

static void servo_delay_us(uint32_t us)
{
    uint32_t t0 = DWT->CYCCNT;
    uint32_t ticks = us * s_cyc_per_us;

    while ((DWT->CYCCNT - t0) < ticks)
    {
    }
}

static uint8_t servo_map(uint8_t ch, uint8_t deg)
{
    uint8_t rev;

    if (ch == 0U)
    {
        rev = (uint8_t)SERVO1_REVERSE;
    }
    else
    {
        rev = (uint8_t)SERVO2_REVERSE;
    }

    return (rev != 0U) ? (uint8_t)(180U - deg) : deg;
}

static uint32_t servo_pulse_us(uint8_t ch)
{
    uint32_t span = SERVO_MAX_US - SERVO_MIN_US;

    return SERVO_MIN_US + ((uint32_t)servo_map(ch, s_angle[ch]) * span) / 180U;
}

void Servo_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin   = SERVO1_PIN | SERVO2_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(SERVO1_PORT, SERVO1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SERVO2_PORT, SERVO2_PIN, GPIO_PIN_RESET);

    s_angle[0] = SERVO1_START_DEG;
    s_angle[1] = SERVO2_START_DEG;

    servo_dwt_init();
    s_last_ms = HAL_GetTick();
}

void Servo_SetAngle(uint8_t ch, uint8_t deg)
{
    if (ch > 1U)
    {
        return;
    }

    if (deg > SERVO_MAX_OF(ch))
    {
        deg = SERVO_MAX_OF(ch);
    }

    s_angle[ch] = deg;
}

uint8_t Servo_GetAngle(uint8_t ch)
{
    return (ch > 1U) ? 0U : s_angle[ch];
}

void Servo_Task(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_last_ms) < SERVO_PERIOD_MS)
    {
        return;
    }
    s_last_ms = now;

    /* 通道 1 */
    HAL_GPIO_WritePin(SERVO1_PORT, SERVO1_PIN, GPIO_PIN_SET);
    servo_delay_us(servo_pulse_us(0U));
    HAL_GPIO_WritePin(SERVO1_PORT, SERVO1_PIN, GPIO_PIN_RESET);

    /* 通道 2（错开几微秒，避免两个一起动时电流冲击） */
    servo_delay_us(100U);
    HAL_GPIO_WritePin(SERVO2_PORT, SERVO2_PIN, GPIO_PIN_SET);
    servo_delay_us(servo_pulse_us(1U));
    HAL_GPIO_WritePin(SERVO2_PORT, SERVO2_PIN, GPIO_PIN_RESET);
}
