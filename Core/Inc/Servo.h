/**
  ******************************************************************************
  * @file    Servo.h
  * @brief   两路 MG996R 180° 舵机（PB0 / PB1）
  *
  * 说明
  * ---------------------------------------------------------------------------
  * PB0/PB1 虽然硬件上是 TIM3_CH3/CH4，但 TIM3 已经被四个直流电机的 PWM
  * 占用（10kHz，ARR 固定），同一个定时器没法再出 50Hz，所以这里用
  * **软件 PWM**：每 20ms 用 DWT 计时产生 0.5~2.5ms 的高电平。
  *
  * 供电
  * ---------------------------------------------------------------------------
  * MG996R 堵转可达 2.5A，**必须用独立 5V（UBEC/降压模块）供电**，
  * 不能从 STM32 的 5V 取电；舵机 GND 与单片机 GND 必须共地。
  ******************************************************************************
  */
#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define SERVO_CH1           0U      /* PB0 */
#define SERVO_CH2           1U      /* PB1 */

#define SERVO1_STEP_DEG     10U     /* 舵机1 每次 ±10° */
#define SERVO2_STEP_DEG     30U     /* 舵机2 每次 ±30° */
#define SERVO_STEP_DEG      SERVO1_STEP_DEG   /* 兼容旧引用 */

/* 可控制的角度上限（超过会报错，不动作）：
 *   舵机1（PB0）上限 85°
 *   舵机2（PB1）上限 120° */
#define SERVO1_MAX_DEG      85U     /* 舵机1（PB0）上限 */
#define SERVO2_MAX_DEG      180U    /* 舵机2（PB1）上限 */

/* 上电起始角度（舵机1 = 上限；舵机2 = 0° 下限） */
#define SERVO1_START_DEG    SERVO1_MAX_DEG
#define SERVO2_START_DEG    0U

/* 取某一路舵机的角度上限（ch: 0=PB0, 1=PB1） */
#define SERVO_MAX_OF(ch)    (((ch) == SERVO_CH1) ? SERVO1_MAX_DEG : SERVO2_MAX_DEG)

/* 方向反转：1 = 角度变大时舵机朝相反方向转
 * （装反了、或者想让 X+ 变成逆时针时打开） */
#define SERVO1_REVERSE      0
#define SERVO2_REVERSE      0

void    Servo_Init(void);
void    Servo_SetAngle(uint8_t ch, uint8_t deg);   /* 0~180 度 */
uint8_t Servo_GetAngle(uint8_t ch);
void    Servo_Task(void);                          /* 主循环里反复调用 */

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
