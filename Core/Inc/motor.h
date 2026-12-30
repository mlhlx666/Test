/**
  ******************************************************************************
  * @file    motor.h
  * @brief   四路 MG310 电机驱动（2 片 TB6612：1 路 PWM + 2 个方向脚 / 电机）
  *
  * 每个电机：PWMA/PWMB 给 PWM（TIM3 通道），IN1/IN2 给方向，STBY 两片共用。
  * 速度单位：-100 ~ +100（百分比），0 = 停转。
  *
  * 低速处理（见 app_config.h）：
  *   - 用户速度不是占空比：1~100% 映射到 MOTOR_MIN_DUTY~100%;
  *   - 从静止起步会先给 MOTOR_KICK_MS 的满占空比"助推"。
  *   助推由 Motor_Task() 结束，主循环里必须反复调用它。
  ******************************************************************************
  */
#ifndef MOTOR_H
#define MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    MOTOR_FL = 0,   /* 左前 */
    MOTOR_FR,       /* 右前 */
    MOTOR_RL,       /* 左后 */
    MOTOR_RR,       /* 右后 */
    MOTOR_COUNT
} MotorID;

void    Motor_Init(void);                       /* STBY + 8 个方向脚 + 4 路 PWM */
void    Motor_RefreshPins(void);                /* 重新配置方向脚为输出（初始化末尾调用） */
void    Motor_Task(void);                       /* 主循环里反复调用：结束起步助推 */
void    Motor_Set(MotorID id, int16_t percent); /* -100 ~ +100，超出自动限幅 */
void    Motor_StopAll(void);                    /* 四路全停（滑行） */
void    Motor_BrakeAll(void);                   /* 四路刹车（IN1=IN2=1） */
int16_t Motor_GetSpeed(MotorID id);
uint8_t Motor_GetPercent(MotorID id);           /* 0 ~ 100（绝对值） */
void    Motor_TrimStep(uint8_t id, int8_t delta);   /* 运行时微调某一路占空比 */
int8_t  Motor_GetTrim(uint8_t id);             /* -30 ~ +60 */
void    Motor_SetPidTrim(uint8_t id, int8_t delta);  /* 速度环修正（±MOTOR_PID_MAX） */
int8_t  Motor_GetPidTrim(uint8_t id);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
