/**
  ******************************************************************************
  * @file    Stepper.h
  * @brief   TMC2209 + 42BYGH48S 步进驱动（剪叉升降用）
  *
  * 引脚：
  *   PB3  -> TMC2209 DIR
  *   PB4  -> TMC2209 STEP
  *   EN   -> 直接接 GND（常使能）
  *   MS1/MS2 -> 跳线帽选细分（建议 1/16）
  *
  * 上限位（可选）：
  *   PC13 -> 上限位开关（另一端接 GND，内部上拉，低电平=碰到）
  *   PC14 -> 下限位开关
  *   不接开关时引脚被上拉为高，视为"没碰到"，不影响使用。
  *
  * 特点：
  *   - 用 TIM4 的 10kHz 更新中断当节拍器（四个定时器已被电机/编码器占满）
  *   - 起步自动加速、快到目标自动减速（梯形加减速），剪叉不会猛地一顿
  *   - 走够步数自动停
  ******************************************************************************
  */
#ifndef STEPPER_H
#define STEPPER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1 = 启用 PC13/PC14 限位开关；0 = 不用 */
#define STEPPER_USE_LIMITS    0    /* 限位关闭（PC13/PC14 给 MS1/MS2） */

/* 细分选择方式：
 *   0 = 固定 1/4（MS1 输入下拉 / MS2 输入上拉，不用外部电阻）
 *   1 = 软件可切换（推挽输出，需要外部上下拉保证上电电平） */
#define STEPPER_MS_SOFT       1

/* 升降默认步频（Hz）：42BYGH48S 1/16 细分 = 3200 步/圈
 * 2000Hz + 1/4 细分：全程 4800 步 ≈ 2.4 秒（6 圈，T8x8 丝杆） */
#define STEPPER_DEFAULT_HZ    2000U

/* 连续运行超时保护：U/J 连续走超过这个时间就自动停（防止到端头后空转）
 * 1/8 细分 + 2000Hz：全程 9600 步 ≈ 4.8s，8s 留足余量。
 * 回零(H)不受这个限制。 */
#define STEPPER_MAX_RUN_MS    8000U

void    Stepper_Init(void);
void    Stepper_MoveBy(int32_t steps, uint16_t max_hz);   /* 走指定步数（非阻塞） */
void    Stepper_Run(int8_t dir, uint16_t max_hz);          /* 连续转：dir=+1/-1 */
void    Stepper_Home(uint16_t hz, uint32_t timeout_ms);   /* 定时回零：往下顶到底，超时后位置清零 */
void    Stepper_SetMicrostep(uint8_t code);   /* 0=1/8 1=1/2 2=1/4 3=1/16（默认 1/4） */
uint8_t Stepper_GetMicrostep(void);
void    Stepper_Stop(void);
uint8_t Stepper_IsBusy(void);
int32_t Stepper_GetPos(void);                              /* 累计步数（带符号） */

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_H */
