/**
  ******************************************************************************
  * @file    MotorMap.h
  * @brief   电机通道识别（重新装电机后，用来核对"代码通道 ↔ 实际轮子"）
  *
  * 用法：把 MOTOR_MAP_ENABLE 设为 1，编译烧录；上电后程序会按
  *   FL 通道 → 停 → FR 通道 → 停 → RL 通道 → 停 → RR 通道 → 停
  * 的顺序，每次转 2 秒、停 1 秒，循环往复。
  *
  * 你记录每一步是哪个物理轮子在转，然后改 car.c 里的 k_channel 表。
  * 用完后把 MOTOR_MAP_ENABLE 改回 0。
  ******************************************************************************
  */
#ifndef MOTOR_MAP_H
#define MOTOR_MAP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1 = 进入通道识别模式；0 = 关闭（正常使用） */
#define MOTOR_MAP_ENABLE   0

void MotorMap_Init(void);   /* main 里、主循环前调用一次 */
void MotorMap_Task(void);   /* 主循环里反复调用 */

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_MAP_H */
