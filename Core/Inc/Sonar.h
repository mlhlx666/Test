/**
  ******************************************************************************
  * @file    Sonar.h
  * @brief   HC-SR04（3.3V 版）超声波测距
  *
  * 接线：
  *   Trig -> PA15（原 STBY 脚；STBY 已改为直接接 3.3V）
  *   Echo -> PC15
  *
  * 注意：如果模块是 5V 版，Echo 会输出 5V，必须加分压再用。
  ******************************************************************************
  */
#ifndef SONAR_H
#define SONAR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 超声波模块当前未接：启用方法是在 main.c 里取消两处注释：
 *   Sonar_Init();   （初始化）
 *   Sonar_Task();   （主循环里）
 */

void     Sonar_Init(void);
void     Sonar_Task(void);        /* 主循环每圈调用：触发测量 + 超时处理，不阻塞 */
void     Sonar_EchoEdge(void);    /* Echo 边沿回调（由 EXTI15_10 中断调用） */
uint16_t Sonar_GetCm(void);       /* 最近一次距离(cm)，0 = 没回波/超时 */
uint8_t  Sonar_TakeNew(void);     /* 1 = 有新结果（读后清零） */
uint16_t Sonar_ReadCm(void);      /* 兼容旧接口：返回最近一次距离（不阻塞） */

#ifdef __cplusplus
}
#endif

#endif /* SONAR_H */
