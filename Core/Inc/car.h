/**
  ******************************************************************************
  * @file    car.h
  * @brief   麦轮小车运动控制：按实车标定后的四轮系数 + 蓝牙命令
  *
  * 蓝牙命令（HC-06，9600 8N1）：
  *   '+' / '='   速度 +10%（0~100%，上电从 0 开始）
  *   '-' / '_'   速度 -10%
  *   'F'         前进
  *   'B'         后退
  *   'L'         前进左转（边走边左转）
  *   'R'         前进右转（边走边右转）
  *   'A'         左平移
  *   'D'         右平移
  *   'Q'         原地左转
  *   'E'         原地右转
  *   'P'         停止
  *   '1'~'4'     单轮标定：只转 FL/FR/RL/RR 其中一个（30%），用来核对接线
  *   '0'         停止标定
  ******************************************************************************
  */
#ifndef CAR_H
#define CAR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    CAR_STOP = 0,
    CAR_FWD,        /* 前进 */
    CAR_BACK,       /* 后退 */
    CAR_ARC_L,      /* 前进左转 */
    CAR_ARC_R,      /* 前进右转 */
    CAR_STRAFE_L,   /* 左平移 */
    CAR_STRAFE_R,   /* 右平移 */
    CAR_SPIN_L,     /* 原地左转 */
    CAR_SPIN_R,     /* 原地右转 */
    CAR_BARC_L,     /* 后退左转：左轮快、右轮慢（车头朝左） */
    CAR_BARC_R,     /* 后退右转：右轮快、左轮慢（车头朝右） */
    CAR_MODE_COUNT
} CarMode;

void        Car_Init(void);
void        Car_SetMode(CarMode mode);
void        Car_SetSpeed(uint8_t percent);
CarMode     Car_GetMode(void);
uint8_t     Car_GetSpeed(void);
uint8_t     Car_GetTrimSel(void);    /* 当前微调的通道 0~3 */
const char *Car_GetModeName(void);
uint8_t     Car_HandleCommand(char c);    /* 返回 1 = 已识别并执行 */
uint8_t     Car_HandleCombo(const char *cmd2);  /* 组合动作：FQ/FE/BQ/BE */
void        Car_Calibrate(uint8_t motor); /* 只转某一个电机（标定用），0xFF = 全部停 */
void        Car_GetWheelTargets(int16_t out[4]);  /* 当前四轮目标比例，速度环用 */

#ifdef __cplusplus
}
#endif

#endif /* CAR_H */
