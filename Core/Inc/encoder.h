/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   四路 MG310 霍尔编码器
  *          FL/FR 用 TIM2/TIM1 硬件正交解码，RL/RR 用 EXTI 软件四倍频
  *
  * 四路都是四倍频计数，输出轴一圈 1560 个计数（13 线 × 30 减速比 × 4）。
  * 主循环每 ENC_SAMPLE_MS(50ms) 调一次 Encoder_Update() 即可得到四轮转速。
  ******************************************************************************
  */
#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    ENC_FL = 0,     /* PA0/PA1   TIM2 硬件 */
    ENC_FR,         /* PA8/PA9   TIM1 硬件 */
    ENC_RL,         /* PA4/PA5   EXTI 软件 */
    ENC_RR,         /* PA10/PA11 EXTI 软件 */
    ENC_COUNT
} EncoderID;

void    Encoder_Init(void);                 /* 两路硬件 + 两路 EXTI */
void    Encoder_Update(uint32_t dt_ms);     /* 采样一次：四路一起更新 */
void    Encoder_Reset(void);

int32_t Encoder_GetCount(EncoderID id);     /* 累计脉冲（四倍频，带符号） */
int32_t Encoder_GetDelta(EncoderID id);     /* 最近 50ms 的脉冲数 */
int32_t Encoder_GetRpmX10(EncoderID id);    /* 转速 ×10（0.1rpm，已滤波） */
int32_t Encoder_GetRevX100(EncoderID id);   /* 累计圈数 ×100 */
int8_t  Encoder_GetDirection(EncoderID id); /* 1=正转 -1=反转 0=静止 */

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
