/**
  ******************************************************************************
  * @file    Sync.c
  * @brief   四轮速度环（PI，整数运算）+ 编码器极性自动校准
  *
  * 工作流程
  * ---------------------------------------------------------------------------
  *  1. car.c 记录四轮目标比例（-100~100）
  *  2. 每 50ms 读编码器实测脉冲
  *  3. **自动校准**：如果"目标方向"和"编码器方向"连续相反，就把该轮的
  *     编码器符号翻转；连续 5 次方向一致才算"校准完成"
  *  4. 只有校准完成的轮子才允许 PID 接管（没校准的保持开环，避免乱转）
  *  5. 校准完成后：
  *        比例尺 = 实测 / 目标（取已校准轮子的平均）
  *        期望   = 目标 × 比例尺
  *        误差   = 期望 - 实测
  *        PI     -> 占空比修正（±MOTOR_PID_MAX，单次变化有斜率限制）
  ******************************************************************************
  */
#include "Sync.h"
#include "app_config.h"
#include "car.h"
#include "encoder.h"
#include "motor.h"

#if SYNC_ENABLE

#define SYNC_CAL_SAMPLES    5       /* 连续几次同向判定为校准完成 */
#define SYNC_CAL_TARGET     25      /* 目标绝对值超过这个才参与校准 */
#define SYNC_CAL_MIN_TICKS  3       /* 实测脉冲超过这个才参与校准（滤掉静止噪声） */
#define SYNC_RAMP_STEP      6       /* 每个周期最多让修正量变化多少（防突变） */

static int16_t  s_acc[4];           /* 积分 */
static int8_t   s_out[4];           /* 当前修正量 */
static int16_t  s_last_tgt[4];      /* 上次目标（检测换向） */
static int8_t   s_enc_sign[4];      /* 编码器极性 */
static uint8_t  s_ok[4];            /* 1 = 该轮已校准，可以 PID */
static uint8_t  s_ok_cnt[4];        /* 连续同向计数 */

void Sync_Init(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        s_enc_sign[i] = 1;
        s_ok[i]       = 0U;
        s_ok_cnt[i]   = 0U;
        s_acc[i]      = 0;
        s_out[i]      = 0;
        s_last_tgt[i] = 0;
    }
}

void Sync_Reset(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        s_acc[i]      = 0;
        s_out[i]      = 0;
        s_last_tgt[i] = 0;
        Motor_SetPidTrim(i, 0);
    }
}

int8_t Sync_GetOutput(uint8_t i)
{
    return (i < 4U) ? s_out[i] : 0;
}

void Sync_Task(void)
{
    int16_t  tgt[4];
    int32_t  meas[4];
    int32_t  sum_scale = 0;
    int32_t  scale;
    uint8_t  valid = 0U;
    uint8_t  i;

    Car_GetWheelTargets(tgt);

    /* 全停：清积分和修正，避免下次起步"窜一下" */
    if ((tgt[0] == 0) && (tgt[1] == 0) && (tgt[2] == 0) && (tgt[3] == 0))
    {
        Sync_Reset();
        return;
    }

    /* ---------- 第一步：读实测 + 编码器极性校准 ---------- */
    for (i = 0U; i < 4U; i++)
    {
        meas[i] = (int32_t)Encoder_GetDelta((EncoderID)i) * (int32_t)s_enc_sign[i];

        if ((tgt[i] >= SYNC_CAL_TARGET) || (tgt[i] <= -SYNC_CAL_TARGET))
        {
            if ((meas[i] >= SYNC_CAL_MIN_TICKS) || (meas[i] <= -SYNC_CAL_MIN_TICKS))
            {
                if ((meas[i] * tgt[i]) > 0)
                {
                    if (s_ok_cnt[i] < SYNC_CAL_SAMPLES)
                    {
                        s_ok_cnt[i]++;
                    }
                    else
                    {
                        s_ok[i] = 1U;           /* 校准完成 */
                    }
                }
                else
                {
                    /* 方向相反：翻转编码器符号，重新计数 */
                    s_enc_sign[i] = (int8_t)(-s_enc_sign[i]);
                    meas[i]       = -meas[i];
                    s_ok_cnt[i]   = 0U;
                    s_ok[i]       = 0U;
                    s_acc[i]      = 0;
                }
            }
        }

        /* 换向或停车：清积分 */
        if (((tgt[i] > 0) && (s_last_tgt[i] < 0)) ||
            ((tgt[i] < 0) && (s_last_tgt[i] > 0)) ||
            (tgt[i] == 0))
        {
            s_acc[i] = 0;
        }
        s_last_tgt[i] = tgt[i];
    }

    /* ---------- 第二步：用已校准的轮子估算"比例尺" ---------- */
    for (i = 0U; i < 4U; i++)
    {
        if ((s_ok[i] != 0U) && ((tgt[i] >= 20) || (tgt[i] <= -20)))
        {
            sum_scale += (meas[i] * 100) / tgt[i];
            valid++;
        }
    }

    if (valid == 0U)
    {
        return;                 /* 还没校准好，先保持开环 */
    }

    scale = sum_scale / (int32_t)valid;

    if (scale > 600) { scale = 600; }
    if (scale < 0)   { scale = 0; }

    /* ---------- 第三步：PI 输出 ---------- */
    for (i = 0U; i < 4U; i++)
    {
        int32_t want;
        int32_t err;
        int32_t out;
        int32_t delta;

        if ((s_ok[i] == 0U) || (tgt[i] == 0))
        {
            s_acc[i] = 0;
            s_out[i] = 0;
            Motor_SetPidTrim(i, 0);
            continue;
        }

        want = (int32_t)tgt[i] * scale / 100;
        err  = want - meas[i];

        /* 右前/右后电机的目标符号是负的（car.c 里 k_sign = -1，电机线反接）。
         * 对负目标："误差"按有符号速度算会反号：实测比目标快时 want-meas 反而是正的。
         * 这里统一成"占空比该加(+)还是该减(-)"的方向，否则速度环变成正反馈
         * （越快的轮子越加占空比）。 */
        if (tgt[i] < 0)
        {
            err = -err;
        }

        if ((err < (int32_t)MOTOR_PID_DEADBAND) && (err > -(int32_t)MOTOR_PID_DEADBAND))
        {
            err = 0;
        }

        /* ---- 空转/打滑保护 ----
         * 实测转速远超期望（腾空、轮子打滑、从台阶冲下）时：
         *   不修正、不清零，只把积分慢慢泄放，保持上次输出。
         * 这样落地瞬间不会出现"猛补一脚"。 */
        {
            int32_t abs_want = (want  < 0) ? -want  : want;
            int32_t abs_meas = (meas[i] < 0) ? -meas[i] : meas[i];
            int32_t abs_err  = (err < 0) ? -err : err;

            if ((abs_want > 20) && (abs_meas > (abs_want + (abs_want / 2) + 20)))
            {
                s_acc[i] = (int16_t)((int32_t)s_acc[i] * 3 / 4);   /* 泄放积分 */
                continue;                                          /* 本轮不输出 */
            }

            /* 误差很大（堵转/急加速）时不积分，防止积分饱和 */
            if (abs_err <= 40)
            {
                s_acc[i] += (int16_t)err;
                if (s_acc[i] > 300)  { s_acc[i] = 300; }
                if (s_acc[i] < -300) { s_acc[i] = -300; }
            }
            else
            {
                s_acc[i] = (int16_t)((int32_t)s_acc[i] * 3 / 4);
            }
        }

        out = (err * (int32_t)MOTOR_PID_KP) / 100
            + ((int32_t)s_acc[i] * (int32_t)MOTOR_PID_KI) / 100;

        if (out > (int32_t)MOTOR_PID_MAX)  { out = (int32_t)MOTOR_PID_MAX; }
        if (out < -(int32_t)MOTOR_PID_MAX) { out = -(int32_t)MOTOR_PID_MAX; }

        /* 斜率限制：每 50ms 最多变化 SYNC_RAMP_STEP，避免突变 */
        delta = out - (int32_t)s_out[i];
        if (delta > SYNC_RAMP_STEP)   { delta = SYNC_RAMP_STEP; }
        if (delta < -SYNC_RAMP_STEP)  { delta = -SYNC_RAMP_STEP; }

        s_out[i] = (int8_t)((int32_t)s_out[i] + delta);
        Motor_SetPidTrim(i, s_out[i]);
    }
}

#else   /* SYNC_ENABLE == 0 */

void Sync_Init(void)  { }
void Sync_Reset(void) { }
void Sync_Task(void)  { }
int8_t Sync_GetOutput(uint8_t i) { (void)i; return 0; }

#endif
