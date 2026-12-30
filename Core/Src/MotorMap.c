/**
  ******************************************************************************
  * @file    MotorMap.c
  * @brief   电机通道识别（不经过 k_channel 映射，直接驱动四个原始通道）
  *
  * 时序（循环）：
  *   FL 通道转 2s → 停 1s → FR 转 2s → 停 1s → RL 转 2s → 停 1s
  *   → RR 转 2s → 停 1s → 回到 FL …
  *
  * 识别用 40% 档（实际占空比约 82%），转速不快，方便观察。
  * 注意：这里用的是 Motor_Set 直接驱动通道，所以看到的就是"代码通道"
  * 对应的物理轮子，和 k_channel 表里填的东西无关。
  ******************************************************************************
  */
#include "MotorMap.h"
#include "main.h"
#include "motor.h"

#if MOTOR_MAP_ENABLE

#define MAP_SPIN_MS     2000U    /* 每个通道转 2 秒 */
#define MAP_PAUSE_MS    1000U    /* 中间停 1 秒 */
#define MAP_DUTY        60       /* 40% 档 */
#define MAP_ROUNDS      2U       /* 跑几轮（一轮 = FL/FR/RL/RR 各一次） */

static const MotorID s_map_ch[4] =
{
    MOTOR_FL, MOTOR_FR, MOTOR_RL, MOTOR_RR
};

/* ---------------------------------------------------------------------------
 * 每一路的转动方向：+1 = 正转（轮子顶部朝车头），-1 = 反转
 * 下标顺序和 s_map_ch 一致：0=FL 1=FR 2=RL 3=RR
 *
 * 识别时发现某个轮子"朝后转"，就把对应项改成 -1 再烧录，
 * 这样看到的四个轮子都朝前，方便对照位置。
 * 注意：这里只影响识别模式，正常行驶的方向由 car.c 的 k_sign 决定。
 * ------------------------------------------------------------------------- */
static const int8_t s_map_dir[4] =
{
    +1,   /* 第 1 步：FL 通道 */
    -1,   /* 第 2 步：FR 通道（右前实测向后，改成 -1 就向前） */
    +1,   /* 第 3 步：RL 通道 */
    -1    /* 第 4 步：RR 通道 */
};

static uint8_t  s_step    = 0U;    /* 0~3：当前第几个通道 */
static uint8_t  s_round   = 0U;    /* 已跑完的轮数 */
static uint8_t  s_phase   = 0U;    /* 0=正在转，1=暂停 */
static uint8_t  s_started = 0U;
static uint32_t s_t0      = 0U;

static void map_start(uint8_t step, uint32_t now)
{
    s_step  = step;
    s_phase = 0U;
    s_t0    = now;

    Motor_StopAll();
    Motor_Set(s_map_ch[step], (int16_t)(s_map_dir[step] * MAP_DUTY));
}

void MotorMap_Init(void)
{
    s_step    = 0U;
    s_round   = 0U;
    s_phase   = 0U;
    s_started = 0U;
    s_t0      = 0U;

    Motor_StopAll();
}

void MotorMap_Task(void)
{
    uint32_t now = HAL_GetTick();

    if (s_started == 0U)
    {
        s_started = 1U;
        map_start(0U, now);               /* 从 FL 通道开始 */
        return;
    }

    if (s_phase == 2U)                    /* 已经跑完指定轮数：停住不动 */
    {
        return;
    }

    if (s_phase == 0U)                    /* 正在转 */
    {
        if ((now - s_t0) >= MAP_SPIN_MS)
        {
            Motor_StopAll();
            s_phase = 1U;
            s_t0    = now;
        }
    }
    else                                  /* 暂停 1 秒 */
    {
        if ((now - s_t0) >= MAP_PAUSE_MS)
        {
            if (s_step == 3U)
            {
                s_round++;
            }

            if (s_round >= MAP_ROUNDS)
            {
                s_phase = 2U;              /* 跑完指定轮数：停止，不再动作 */
                Motor_StopAll();
                return;
            }

            map_start((uint8_t)((s_step + 1U) % 4U), now);
        }
    }
}

#else   /* MOTOR_MAP_ENABLE == 0 */

void MotorMap_Init(void) { }
void MotorMap_Task(void) { }

#endif /* MOTOR_MAP_ENABLE */
