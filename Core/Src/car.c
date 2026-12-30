/**
  ******************************************************************************
  * @file    car.c
  * @brief   麦轮小车运动控制（标准四轮运动学 + 前进/后退转弯）
  *
  * 蓝牙命令
  * ---------------------------------------------------------------------------
  *   '+' / '-'   速度 ±10%
  *   'F' 'B'     前进 / 后退
  *   'A' 'D'     平移（A=右移、D=左移，实测接线如此）
  *   'Q' 'E'     原地左转 / 右转
  *   'P'         停止
  *   /FQ/ /FE/   前进左转 / 前进右转
  *   /BQ/ /BE/   后退车头朝右 / 朝左
  *   'C1'~'C4'   单轮标定（C0 停止）
  ******************************************************************************
  */
#include "car.h"
#include "app_config.h"
#include "motor.h"

/* 逻辑轮 -> 实际电机通道 */
static const MotorID k_channel[4] =
{
    MOTOR_FL,   /* 左前 <- 通道 FL（模块1 A） */
    MOTOR_FR,   /* 右前 <- 通道 FR（模块2 A） */
    MOTOR_RL,   /* 左后 <- 通道 RL（模块1 B） */
    MOTOR_RR    /* 右后 <- 通道 RR（模块2 B） */
};

/* 方向修正：哪个轮子实际转向和代码相反，就把它对应的 +1 改成 -1
 * （等价于把该电机的两根线对调，不用动硬件）。
 *
 * 当前取值已和 MotorMap.c 的 s_map_dir 同步（即实测"各通道正转"的方向）：
 *   FL +1、FR -1、RL +1、RR -1
 * 以后如果重新插线，先跑 MotorMap 识别，再把这张表照抄过来即可。 */
static const int8_t k_sign[4] =
{
    +1,   /* 左前 */
    -1,   /* 右前 */
    +1,   /* 左后 */
    -1    /* 右后 */
};

static CarMode s_mode  = CAR_STOP;
static uint8_t s_speed = 0;        /* 0 ~ 100 */
static int8_t  s_cal   = -1;       /* >= 0 表示正在单轮测试（0~3），屏幕显示 CAL-x */
static uint8_t s_trim_sel = 0U;    /* 当前正在微调的通道（0=FL 1=FR 2=RL 3=RR） */

/* 最近一次分给四个轮子的目标比例（-100~100），给速度环当参考 */
static int16_t s_wheel[4];

/* ---------------------------------------------------------------------------
 * 按照当前模式把速度分给四个轮子
 * ------------------------------------------------------------------------- */
static void car_apply(void)
{
    int16_t s  = (int16_t)s_speed;
    int16_t h  = (int16_t)((s * CAR_ARC_INNER_PCT) / 100);   /* 内侧轮速度 */
    int16_t o  = (int16_t)((s * CAR_ARC_OUTER_PCT) / 100);   /* 外侧轮速度 */
    int16_t sp = (int16_t)((s * CAR_SPIN_PCT) / 100);        /* 原地转速度 */

    /* 原地转的最低速度：速度档很低时，按比例算出来只有零点几，
     * 占空比接近死区，电机根本不转（表现为"有时能转有时不动"）。
     * 这里给个下限，保证任何速度档都能转得动。 */
    if (sp < (int16_t)CAR_SPIN_MIN_PCT)
    {
        sp = (int16_t)CAR_SPIN_MIN_PCT;
    }

    /* 平移专用：每一路单独缩放（见 app_config.h 的 STRAFE_TRIM_*） */
    int16_t sf = (int16_t)((s * (100 + STRAFE_TRIM_FL)) / 100);
    int16_t sg = (int16_t)((s * (100 + STRAFE_TRIM_FR)) / 100);
    int16_t sh = (int16_t)((s * (100 + STRAFE_TRIM_RL)) / 100);
    int16_t si = (int16_t)((s * (100 + STRAFE_TRIM_RR)) / 100);

    int16_t fl = 0;
    int16_t fr = 0;
    int16_t rl = 0;
    int16_t rr = 0;

    switch (s_mode)
    {
        case CAR_FWD:           /* 前进 */
            fl = s;   fr = s;   rl = s;   rr = s;
            break;

        case CAR_BACK:          /* 后退 */
            fl = -s;  fr = -s;  rl = -s;  rr = -s;
            break;

        case CAR_ARC_L:         /* 前进左转：右侧快、左侧慢 */
            fl = h;   rl = h;   fr = o;   rr = o;
            break;

        case CAR_ARC_R:         /* 前进右转：左侧快、右侧慢 */
            fl = o;   rl = o;   fr = h;   rr = h;
            break;

        case CAR_STRAFE_L:      /* 左平移：左前+/右前-/左后-/右后+ */
            fl = sf;  fr = -sg; rl = -sh; rr = si;
            break;

        case CAR_STRAFE_R:      /* 右平移：左前-/右前+/左后+/右后- */
            fl = -sf; fr = sg;  rl = sh;  rr = -si;
            break;

        case CAR_SPIN_L:        /* 原地左转：左轮后退、右轮前进 */
            fl = -sp; rl = -sp; fr = sp;  rr = sp;
            break;

        case CAR_SPIN_R:        /* 原地右转：左轮前进、右轮后退 */
            fl = sp;  rl = sp;  fr = -sp; rr = -sp;
            break;

        case CAR_BARC_L:        /* 后退左转：左轮快、右轮慢，车头朝左 */
            fl = -o;  rl = -o;  fr = -h;  rr = -h;
            break;

        case CAR_BARC_R:        /* 后退右转：右轮快、左轮慢，车头朝右 */
            fl = -h;  rl = -h;  fr = -o;  rr = -o;
            break;

        case CAR_STOP:
        default:
            fl = fr = rl = rr = 0;
            break;
    }

    /* 超范围时按最大值等比缩放，保持方向不变（而不是简单削顶） */
    {
        int16_t m = 0;

        if (fl > m)  { m = fl; }   if (fl < -m) { m = (int16_t)-fl; }
        if (fr > m)  { m = fr; }   if (fr < -m) { m = (int16_t)-fr; }
        if (rl > m)  { m = rl; }   if (rl < -m) { m = (int16_t)-rl; }
        if (rr > m)  { m = rr; }   if (rr < -m) { m = (int16_t)-rr; }

        if (m > 100)
        {
            fl = (int16_t)((int32_t)fl * 100 / m);
            fr = (int16_t)((int32_t)fr * 100 / m);
            rl = (int16_t)((int32_t)rl * 100 / m);
            rr = (int16_t)((int32_t)rr * 100 / m);
        }
    }

    Motor_Set(k_channel[0], (int16_t)(k_sign[0] * fl));   /* 左前 */
    Motor_Set(k_channel[1], (int16_t)(k_sign[1] * fr));   /* 右前 */
    Motor_Set(k_channel[2], (int16_t)(k_sign[2] * rl));   /* 左后 */
    Motor_Set(k_channel[3], (int16_t)(k_sign[3] * rr));   /* 右后 */

    /* 记录本轮目标（已按方向修正），速度环用它算期望比例 */
    s_wheel[0] = (int16_t)(k_sign[0] * fl);
    s_wheel[1] = (int16_t)(k_sign[1] * fr);
    s_wheel[2] = (int16_t)(k_sign[2] * rl);
    s_wheel[3] = (int16_t)(k_sign[3] * rr);
}

/**
  * @brief  取出当前四轮目标速度比例（-100~100），速度环用
  */
void Car_GetWheelTargets(int16_t out[4])
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        out[i] = s_wheel[i];
    }
}

void Car_Init(void)
{
    s_mode  = CAR_STOP;
    s_speed = CAR_DEFAULT_SPEED;      /* 上电默认速度档 */
    s_cal   = -1;
    car_apply();
}

void Car_SetMode(CarMode mode)
{
    s_cal  = -1;
    s_mode = mode;
    car_apply();
}

void Car_SetSpeed(uint8_t percent)
{
    s_cal = -1;

    if (percent > MOTOR_SPEED_MAX)
    {
        percent = MOTOR_SPEED_MAX;
    }
    s_speed = percent;
    car_apply();
}

CarMode Car_GetMode(void)
{
    return s_mode;
}

uint8_t Car_GetSpeed(void)
{
    return s_speed;
}

uint8_t Car_GetTrimSel(void)
{
    return s_trim_sel;
}

const char *Car_GetModeName(void)
{
    switch (s_mode)
    {
        case CAR_FWD:      return "FWD";
        case CAR_BACK:     return "BACK";
        case CAR_ARC_L:    return "LEFT-T";
        case CAR_ARC_R:    return "RIGHT-T";
        case CAR_STRAFE_L: return "LEFT";
        case CAR_STRAFE_R: return "RIGHT";
        case CAR_SPIN_L:   return "SPIN-L";
        case CAR_SPIN_R:   return "SPIN-R";
        case CAR_BARC_L:   return "B-LEFT";
        case CAR_BARC_R:   return "B-RIGHT";
        case CAR_STOP:
        default:           return "STOP";
    }
}

/**
  * @brief  单轮测试：只转一个逻辑轮（40%），其它停
  * @param  motor 0=左前 1=右前 2=左后 3=右后；0xFF = 全部停
  */
void Car_Calibrate(uint8_t motor)
{
    s_mode  = CAR_STOP;
    s_speed = 0;
    Motor_StopAll();

    if (motor < 4U)
    {
        s_cal = (int8_t)motor;
        Motor_Set(k_channel[motor], (int16_t)(k_sign[motor] * 40));
    }
    else
    {
        s_cal = -1;
    }
}

/**
  * @brief  组合动作命令（App 发送 /FQ/ 这种两字母组合）
  * @param  cmd2 两个字符，例如 "FQ"
  * @retval 1 = 已识别
  * @note   FQ=前进左转  FE=前进右转
  *         BQ=后退车头朝右（右侧电机快）
  *         BE=后退车头朝左（左侧电机快）
  */
uint8_t Car_HandleCombo(const char *cmd2)
{
    CarMode m;

    if ((cmd2[0] == 'F') && (cmd2[1] == 'Q'))      { m = CAR_ARC_L;  }   /* 前进左转 */
    else if ((cmd2[0] == 'F') && (cmd2[1] == 'E')) { m = CAR_ARC_R;  }   /* 前进右转 */
    else if ((cmd2[0] == 'B') && (cmd2[1] == 'Q')) { m = CAR_BARC_R; }   /* 后退，车头朝右 */
    else if ((cmd2[0] == 'B') && (cmd2[1] == 'E')) { m = CAR_BARC_L; }   /* 后退，车头朝左 */
    else
    {
        return 0U;
    }

    s_cal  = -1;
    s_mode = m;

    if (s_speed == 0U)
    {
        s_speed = MOTOR_SPEED_STEP;      /* 停着时先给一档，避免"按了没反应" */
    }

    car_apply();
    return 1U;
}

/**
  * @brief  处理一个蓝牙字符
  * @retval 1 = 是有效命令；0 = 不认识
  */
uint8_t Car_HandleCommand(char c)
{
    uint16_t speed;
    uint8_t  dir_cmd = 0U;      /* 1 = 方向命令（速度 0 时自动给一档） */

    /* 除单轮测试命令外，任何命令都退出 CAL 显示 */
    if (!(((c >= '1') && (c <= '4')) || (c == '0')))
    {
        s_cal = -1;
    }

    switch (c)
    {
        /* ---- 调速：只改档位，不改变运动状态 ---- */
        case '+':
        case '=':
            speed = (uint16_t)s_speed + MOTOR_SPEED_STEP;
            if (speed > MOTOR_SPEED_MAX)
            {
                speed = MOTOR_SPEED_MAX;
            }
            s_speed = (uint8_t)speed;

            /* 注意：这里不再自动切到前进。
             * 按 + 只是把档位调高，车保持当前状态（停着就还是停着）。 */
            car_apply();
            return 1U;

        case '-':
        case '_':
            if (s_speed >= MOTOR_SPEED_STEP)
            {
                s_speed = (uint8_t)(s_speed - MOTOR_SPEED_STEP);
            }
            else
            {
                s_speed = 0;
            }
            car_apply();
            return 1U;

        /* ---- 方向 ---- */
        case 'F':
        case 'f':
            s_mode = CAR_FWD;
            dir_cmd = 1U;
            break;

        case 'B':
        case 'b':
            s_mode = CAR_BACK;
            dir_cmd = 1U;
            break;

        /* 前进左转 / 前进右转：App 的 LB / RB（以及键盘 ←/→）常直接发这两个字符，
         * 之前删掉后这两类按键就完全没反应了，这里恢复。 */
        case 'L':
        case 'l':
            s_mode = CAR_ARC_L;
            dir_cmd = 1U;
            break;

        case 'R':
        case 'r':
            s_mode = CAR_ARC_R;
            dir_cmd = 1U;
            break;

        /* 注意：实测 A 键对应的是"向右平移"、D 对应"向左平移"
         * （麦轮滚子方向/接线导致的），所以这里把 A/D 和模式反过来映射。 */
        case 'A':
        case 'a':
            s_mode = CAR_STRAFE_R;      /* A 键 = 右平移 */
            dir_cmd = 1U;
            break;

        case 'D':
        case 'd':
            s_mode = CAR_STRAFE_L;      /* D 键 = 左平移 */
            dir_cmd = 1U;
            break;

        case 'Q':
        case 'q':
            s_mode = CAR_SPIN_L;
            dir_cmd = 1U;
            break;

        case 'E':
        case 'e':
            s_mode = CAR_SPIN_R;
            dir_cmd = 1U;
            break;

        /* ---- 停止 ---- */
        case 'P':
        case 'p':
            s_mode = CAR_STOP;
            break;

        /* 数字键已改作步进细分（在 main.c 里处理），这里不再响应 */
        case '1':
        case '2':
        case '3':
        case '4':
        case '5':
        case '7':
        case '8':
        case '0':
            return 0U;

        default:
            return 0U;
    }

    /* 方向命令时如果速度还是 0（上电默认、或刚按 '-' 减到 0），先给一档 10%，
     * 否则按了方向键车不动，很容易以为"没反应"。按 'P' 不受这个影响。 */
    if ((dir_cmd != 0U) && (s_speed == 0U))
    {
        s_speed = MOTOR_SPEED_STEP;
    }

    car_apply();
    return 1U;
}
