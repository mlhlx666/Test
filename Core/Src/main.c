/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_config.h"
#include "motor.h"
#include "encoder.h"
#include "Sync.h"
#include "bluetooth.h"
#include "display.h"
#include "text.h"
#include "car.h"
#include "MotorMap.h"
#include "Stepper.h"
#include "Sonar.h"
#include "Servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t s_last_enc_ms = 0;   /* 上一次采样编码器的时刻 */
static uint32_t s_sonar_ms    = 0;   /* 上一次超声波测距的时刻 */
static uint32_t s_last_rx_ms  = 0;   /* 最后一次收到蓝牙数据的时刻（失联保护） */
static uint8_t  s_link_lost   = 0;   /* 1 = 已判定蓝牙失联 */
static uint32_t s_spin_tick   = 0;   /* 最后一次原地转命令的时刻 */
static uint8_t  s_blocked     = 0;   /* 1 = 前方有障碍，禁止前进 */

/* ---------------------------------------------------------------------------
 * 硬件自检：上电就让左前电机一直转（40%）
 *   1 = 开（测试用），0 = 关（正常固件）
 * 对应逻辑轮：0=左前 1=右前 2=左后 3=右后
 * ------------------------------------------------------------------------- */
#define FL_SPIN_TEST      0
#define FL_PIN_TEST       0     /* 纯引脚翻转自检（临时，已关闭） */
#define FL_SPIN_MOTOR     0

#define SONAR_STOP_CM    9U     /* 小于这个距离就停 */
#define SONAR_CLEAR_CM   15U    /* 大于这个距离才解除 */
#define SONAR_DEBUG      0      /* 1 = 每 500ms 打印距离 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_HandleChar(char c);
static void App_SendStatus(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  把当前状态回发给手机（串口助手也能看到）
  * @note   格式："MODE=FWD SPD=50 AVG=119.6\r\n"
  */
static void App_SendStatus(void)
{
  char    msg[96];
  Text_t  t;
  int32_t sum = 0;
  uint8_t i;

  /* ---- 限流：串口是阻塞发送，一帧约 50ms，不能每条命令都发 ----
   * 1) 最快 100ms 一帧（10 帧/秒）
   * 2) 模式和速度都没变时，500ms 内不重复 */
  {
    static uint32_t s_last_ms = 0;
    static uint8_t  s_last_mode = 0xFFU;
    static uint8_t  s_last_spd  = 0xFFU;

    uint32_t now = HAL_GetTick();
    uint8_t  md  = (uint8_t)Car_GetMode();
    uint8_t  sp  = Car_GetSpeed();

    if ((now - s_last_ms) < 100U)
    {
      return;
    }
    if ((md == s_last_mode) && (sp == s_last_spd) && ((now - s_last_ms) < 500U))
    {
      return;
    }

    s_last_ms   = now;
    s_last_mode = md;
    s_last_spd  = sp;
  }

  for (i = 0; i < (uint8_t)ENC_COUNT; i++)
  {
    int32_t v = Encoder_GetRpmX10((EncoderID)i);
    sum += (v < 0) ? -v : v;
  }

  Text_Init(&t, msg, sizeof(msg));
  Text_Str(&t, "MODE=");
  Text_Str(&t, Car_GetModeName());
  Text_Str(&t, " SPD=");
  Text_UInt(&t, Car_GetSpeed(), 1U);
  Text_Str(&t, " AVG=");
  Text_Dec(&t, sum / (int32_t)ENC_COUNT, 1U, 1U);

  /* 运行时可调的占空比补偿：T:FL/FR/RL/RR，S=当前选中通道 */
  Text_Str(&t, " T:");
  Text_Int(&t, Motor_GetTrim(0U), 1U);
  Text_Char(&t, '/');
  Text_Int(&t, Motor_GetTrim(1U), 1U);
  Text_Char(&t, '/');
  Text_Int(&t, Motor_GetTrim(2U), 1U);
  Text_Char(&t, '/');
  Text_Int(&t, Motor_GetTrim(3U), 1U);
  Text_Str(&t, " S=");
  Text_UInt(&t, Car_GetTrimSel(), 1U);
  Text_Str(&t, "\r\n");

  BT_Send(msg);
}


/* ---------------------------------------------------------------------------
 * 步进细分命令：直接发分数，例如
 *   "1/2"   "1/4"   "1/8"   "1/16"
 * 结尾带不带换行都可以（收到非数字字符或换行就判定）。
 * 默认 1/4。
 * ------------------------------------------------------------------------- */
static char     s_frac[8];
static uint8_t  s_frac_len   = 0U;
static uint8_t  s_frac_mode  = 0U;
static uint32_t s_frac_tick  = 0U;
static uint8_t  s_cal_pending = 0U;   /* 收到 'C'，等下一个数字做单轮标定 */

/* 舵机角度命令：X<角度> = 舵机1(PB0)，Y<角度> = 舵机2(PB1) */
static char     s_sv_buf[5];
static uint8_t  s_sv_len = 0U;
static uint8_t  s_sv_ch  = 0U;        /* 1 = X，2 = Y */
static uint32_t s_sv_tick = 0U;       /* 收到最后一个数字的时刻 */

/* 组合动作 /FQ/ 这类：收到第一个 / 开始收集，第二个 / 结束 */
static char     s_sl_buf[4];
static uint8_t  s_sl_len  = 0U;
static uint8_t  s_sl_mode = 0U;
static uint32_t s_sl_tick = 0U;   /* 最近一次收到 / 命令字符的时刻（超时保护） */

/* 把已收集的舵机角度命令执行掉（收到结束符或静默超时时调用） */
static void app_servo_apply(void)
{
  if (s_sv_len > 0U)
  {
    uint16_t deg = 0U;
    uint8_t  i;

    for (i = 0U; i < s_sv_len; i++)
    {
      deg = (uint16_t)(deg * 10U + (uint16_t)(s_sv_buf[i] - '0'));
    }

    /* 舵机1 上限 85°，舵机2 上限 180°（各自判断） */
    {
      uint16_t lim = (s_sv_ch == 1U) ? (uint16_t)SERVO1_MAX_DEG : (uint16_t)SERVO2_MAX_DEG;

      if (deg > lim)
      {
        if (lim == (uint16_t)SERVO1_MAX_DEG)
        {
          BT_Send("ERR:>85\r\n");
        }
        else
        {
          BT_Send("ERR:>180\r\n");
        }
      }
      else
      {
        Text_t txt;
        char   msg[24];

        Servo_SetAngle((uint8_t)(s_sv_ch - 1U), (uint8_t)deg);

        Text_Init(&txt, msg, sizeof(msg));
        Text_Str(&txt, (s_sv_ch == 1U) ? "SERVO1:" : "SERVO2:");
        Text_UInt(&txt, (uint16_t)deg, 1U);
        Text_Str(&txt, "\r\n");
        BT_Send(msg);
      }
    }
  }

  s_sv_ch  = 0U;
  s_sv_len = 0U;
}

static uint8_t app_frac_code(const char *s)
{
  if ((s[0] != '1') || (s[1] != '/'))
  {
    return 0xFFU;
  }

  if ((s[2] == '2') && (s[3] == '\0'))                    { return 1U; }  /* 1/2  */
  if ((s[2] == '4') && (s[3] == '\0'))                    { return 2U; }  /* 1/4  */
  if ((s[2] == '8') && (s[3] == '\0'))                    { return 0U; }  /* 1/8  */
  if ((s[2] == '1') && (s[3] == '6') && (s[4] == '\0'))   { return 3U; }  /* 1/16 */

  return 0xFFU;
}

static void app_frac_apply(void)
{
  uint8_t code;

  s_frac[s_frac_len] = '\0';
  code = app_frac_code(s_frac);

  if (code != 0xFFU)
  {
    Stepper_SetMicrostep(code);

    if (code == 0U)      { BT_Send("MS:1/8\r\n");  }
    else if (code == 1U) { BT_Send("MS:1/2\r\n");  }
    else if (code == 2U) { BT_Send("MS:1/4\r\n");  }
    else                 { BT_Send("MS:1/16\r\n"); }
  }
  else
  {
    BT_Send("MS:ERR\r\n");
  }

  s_frac_mode = 0U;
  s_frac_len  = 0U;
}

/**
  * @brief  蓝牙命令分发
  *         '+'/'-' 调速，'F'/'B' 前后，'A'/'D' 平移，'Q'/'E' 原地转，'P' 停
  *         /FQ/ /FE/ /BQ/ /BE/ 组合动作（前进/后退转弯）
  *         'U'/'J'/'S'/'H' 步进升降，'X'/'Y' 舵机
  *         "1/2" "1/4" "1/8" "1/16" 切换步进细分；"C1"~"C4" 单轮标定
  */
static void App_HandleChar(char c)
{
  /* 收到任何字符都算"链路还活着" */
  s_last_rx_ms = HAL_GetTick();
  s_link_lost  = 0U;

  /* ---- 组合动作：/FQ/ /FE/ /BQ/ /BE/（App 的按钮格式） ---- */
  if (s_sl_mode != 0U)
  {
    if (c == '/')
    {
      s_sl_buf[s_sl_len] = '\0';

      if (s_sl_len == 2U)
      {
        if (Car_HandleCombo(s_sl_buf) != 0U)
        {
          App_SendStatus();
        }
        else
        {
          BT_Send("ERR:CMD\r\n");
        }
      }
      else if (s_sl_len == 1U)
      {
        if (Car_HandleCommand(s_sl_buf[0]) != 0U)
        {
          App_SendStatus();
        }
      }

      s_sl_mode = 0U;
      s_sl_len  = 0U;
      return;
    }

    /* 第一个字符就不是 F/B：这个 '/' 多半是误码或只是分隔符，
     * 立刻退出组合模式，把这个字符当普通命令往下处理。
     * （以前这里会把它吞掉 300ms，表现就是"按什么都不动"） */
    if ((s_sl_len == 0U) && (c != 'F') && (c != 'f') && (c != 'B') && (c != 'b'))
    {
      s_sl_mode = 0U;
      s_sl_len  = 0U;
    }
    else
    {
      if (s_sl_len < 3U)
      {
        s_sl_buf[s_sl_len] = c;
        s_sl_len++;
      }
      s_sl_tick = HAL_GetTick();
      return;
    }
  }

  /* 细分命令（1/2、1/4、1/8、1/16）里也有 '/'，
   * 正在收细分时必须让 '/' 进细分解析，不能当成组合命令的开头。 */
  if ((c == '/') && (s_frac_mode == 0U))
  {
    s_sl_mode = 1U;
    s_sl_len  = 0U;
    s_sl_tick = HAL_GetTick();
    return;
  }

  /* ---- 细分命令收集中 ---- */
  if (s_frac_mode != 0U)
  {
    if ((c == '\r') || (c == '\n'))
    {
      app_frac_apply();
      return;
    }

    if (s_frac_len < (sizeof(s_frac) - 1U))
    {
      s_frac[s_frac_len] = c;
      s_frac_len++;
      s_frac[s_frac_len] = '\0';

      /* 已经凑成完整分数，且当前字符不是数字 -> 立即执行 */
      if ((c < '0') || (c > '9'))
      {
        if (app_frac_code(s_frac) != 0xFFU)
        {
          app_frac_apply();
        }
      }
    }
    return;
  }

  /* ---- 舵机命令：X<角度> = 舵机1，Y<角度> = 舵机2
   *      X+ / X- 每次 ±5°，Y+ / Y- 同理 ---- */
  if (s_sv_ch != 0U)
  {
    /* 相对微调：+ / -（舵机1 每次 ±10°，舵机2 每次 ±30°） */
    if ((c == '+') || (c == '=') || (c == '-') || (c == '_'))
    {
      int16_t ang  = (int16_t)Servo_GetAngle((uint8_t)(s_sv_ch - 1U));
      int16_t step = (s_sv_ch == 1U) ? (int16_t)SERVO1_STEP_DEG : (int16_t)SERVO2_STEP_DEG;

      if ((c == '+') || (c == '='))
      {
        ang = (int16_t)(ang + step);
      }
      else
      {
        ang = (int16_t)(ang - step);
      }

      /* 超过上限：报错，不动作（舵机1 上限 85°，舵机2 上限 180°） */
      {
        int16_t lim = (s_sv_ch == 1U) ? (int16_t)SERVO1_MAX_DEG : (int16_t)SERVO2_MAX_DEG;

        if (ang > lim)
        {
          if (lim == (int16_t)SERVO1_MAX_DEG)
          {
            BT_Send("ERR:>85\r\n");
          }
          else
          {
            BT_Send("ERR:>180\r\n");
          }
          s_sv_ch  = 0U;
          s_sv_len = 0U;
          return;
        }
      }

      if (ang < 0) { ang = 0; }

      Servo_SetAngle((uint8_t)(s_sv_ch - 1U), (uint8_t)ang);

      {
        Text_t txt;
        char   msg[24];

        Text_Init(&txt, msg, sizeof(msg));
        Text_Str(&txt, (s_sv_ch == 1U) ? "SERVO1:" : "SERVO2:");
        Text_UInt(&txt, (uint16_t)ang, 1U);
        Text_Str(&txt, "\r\n");
        BT_Send(msg);
      }

      s_sv_ch  = 0U;
      s_sv_len = 0U;
      return;
    }

    if ((c >= '0') && (c <= '9'))
    {
      if (s_sv_len < 3U)
      {
        s_sv_buf[s_sv_len] = c;
        s_sv_len++;
        s_sv_tick = HAL_GetTick();     /* 记录最后一个数字的时间 */
      }
      return;
    }

    /* 收到非数字（换行/空格等）：立即执行 */
    app_servo_apply();
    return;
  }

  if ((c == 'X') || (c == 'x'))
  {
    s_sv_ch  = 1U;
    s_sv_len = 0U;
    s_sv_tick = HAL_GetTick();   /* 刷新时间：否则主循环 120ms 超时会立刻把它清掉 */
    return;
  }
  if ((c == 'Y') || (c == 'y'))
  {
    s_sv_ch  = 2U;
    s_sv_len = 0U;
    s_sv_tick = HAL_GetTick();   /* 同上 */
    return;
  }

  /* ---- 单轮标定：C + 1~4，C0 停止 ---- */
  if (s_cal_pending != 0U)
  {
    s_cal_pending = 0U;

    if ((c >= '1') && (c <= '4'))
    {
      Car_Calibrate((uint8_t)(c - '1'));
      BT_Send("CAL\r\n");
      return;
    }
    if (c == '0')
    {
      Car_Calibrate(0xFFU);
      BT_Send("CAL:STOP\r\n");
    }
    return;
  }

  if ((c == 'C') || (c == 'c'))
  {
    s_cal_pending = 1U;
    return;
  }

  /* ---- 细分命令开始：'1' ---- */
  if (c == '1')
  {
    s_frac_mode = 1U;
    s_frac_len  = 1U;
    s_frac[0]   = '1';
    s_frac[1]   = '\0';
    s_frac_tick = HAL_GetTick();
    return;
  }

  /* 手机 App 发命令常带 \r\n，空格也忽略掉 */
  if ((c == '\r') || (c == '\n') || (c == ' ') || (c == '\t'))
  {
    return;
  }

  /* 前方有障碍时拒绝前进 */
  if ((s_blocked != 0U) && ((c == 'F') || (c == 'f')))
  {
    BT_Send("BLOCK\r\n");
    return;
  }

  /* ---- 剪叉升降：U 上升 / J 下降 / S 停止 / H 回零 ---- */
  if ((c == 'H') || (c == 'h'))
  {
    Stepper_Home(800U, 8000U);      /* 800Hz 走 8 秒 = 6400 步 > 全程 4800 步，保证到底 */
    BT_Send("LIFT:HOME\r\n");
    return;
  }
  if ((c == 'U') || (c == 'u'))
  {
    Stepper_Run(+1, STEPPER_DEFAULT_HZ);
    BT_Send("LIFT:UP\r\n");
    return;
  }
  if ((c == 'J') || (c == 'j'))
  {
    Stepper_Run(-1, STEPPER_DEFAULT_HZ);
    BT_Send("LIFT:DOWN\r\n");
    return;
  }
  if ((c == 'S') || (c == 's'))
  {
    Stepper_Stop();
    BT_Send("LIFT:STOP\r\n");
    return;
  }

  /* 原地转：记录最后一次 Q/E 的时刻，超时自动停（不依赖 App 发的 P） */
  if ((c == 'Q') || (c == 'q') || (c == 'E') || (c == 'e'))
  {
    s_spin_tick = HAL_GetTick();
  }

  if (Car_HandleCommand(c) != 0U)
  {
    App_SendStatus();            /* 每执行一条命令回一帧状态 */
  }
  else if ((c == '?') || (c == 'h') || (c == 'H'))
  {
    BT_Send("CMD:+- F B A D Q E P | /FQ/ /FE/ /BQ/ /BE/ | U J S H | X Y\r\n");
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 1. 电机：先把 STBY 拉低、PWM 归零，上电不会抖一下
   *    （4 路 PWM = TIM3 四个通道，8 个方向脚，STBY 两片共用） */
  Motor_Init();

  /* 2. 编码器：FL/FR 用 TIM2/TIM1 硬件正交解码，RL/RR 用 EXTI 软件四倍频 */
  Encoder_Init();
  Sync_Init();        /* 四轮速度环 */

  /* 3. 蓝牙：USART2 + 接收中断（HC-06 出厂默认 9600）
   *    蓝牙模块暂时有问题，先关掉；修好后把下面这行恢复即可。 */
  BT_Init();

  /* 开机提示：紧跟蓝牙初始化发出去，不等屏幕（屏幕初始化要 ~1 秒） */
  HAL_Delay(50);
  BT_Send("MG310 4WD ready\r\n");

  /* 4. OLED：暂时不用，注释掉（需要时取消注释） */
  // Display_Init();

  /* 5. 麦轮运动控制：上电为停止、速度 0 */
  Car_Init();

  /* 6.1 步进（剪叉升降）：PB3=DIR、PB4=STEP，TIM4 更新中断发脉冲 */
  Stepper_Init();
  /* 超声波：保持启用（模块没插也不影响性能，只占约 0.01% CPU） */
  // Sonar_Init();       /* 超声波暂时不用（需要时取消注释） */
  Servo_Init();       /* 两路舵机：PB0、PB1（软件 PWM 50Hz） */

  /* 重要：有些外设初始化会覆盖 PB12~PB15 的引脚配置，
   * 所以所有初始化跑完后，把 8 个方向脚重新配置成输出。 */
  Motor_RefreshPins();

  /* 6. 弧线演示模块：只初始化，不会自动跑；蓝牙发 k 才启动 */

  s_last_enc_ms = HAL_GetTick();
  s_sonar_ms    = HAL_GetTick();

  /* -------------------------------------------------------------------------
   * 独立看门狗（IWDG）：约 2 秒超时
   *   程序卡死（死循环 / I2C 挂死等）-> 自动复位 -> 复位后默认停止，车不会跑飞
   *   调试时用 DBGMCU 冻结，避免断点超过 2 秒就复位
   * ------------------------------------------------------------------------- */
  DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;

  IWDG->KR  = 0x5555U;      /* 解锁 PR / RLR */
  IWDG->PR  = 4U;           /* 预分频 /64 */
  IWDG->RLR = 1250U;        /* 1250 × 64 / 40kHz ≈ 2 秒 */
  IWDG->KR  = 0xAAAAU;      /* 先喂一次 */
  IWDG->KR  = 0xCCCCU;      /* 启动看门狗 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    char     c;
    uint32_t now;

    /* 喂狗：主循环每圈一次，正常几十毫秒一圈，2 秒超时非常宽松 */
    IWDG->KR = 0xAAAAU;

    /* ---- 蓝牙命令：一次把缓冲区里的字符取完，非阻塞 ---- */
    while (BT_ReadChar(&c) != 0U)
    {
      App_HandleChar(c);
    }

    /* ---- 蓝牙失联保护：超过 2 秒收不到任何数据，立即停车并停止升降 ---- */
    now = HAL_GetTick();
    if (((now - s_last_rx_ms) > BT_LINK_TIMEOUT_MS) && (s_link_lost == 0U))
    {
      s_link_lost = 1U;
      Car_SetMode(CAR_STOP);
      Stepper_Stop();
    }

    /* ---- 原地转超时：400ms 内没有新的 Q/E 就自动停 ----
     * 轻按方向键只转一小步；按住时 App 会不断重发 Q/E，就一直转。
     * 原来是 250ms，比 App 的重发间隔还小，丢一帧就"转一下停一下"，
     * 所以放宽到 400ms。 */
    if (((Car_GetMode() == CAR_SPIN_L) || (Car_GetMode() == CAR_SPIN_R)) &&
        ((HAL_GetTick() - s_spin_tick) > 400U))
    {
      Car_SetMode(CAR_STOP);
    }

    /* ---- 组合命令超时：/FQ/ 这类如果丢了结尾的 '/'，会一直等下去，
     * 把后面所有命令（包括 P 停车）都吞掉。
     * 300ms 没等到结束符就放弃，恢复正常解析。 */
    if ((s_sl_mode != 0U) && ((HAL_GetTick() - s_sl_tick) > 300U))
    {
      s_sl_mode = 0U;
      s_sl_len  = 0U;
    }

    /* ---- 细分命令超时：收到 '1' 之后如果一直等不到换行或完整的 "1/x"，
     * 后面的每个字符都会被当成数字吞掉（转向键也会失效），
     * 300ms 没有进展就强制退出，恢复正常解析。 */
    if ((s_frac_mode != 0U) && ((HAL_GetTick() - s_frac_tick) > 300U))
    {
      s_frac_mode = 0U;
      s_frac_len  = 0U;
    }

    /* 舵机命令：120ms 内没有新数字就执行（App 不发换行也能即时响应） */
    if ((s_sv_ch != 0U) && ((HAL_GetTick() - s_sv_tick) > 120U))
    {
      app_servo_apply();
    }

    /* ---- 电机任务：结束起步助推（从静止起步先 100% 踹 150ms） ---- */
    Motor_Task();

    /* ---- 每 50ms 采样一次编码器，算出转速和圈数 ---- */
    now = HAL_GetTick();
    if ((now - s_last_enc_ms) >= ENC_SAMPLE_MS)
    {
      uint32_t dt = now - s_last_enc_ms;
      s_last_enc_ms = now;
      Encoder_Update(dt);

      /* 速度环：按目标比例把四轮速度拉齐（直行更直、转弯更顺） */
      Sync_Task();
    }

    /* ---- 超声波：暂时不用（需要时取消注释 Sonar_Task） ---- */
    // Sonar_Task();

    now = HAL_GetTick();
    if ((now - s_sonar_ms) >= 100U)
    {
      uint16_t dist;

      s_sonar_ms = now;
      dist = Sonar_GetCm();                /* 直接取最近一次结果，不等待 */

      if (dist > 0U)                       /* 0 = 没回波，不参与判断 */
      {
        if (dist <= SONAR_STOP_CM)
        {
          s_blocked = 1U;

          if (Car_GetMode() == CAR_FWD)    /* 正在前进：立刻停 */
          {
            Car_SetMode(CAR_STOP);
          }
        }
        else if (dist >= SONAR_CLEAR_CM)
        {
          s_blocked = 0U;
        }
        else
        {
          /* 9~15cm 之间保持原状态（回差，避免反复启停） */
        }
      }

#if SONAR_DEBUG
      {
        Text_t txt;
        char   msg[32];

        Text_Init(&txt, msg, sizeof(msg));
        Text_Str(&txt, "SONAR:");
        if (dist == 0U)
        {
          Text_Str(&txt, "none");
        }
        else
        {
          Text_UInt(&txt, dist, 1U);
          Text_Str(&txt, "cm");
        }
        Text_Str(&txt, "\r\n");
        BT_Send(msg);
      }
#endif
    }

    /* ---- 舵机：每 20ms 输出一次 50Hz 脉冲 ---- */
    Servo_Task();

    /* ---- 弧线演示：收到蓝牙 'k' 才跑，平时什么都不做 ---- */
    // MotorMap_Task();   /* 通道识别模式（需要时打开） */

    /* ---- OLED：暂时不用（需要时取消注释 Display_Task） ---- */
    // Display_Task();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  /* PLL: HSI/2 = 4MHz × 16 = 64MHz（提高主频，缩短中断占用，减少舵机抖动） */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;   /* APB1 = 32MHz（最高 36MHz） */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
