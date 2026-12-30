/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   TEST 工程总配置：四电机麦轮小车（2 片 TB6612 + 4 路编码器）
  *
  * ---------------------------------------------------------------------------
  * 硬件组成
  * ---------------------------------------------------------------------------
  *   STM32F103C8T6 + 4 × MG310（自带霍尔编码器）+ 2 × TB6612FNG
  *   + HC-06 蓝牙 + 0.96" OLED（SSD1306 / I2C）
  *
  * ---------------------------------------------------------------------------
  * 引脚分配（4 电机 + 4 编码器 + 2 片 TB6612）
  * ---------------------------------------------------------------------------
  *   电机 PWM（10kHz；TIM3 两路 + TIM4 两路）
  *     PA6  TIM3_CH1  -> 左前 FL 的 PWMA
  *     PA7  TIM3_CH2  -> 右前 FR 的 PWMA
  *     PB8  TIM4_CH3  -> 左后 RL 的 PWMB
  *     PB9  TIM4_CH4  -> 右后 RR 的 PWMB
  *
  *   方向脚（每电机 IN1/IN2，高=1 低=0）
  *     PB12/PB13 -> FL IN1/IN2      PB10/PB11 -> RL IN1/IN2
  *     PB14/PB15 -> FR IN1/IN2      PB5 /PA12 -> RR IN1/IN2
  *     PA15      -> 两片 TB6612 的 STBY（共用，高电平工作；需关 JTAG，保留 SWD）
  *
  *   编码器（A/B 两相）
  *     PA0/PA1   -> FL（TIM2 硬件四倍频）
  *     PA8/PA9   -> FR（TIM1 硬件四倍频）
  *     PA4/PA5   -> RL（EXTI 软件四倍频）
  *     PA10/PA11 -> RR（EXTI 软件四倍频）
  *
  *   其它
  *     PB6/PB7   -> OLED SCL/SDA（I2C1，地址 0x78）
  *     PA2/PA3   -> HC-06 TXD/RXD（USART2，交叉接）
  *     PA13/PA14 -> SWD 下载口
  *
  * ---------------------------------------------------------------------------
  * 为什么这样分
  * ---------------------------------------------------------------------------
  *   F103C8T6 只有 TIM1~TIM4 四个定时器，一个定时器不能同时做 PWM 和编码器。
  *   4 路电机 PWM 全放进 TIM3 的 4 个通道 -> TIM2/TIM1 拿去做 2 路硬件正交解码，
  *   剩下 2 路编码器用 EXTI 做软件四倍频（每个脉冲一次中断，8MHz 下足够用）。
  *   编码器总数 4 路，四倍频后每路都是 1560 计数/圈，算法统一。
  ******************************************************************************
  */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ==========================================================================
 * 一、电机 / PWM
 * ========================================================================== */

/* PWM 频率：系统时钟 8MHz（HSI，无 PLL）
 *   PSC = 7   -> 1MHz 计数时钟
 *   ARR = 99  -> 10kHz PWM，占空比 0~100 正好 1% 一档 */
#define MOTOR_PWM_PSC           63U    /* 64MHz / 64 / 100 = 10kHz（PLL 后重新计算） */
#define MOTOR_PWM_ARR           99U

/* ---------------------------- 蓝牙失联保护 --------------------------------
 * App 每 400ms 发一次心跳 K；超过这个时间没收到任何数据，
 * 就判定蓝牙失联，自动停车并停止升降，防止小车失控。 */
#define BT_LINK_TIMEOUT_MS      400U

/* ---------------------------- 转弯/原地转比例 ------------------------------ */
/* 转弯时内侧轮的速度（占当前速度的百分比）：越小转弯越急、弧线越圆 */
#define CAR_ARC_INNER_PCT       5       /* 内侧轮 5%（之前 20%） */
#define CAR_ARC_OUTER_PCT       70      /* 外侧轮 70%（整体更慢） */
/* 原地转时两侧的速度（占当前速度的百分比） */
#define CAR_SPIN_PCT            15      /* 原地转 15%（更慢） */
#define CAR_SPIN_MIN_PCT        20      /* 原地转最低 20%，低于这个电机会转不动 */

#define MOTOR_SPEED_MAX         100     /* 速度单位：百分比 0~100 */
#define MOTOR_SPEED_STEP        10      /* '+' / '-' 每次变化 10% */
#define CAR_DEFAULT_SPEED       10      /* 上电默认速度档（%） */

/* ---------------------------- 速度环（PID） --------------------------------
 * 用四路编码器做逐轮速度闭环：直行更直、转弯更顺、上下坡更有力。
 * 输出是叠加在占空比上的修正量，限幅 ±MOTOR_PID_MAX。 */
#define MOTOR_PID_MAX           10      /* 单轮最大修正（%），调小可防止整体被 PID 推快 */
#define MOTOR_PID_KP            50      /* 比例：err × KP / 100 */
#define MOTOR_PID_KI            12      /* 积分：acc × KI / 100（每 50ms 一次） */
#define MOTOR_PID_DEADBAND      2       /* 误差死区（ticks/50ms） */

/* ---------------------------- 低速死区补偿 --------------------------------
 * 实测 MG310 在 0~40% 占空比下只嗡嗡响、不转；而且四个轮子摩擦不一样，
 * 低占空比时会出现"只有一侧转、另一侧不动"。
 * 把用户速度 1~100% 线性映射到 MOTOR_MIN_DUTY~100%：
 *   用户 10% -> 实际 64%，20% -> 68%，50% -> 80%，100% -> 100%
 * 50 是"空载刚好能转"，60~65 才能保证四个轮子（带车重）都起得来。 */
#define MOTOR_MIN_DUTY          51U

/* ---------------------------- 起步助推 ------------------------------------
 * 从静止起步先给 MOTOR_KICK_DUTY 持续 MOTOR_KICK_MS，帮电机越过静摩擦，
 * 再落到目标占空比；MOTOR_KICK_MS = 0 可关闭。
 * 四个轮子摩擦不一致，助推时间短了会出现"起步只有一侧转"。 */
#define MOTOR_KICK_MS           200U
#define MOTOR_KICK_DUTY         70U

/* ---------------------------- 软启动斜坡 ----------------------------------
 * 占空比不是一步跳到目标，而是每 MOTOR_RAMP_MS 变化 MOTOR_RAMP_STEP，
 * 避免起步瞬间四个轮子力矩不一致把车"拧"一下（平移时尤其明显）。
 * 5%/10ms -> 0~100% 约 200ms。 */
/* 停车方式：1 = 刹车（IN1=IN2=1，立刻停住）；0 = 滑行（自由减速） */
#define MOTOR_STOP_BRAKE        1

#define MOTOR_RAMP_MS           10U
#define MOTOR_RAMP_STEP         5U


/* ---------------------------- 单路补偿 ------------------------------------
 * 某个轮子明显比其它三个慢（电机/减速箱个体差异、线阻）时，给这一路加几个
 * 百分点的占空比补偿。注意：这里按**驱动通道**编号（FL/FR/RL/RR），不是物理位置。
 * 实测：物理右后轮走的是通道 RR（PB9），低速时需补 15% 才能和其它轮同步。 */
#define MOTOR_TRIM_FL           0
#define MOTOR_TRIM_FR           0
#define MOTOR_TRIM_RL           0
#define MOTOR_TRIM_RR           0

/* ---------- 平移（A/D）时单独微调每一路 ----------
 * 只在平移动作里生效，前进/后退/转弯不受影响。
 * 正数 = 加快，负数 = 减慢，范围 -50 ~ +50（%） */
#define STRAFE_TRIM_FL          0
#define STRAFE_TRIM_FR          0
#define STRAFE_TRIM_RL          0
#define STRAFE_TRIM_RR          0

/* ==========================================================================
 * 二、电机方向脚（每个电机 2 个）
 * ========================================================================== */

/* 左前 FL（TB6612 模块 1 的 A 通道） */
#define MOTOR_FL_IN1_PORT       GPIOB
#define MOTOR_FL_IN1_PIN        GPIO_PIN_12
#define MOTOR_FL_IN2_PORT       GPIOB
#define MOTOR_FL_IN2_PIN        GPIO_PIN_13

/* 右前 FR（TB6612 模块 2 的 A 通道） */
#define MOTOR_FR_IN1_PORT       GPIOB
#define MOTOR_FR_IN1_PIN        GPIO_PIN_14
#define MOTOR_FR_IN2_PORT       GPIOB
#define MOTOR_FR_IN2_PIN        GPIO_PIN_15

/* 左后 RL（TB6612 模块 1 的 B 通道） */
#define MOTOR_RL_IN1_PORT       GPIOB
#define MOTOR_RL_IN1_PIN        GPIO_PIN_10
#define MOTOR_RL_IN2_PORT       GPIOB
#define MOTOR_RL_IN2_PIN        GPIO_PIN_11

/* 右后 RR（TB6612 模块 2 的 B 通道） */
#define MOTOR_RR_IN1_PORT       GPIOB
#define MOTOR_RR_IN1_PIN        GPIO_PIN_5
#define MOTOR_RR_IN2_PORT       GPIOA
#define MOTOR_RR_IN2_PIN        GPIO_PIN_12

/* 两片 TB6612 的 STBY 并联，一根线控制
 * （PB9 让给 RR 的 PWM，STBY 改到 PC13；PC13 带 STBY 这种高阻输入完全够用） */
/* STBY 控制方式：0 = 硬件直接接 3.3V（PA15 让给超声波 Trig）
 *                 1 = 由 MCU 的 PA15 控制（可休眠驱动） */
#define MOTOR_STBY_SOFT         0

#define MOTOR_STBY_PORT         GPIOA
#define MOTOR_STBY_PIN          GPIO_PIN_15

/* ==========================================================================
 * 三、霍尔编码器（4 路，MG310 自带）
 * ========================================================================== */

/* MG310 常见规格：13 线霍尔 + 30:1 减速箱
 *   输出轴一圈 = 13 × 30 × 4（四倍频） = 1560 个计数
 * 填错只会让 REV / RPM 不准，不影响转动。 */
#define ENC_PPR                 13U
#define ENC_GEAR_RATIO          30U
#define ENC_QUADRATURE          4U
#define ENC_CPR                 (ENC_PPR * ENC_GEAR_RATIO * ENC_QUADRATURE)

/* 硬件编码器的输入滤波（TIM_ICFilter 0~15），4 ≈ fDTS/2、N=6，滤 1.5us 毛刺 */
#define ENC_FILTER              4U

/* 方向校正位掩码：bit0=FL bit1=FR bit2=RL bit3=RR
 * 某个轮子的 CNT/REV 越转越负、DIR 显示 R 而实际在前进 -> 把对应位置 1。
 * 本机实测左前 A/B 相接反过，所以默认 bit0 = 1。 */
#define ENC_INVERT_MASK         0x01U

#define ENC_SAMPLE_MS           50U     /* 测速采样周期（ms），20Hz 更新 */

/* ==========================================================================
 * 四、HC-06 蓝牙（USART2）
 * ========================================================================== */

/* HC-06 出厂默认 9600 8N1；BT_Init() 会按这个宏重设一次波特率 */
#define BT_BAUD                 9600U
#define BT_RX_SIZE              128U    /* 接收环形缓冲，必须是 2 的幂 */
#define BT_TX_SIZE              256U    /* 发送队列（非阻塞），必须是 2 的幂 */
#define BT_ONLINE_TIMEOUT_MS    3000U   /* 3 秒没收到数据就认为蓝牙断开 */

/* ==========================================================================
 * 五、OLED（SSD1306，I2C1，7 位地址 0x3C -> HAL 用 0x78）
 * ========================================================================== */

#define DISPLAY_PERIOD_MS       200U    /* 200ms 重绘一帧（5Hz）；100ms 会占满 I2C 总线 */
#define DISPLAY_LINE_MAX        22U     /* 一行最多 21 个 6x8 字符 + '\0' */

/* 每 1 秒强制整屏重刷一次，防止某页被 I2C 干扰写花后（静态行）永远不恢复 */
#define DISPLAY_FULL_REFRESH_MS 3000U

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_H */
