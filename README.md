# TEST 工程：四电机麦轮小车 + 步进升降 + 双舵机

`C:\Project\Test`（CubeMX + CLion + CMake 工程，STM32F103C8T6）。
在"单电机蓝牙调速"的原型上扩展成：**四轮麦克纳姆轮底盘（速度闭环）+ TMC2209 步进剪叉升降
+ 两路 MG996R 舵机**，蓝牙（经典 SPP 或 BLE 透传）遥控，带失联保护与看门狗。

> 说明：本文按当前源码整理；`docs/` 里的接线图片、`引脚分配表.xlsx` 可能早于当前版本，
> 引脚/接线以本文的表格为准。

---

## 一、功能一览

| 功能 | 说明 |
| --- | --- |
| 速度档位 | 0~100%，10% 一档，**上电默认 10%** |
| `+` / `=` | 速度 +10%（到 100%）；只改档位，**不会自动切前进** |
| `-` / `_` | 速度 -10%（到 0%） |
| `F` / `B` | 前进 / 后退 |
| `L` / `R` | 前进左转 / 前进右转（弧线，兼容旧命令） |
| `A` / `D` | 平移（A=右平移、D=左平移，实测辊子方向决定，已在 car.c 对调） |
| `Q` / `E` | 原地左转 / 原地右转（约 400ms 没收到新 Q/E 自动停） |
| `P` | 停车（刹车），保留速度档位 |
| `/FQ/` `/FE/` `/BQ/` `/BE/` | 组合动作：前进左/右转、后退（车头朝右/左） |
| `U` / `J` | 步进升降：上升 / 下降（同方向 8 秒自动停） |
| `S` | 停止步进（不影响底盘） |
| `H` | 步进回零（向下顶到底：800Hz×8s，之后位置清零） |
| `X<角度>` / `X+` / `X-` | 舵机 1（PB0）：绝对角度 / 每次 ±10° |
| `Y<角度>` / `Y+` / `Y-` | 舵机 2（PB1）：绝对角度 / 每次 ±30° |
| `C1`~`C4` / `C0` | 单轮标定：只转 FL/FR/RL/RR 之一（40%），C0 停止 |
| `1/2` `1/4` `1/8` `1/16` | 步进细分（默认 **1/4**） |
| `?` | 回一行 `CMD:...` 帮助文本 |
| 速度闭环 | 四轮编码器 + PI 速度环（SYNC_ENABLE=1） |
| 蓝牙失联保护 | 400ms 未收到任何字节 → 四轮停 + 步进停 |
| 看门狗 | IWDG ≈ 2 秒，调试时冻结 |
| OLED / 超声波 | 代码保留，**当前 main.c 里注释停用**（见第八节） |
| 编码器 | FL/FR 硬件正交（TIM2/TIM1），RL/RR EXTI 软件四倍频；13 线 × 30 减速比 × 4 = 1560 计数/圈 |

---

## 二、引脚分配

| 功能 | 引脚 | 说明 |
| --- | --- | --- |
| **FL PWM** | **PA6** | TIM3_CH1 |
| **FR PWM** | **PA7** | TIM3_CH2 |
| **RL PWM** | **PB8** | TIM4_CH3 |
| **RR PWM** | **PB9** | TIM4_CH4 |
| FL 方向 | **PB12 / PB13** | IN1 / IN2 |
| FR 方向 | **PB14 / PB15** | IN1 / IN2 |
| RL 方向 | **PB10 / PB11** | IN1 / IN2 |
| RR 方向 | **PB5 / PA12** | IN1 / IN2 |
| TB6612 STBY | 硬件接 3.3V | `MOTOR_STBY_SOFT = 0`，不占 GPIO（PA15 已释放） |
| 编码器 FL | **PA0 / PA1** | TIM2 硬件四倍频 |
| 编码器 FR | **PA8 / PA9** | TIM1 硬件四倍频 |
| 编码器 RL | **PA4 / PA5** | EXTI 软件四倍频 |
| 编码器 RR | **PA10 / PA11** | EXTI 软件四倍频 |
| 蓝牙 | **PA2 / PA3** | USART2（TX / RX，交叉接），9600 8N1 |
| 步进 STEP / DIR | **PB4 / PB3** | TIM4 更新中断 (10kHz) 在软件里翻转 STEP |
| 步进 MS1 / MS2 | **PC13 / PC14** | 软件控制细分（推挽输出） |
| 步进 EN | 接 GND | TMC2209 常使能 |
| 舵机 1 | **PB0** | 软件 PWM 50Hz |
| 舵机 2 | **PB1** | 软件 PWM 50Hz |
| OLED（停用） | PB6 / PB7 | I2C1（SCL/SDA，0x78）；`MX_I2C1_Init` 仍被调用 |
| 超声波（停用） | PA15 / PC15 | 原 Trig / Echo |
| SWD | PA13 / PA14 | 下载调试（保留） |

> **为什么这么分**：F103C8T6 只有 TIM1~TIM4。
> 4 路电机 PWM 占 TIM3（CH1/CH2）与 TIM4（CH3/CH4）；TIM1、TIM2 配成编码器接口做 2 路硬件正交；
> 剩余 2 路编码器没有定时器可用 → EXTI 中断 + 状态表软件四倍频；
> TIM4 的 10kHz 更新中断被同时借去做步进脉冲节拍；
> 舵机没有空闲定时器 → 主循环里用 DWT 周期计数器做软件 PWM。

---

## 三、接线

### 3.1 两片 TB6612FNG

**模块 1（左侧：FL + RL）**

| TB6612 | 接到 |
| --- | --- |
| PWMA | PA6 |
| AIN1 / AIN2 | PB12 / PB13 |
| PWMB | PB8 |
| BIN1 / BIN2 | PB10 / PB11 |
| STBY | **3.3V（硬件上拉，不占 IO）** |
| VCC | 3.3V |
| VM | 电池 +（2S 7.4V~8.4V） |
| GND | 电池 −（与 STM32 共地） |
| AO1 / AO2 | FL 电机 |
| BO1 / BO2 | RL 电机 |

**模块 2（右侧：FR + RR）**

| TB6612 | 接到 |
| --- | --- |
| PWMA | PA7 |
| AIN1 / AIN2 | PB14 / PB15 |
| PWMB | PB9 |
| BIN1 / BIN2 | PB5 / PA12 |
| STBY | 3.3V（两个模块可各自上拉到 3.3V） |
| VCC / VM / GND | 同上 |

> VCC 用 3.3V，**不能接电池/12V**。

### 3.2 编码器（每个电机 4 根线）

| 电机 | A 相 | B 相 | VCC | GND |
| --- | --- | --- | --- | --- |
| FL | PA0 | PA1 | 3.3V | GND |
| FR | PA8 | PA9 | 3.3V | GND |
| RL | PA4 | PA5 | 3.3V | GND |
| RR | PA10 | PA11 | 3.3V | GND |

### 3.3 步进（TMC2209 + 42BYGH48S）

| TMC2209 | 接到 |
| --- | --- |
| STEP | PB4 |
| DIR | PB3 |
| EN | GND（常使能） |
| MS1 / MS2 | PC13 / PC14 |
| VM | 电池 +（8.4V 以内，注意 TMC2209 限压） |
| VIO | 3.3V |
| GND | 共地 |
| VREF | 按电机额定电流调（实测约 1.77 A/V；42BYGH48S 额定 1.5A ⇒ VREF≈0.85V） |
| 1A/1B、2A/2B | 42BYGH48S 两相线圈 |

### 3.4 舵机 / 蓝牙 / 电源

| 模块 | 接线 |
| --- | --- |
| 舵机 1 | 信号→PB0，VCC→**独立 5V（UBEC/降压，≥3A）**，GND→GND |
| 舵机 2 | 信号→PB1，VCC→独立 5V，GND→GND |
| 蓝牙（HC-05/06） | TXD→PA3，RXD→PA2，VCC→5V，GND→GND（TX/RX 交叉） |
| 蓝牙（BLE 模块 FFE0/FFE1） | 同接线；手机端 App 走 BLE 连接 |
| 电源 | 电池 +→两片 TB6612 VM + 步进 VM；电池 −→ GND，与 STM32 共地 |

> ⚠️ 蓝牙/舵机 IO 为 **3.3V 电平**：只有 VCC 可以接 5V，TXD/RXD 不能碰 5V。
> 舵机堵转电流大，不能从 STM32 板载 5V 取电。

---

## 四、编译与下载

CLion：新增 `.c` 文件后先 **Tools → CMake → Reload CMake Project**，再 Build。
产物：`cmake-build-debug/Test.hex`（烧录用）、`Test.elf`（调试）、`Test.map`。

命令行：

```powershell
cmake -S C:\Project\Test -B C:\Project\Test\cmake-build-debug
cmake --build C:\Project\Test\cmake-build-debug
```

烧录：ST-Link（SWD：PA13/PA14、GND、3.3V）+ STM32CubeProgrammer 烧 `Test.hex`。
工具链：本机使用 STM32CubeCLT 里的 arm-none-eabi-gcc 与 make（CMake 生成器 Unix Makefiles）。

当前源码实测（2026-12）：**text 19936 B、data 24 B、bss 3160 B**
（Flash ≈19.9KB/64KB，静态 RAM ≈3.1KB/20KB；`arm-none-eabi-size Test.elf`）。

---

## 五、启动顺序与主循环

```
HAL_Init → SystemClock_Config（HSI/2×16 = 64MHz, APB1=32MHz, Flash 2 等待）
→ MX_GPIO_Init / MX_I2C1_Init / MX_TIM3_Init / MX_USART2_UART_Init
→ Motor_Init()            方向脚、PWM 归零
→ Encoder_Init()          TIM2/TIM1 硬件、EXTI 软件
→ Sync_Init()             速度环清零
→ BT_Init()               USART2 9600 + 接收中断
→ HAL_Delay(50); BT_Send("MG310 4WD ready\r\n")
→ //Display_Init()        OLED 停用
→ Car_Init()              上电 STOP、默认速度 10%
→ Stepper_Init()          PB3/PB4/MS、TIM4 更新中断
→ //Sonar_Init()          超声波停用
→ Servo_Init()            PB0/PB1、上电角度
→ Motor_RefreshPins()     最后再把 8 个方向脚重配为输出（防被后初始化覆盖）
→ IWDG：PR=4 (/64)、RLR=1250，约 2s；DBGMCU 冻结调试
```

主循环（全部时间片轮询，非阻塞）：

```
while (1) {
    IWDG->KR = 0xAAAA;                     // 喂狗
    while (BT_ReadChar(&c)) App_HandleChar(c);   // 一次取完
    // 失联 400ms：Car_SetMode(STOP) + Stepper_Stop()
    // 原地转 400ms 无新 Q/E → STOP；斜杠/细分 300ms、舵机 120ms 解析超时
    Motor_Task();                          // 起步助推计时、占空比斜坡
    if (50ms) { Encoder_Update(dt); Sync_Task(); }  // 测速 + 速度环 PI
    // (100ms) 超声波判断：代码在，Sonar 未启用 → 不生效
    Servo_Task();                          // 每 20ms 两路 50Hz 脉冲
    // MotorMap_Task() / Display_Task() 当前注释
}
```

中断 / 定时器资源：

| 中断 | 优先级 | 用途 |
| --- | --- | --- |
| USART2_IRQn | 2 | 蓝牙收字节（环形缓冲）、发送完成 |
| EXTI4 / EXTI9_5 / EXTI15_10 | 3 | RL / RR 编码器、超声波 Echo（停用，仍挂在 EXTI15_10） |
| TIM4_IRQn | 3 | 10kHz 更新中断：步进脉冲节拍 |
| SysTick | 15 | HAL 时基（1ms） |

| 定时器 | 用途 |
| --- | --- |
| TIM1 / TIM2 | 编码器接口（FR / FL） |
| TIM3 | FL/FR 电机 PWM（10kHz） |
| TIM4 | RL/RR 电机 PWM（10kHz）+ 更新中断（步进节拍） |
| IWDG | 独立看门狗，≈2s（LSI） |

---

## 六、蓝牙协议

串口：**9600 8N1**（`BT_BAUD`）；`\r`、`\n`、空格自动忽略。
接收：USART2 单字节中断 → 128 字节环形缓冲；发送：256 字节队列，非阻塞（`HAL_UART_Transmit_IT`
逐字节 + TxCplt 回调），队列满整帧丢弃并计数。
App 每 100ms 发心跳 `K`（固件不处理 `K`，但收到任何字节都会刷新链路计时）。

### 6.1 底盘

| 字符 | 动作 | 回执 |
| --- | --- | --- |
| `+` / `=` | 速度 +10% | 状态帧 |
| `-` / `_` | 速度 -10% | 状态帧 |
| `F` / `B` | 前进 / 后退 | `MODE=FWD` / `BACK` |
| `L` / `R` | 前进左转 / 前进右转 | `MODE=LEFT-T` / `RIGHT-T` |
| `A` / `D` | 右平移 / 左平移 | `MODE=RIGHT` / `LEFT` |
| `Q` / `E` | 原地左转 / 原地右转 | `MODE=SPIN-L` / `SPIN-R` |
| `P` | 停止 | `MODE=STOP` |
| `/FQ/` `/FE/` | 前进左转 / 前进右转 | `LEFT-T` / `RIGHT-T` |
| `/BQ/` `/BE/` | 后退（车头朝右 / 车头朝左） | `B-RIGHT` / `B-LEFT` |
| `?` | 帮助 | `CMD:+- F B A D Q E P \| /FQ/ /FE/ /BQ/ /BE/ \| U J S H \| X Y` |

* 方向命令时速度为 0 会给一档（10%）；
* 原地转（Q/E）需 App 每 120ms 重发保持；固件 400ms 收不到新 Q/E 自动停；
* 弧线转：内轮 5%、外轮 70%；原地转 15%（最低 20%）。

### 6.2 步进 / 舵机 / 标定 / 细分

| 字符 | 动作 | 回执 |
| --- | --- | --- |
| `U` / `J` | 步进上升 / 下降（同向 8 秒超时） | `LIFT:UP` / `LIFT:DOWN` |
| `S` | 停步进 | `LIFT:STOP` |
| `H` | 步进回零（800Hz×8000ms 向下顶到底） | `LIFT:HOME` |
| `X<n>` / `X+` / `X-` | 舵机 1 绝对 / ±10° | `SERVO1:<n>` 或 `ERR:>85` |
| `Y<n>` / `Y+` / `Y-` | 舵机 2 绝对 / ±30° | `SERVO2:<n>` 或 `ERR:>180` |
| `C1`~`C4` / `C0` | 单轮标定（40%）/ 停止 | `CAL` / `CAL:STOP` |
| `1/2` `1/4` `1/8` `1/16` | 步进细分 | `MS:1/x` 或 `MS:ERR` |

* 舵机 1：上电 85°、上限 85°、步长 10°；舵机 2：上电 0°、上限 180°、步长 30°；
* 舵机数字解析 120ms 静默后自动执行（App 不发换行也能收到）；`X+`/`Y-` 等立即执行；
* 细分默认 1/4；**回零前请先切回 1/4**（8 秒 6400 步只够 1/4 全程 4800 步；1/16 全程 19200 步不够）。

### 6.3 状态回帧

```
MODE=FWD SPD=50 AVG=119.6 T:0/0/0/0 S=0\r\n
```

| 字段 | 含义 |
| --- | --- |
| MODE | FWD/BACK/LEFT-T/RIGHT-T/LEFT/RIGHT/SPIN-L/SPIN-R/B-LEFT/B-RIGHT/STOP |
| SPD | 速度档（0~100） |
| AVG | 四轮平均转速（0.1 rpm 单位，按 1560 计数/圈换算） |
| T: | 四路占空比微调量（Motor_GetTrim，FL/FR/RL/RR） |
| S | 当前选中微调通道 |

* 限流：最快 100ms 一帧；模式+速度不变时 500ms 内不重复；
* 其他回执：`ERR:>85`、`ERR:>180`、`ERR:CMD`（非法组合）、`BLOCK`（超声波阻挡时 F 被拒，当前未启用）；
* 上电发 `MG310 4WD ready`。

### 6.4 解析状态机与超时

| 模式 | 进入 | 结束 | 超时 |
| --- | --- | --- | --- |
| 组合 `/xx/` | 收到 `/` | 第二个 `/`（必须先 F/B 开头） | 300ms |
| 细分 `1/x` | 收到 `1` | 换行/非数字 | 300ms |
| 舵机 `X<n>`/`Y<n>` | 收到 X/Y | 非数字/换行/静默 | 120ms |

* `/` 只在 `s_frac_mode==0` 时才当组合开头（避免 `1/8` 的 `/` 被抢）；
* 某模式超时后自动复位，不会吞掉后续命令。

---

## 七、参数与原理

### 7.1 时钟与 PWM

```
系统时钟 64MHz（HSI/2 × 16 PLL），APB1=32MHz（定时器时钟 64MHz）
TIM3/TIM4：PSC=63, ARR=99 → 64MHz/64/100 = 10kHz，CCR 0~100 即 1% 一档
```

### 7.2 低速死区补偿、助推、斜坡、刹车

| 用户档位 | 实际占空比（`51 + 49×档位/100`） |
| --- | --- |
| 0% | 0（停） |
| 10% | 55 |
| 20% | 60 |
| 50% | 75 |
| 100% | 100 |

* 从静止起步：先给 `MOTOR_KICK_DUTY=70%` 持续 `MOTOR_KICK_MS=200ms` 再落回目标；
* 占空比斜坡：每 `MOTOR_RAMP_MS=10ms` 变化 `MOTOR_RAMP_STEP=5%`；
* 停车：`MOTOR_STOP_BRAKE=1` → IN1=IN2=1 刹车；
* 单路补偿：`MOTOR_TRIM_FL/FR/RL/RR`（0），运行时可用 `Motor_TrimStep` 改；
* `Motor_RefreshPins()`：全部初始化之后再配一次方向脚（防被别的外设初始化覆盖）。

### 7.3 编码器

```
输出轴一圈 = 13 线 × 30 减速比 × 4 倍频 = 1560 计数
rpm×10 = 脉冲数 × 6000 / (1560 × dt_ms)     每 50ms 采样
```

* `ENC_INVERT_MASK=0x01`：bit0=FL、bit1=FR、bit2=RL、bit3=RR，对应位置 1 软件取反；
* 硬件输入滤波 `ENC_FILTER=4`；
* 减速比改 `ENC_GEAR_RATIO`（只影响 RPM/圈数显示，不影响控制）。

### 7.4 速度环（Sync.c）

```
每 50ms：目标 tgt[4] = Car_GetWheelTargets()
         实测 meas[4] = Encoder_GetDelta() × 编码器符号
编码器极性自动校准：|tgt|≥25 且 |meas|≥3 时比较符号，连续同向多次后 s_ok=1；
                   仅已校准（s_ok=1）的轮子参与 PI
scale = 已校准且 |tgt|≥20 的轮子 (meas×100/tgt) 的平均（限 0~600）
want  = tgt × scale / 100
err   = want - meas
if (tgt < 0) err = -err;        // 右轮目标为负（k_sign=-1），不翻号会变正反馈
死区 |err|<2 → 0
|err|≤40 时积分（限幅 ±300），否则积分 ×3/4 泄放
out = err×KP/100 + acc×KI/100   (KP=50, KI=12)
out 限幅 ±MOTOR_PID_MAX(=10%)，每周期变化 ≤ SYNC_RAMP_STEP(=6)
空转保护：|want|>20 且 |meas| > |want|×1.5+20 → 本轮不输出、积分泄放
→ Motor_SetPidTrim(i, out)（叠加在开环占空比上）
```

* 全停（四轮目标为 0）→ `Sync_Reset()` 清积分/修正；
* 误差死区、积分限幅、斜率限制、空转保护都是为了稳定性；
* 没有位置/航向闭环（走直只靠四轮转速一致）。

### 7.5 麦轮运动学

| 动作 | FL | FR | RL | RR |
| --- | --- | --- | --- | --- |
| 前进 | + | + | + | + |
| 后退 | − | − | − | − |
| 原地左转 | − | + | − | + |
| 原地右转 | + | − | + | − |
| 左平移 | − | + | + | − |
| 右平移 | + | − | − | + |
| 前进左转（弧线） | 内 5% | 外 70% | 内 5% | 外 70% |
| 前进右转（弧线） | 外 70% | 内 5% | 外 70% | 内 5% |

* `k_channel` 恒等映射，`k_sign = {+1,-1,+1,-1}`（右前/右后电机线反接，软件取反）；
* A/D 实测与直觉相反，car.c 里已对调（A=右平移）；
* 平移可单独用 `STRAFE_TRIM_*` 修正。

### 7.6 步进（Stepper.c）

* 节拍：TIM4 更新中断 10kHz（100µs），软件翻转 STEP：`s_half = 10000/(2×hz)`；
* 默认频率 2000Hz，下限 120Hz，加减速 80Hz/ms；`MoveBy` 剩余步数少时减速停；
* 细分编码（命令码）：0=1/8、1=1/2、2=1/4（默认）、3=1/16；
  实际 MS1/MS2 电平用校正表 `k_ms_hw[4] = {0,3,2,1}`（该模块实测与手册不同）；
* 保护：同方向连续 8s 自动停（`STEPPER_MAX_RUN_MS=8000`），换向重新计时；
  回零 `Stepper_Home(800Hz, 8000ms)` 不受 8s 限制，超时后位置清零；
* 位置 `Stepper_GetPos()` 累计步数（1/4 全程约 4800 步；1/8=9600；1/16=19200）。

### 7.7 舵机（Servo.c，软件 PWM）

* 50Hz（20ms）：每 20ms 拉高 0.5~2.5ms（0~180° 线性映射），DWT 周期计数延时；
* 两路错开约 100µs；主频 64MHz 后中断占用变小，抖动减轻；
* 舵机 1 上限 85°（起始 85°）；舵机 2 上限 180°（起始 0°）；`SERVO*_REVERSE` 可反向。

### 7.8 保护机制汇总

| 保护 | 阈值 | 动作 |
| --- | --- | --- |
| 蓝牙失联 | 400ms 无任何字节 | 四轮停 + 步进停 |
| 原地转超时 | 400ms 无新 Q/E | STOP |
| 解析超时 | 组合/细分 300ms、舵机 120ms | 状态复位 |
| 步进同向超时 | 8s | 停止 |
| 看门狗 | IWDG ≈2s；DBGMCU 冻结 | 复位 |
| 超声波（未启用） | ≤9cm 停、≥15cm 解除 | STOP/BLOCK |
| 速度环保护 | 死区、积分限幅、斜率、空转 | —— |

---

## 八、OLED / 超声波 / MotorMap（代码保留，当前停用）

* **OLED**（`display.c`/`OLED.c`，I2C1 400kHz，地址 0x78）：8 行界面（模式、速度条、四轮 RPM、
  编码器参数、累计计数/圈数）；每 200ms 重绘一帧、按每 8ms 一页发完 8 页（约 64ms）；`Display_Init/Task`
  在 main.c 中注释。原界面与 `docs/oled_screen.png` 类似（该图较早）。
* **超声波 HC-SR04**（`Sonar.c`）：PA15 Trig / PC15 Echo；非阻塞 EXTI 版本（EXTI15_10 中判断
  `EXTI->PR` 后调用 `Sonar_EchoEdge()`）；阈值在 main.c 中 `SONAR_STOP_CM=9`、`SONAR_CLEAR_CM=15`。
  `Sonar_Init/Sonar_Task` 注释未调用；主循环中 100ms 的判断代码仍在（dist=0 时不生效）。
* **MotorMap.c**：单路通道识别/标定小工具，`MotorMap_Task()` 在 main.c 中注释。

---

## 九、代码结构

```
main.c
 ├─ SystemClock_Config        64MHz（HSI/2×16 PLL）
 ├─ MX_GPIO/I2C1/TIM3/USART2_Init
 ├─ Motor_Init / Encoder_Init / Sync_Init / BT_Init
 ├─ 开机消息 "MG310 4WD ready"
 ├─ Car_Init / Stepper_Init / Servo_Init / Motor_RefreshPins
 ├─ IWDG 初始化（≈2s）
 └─ while(1)
      ├─ 喂狗
      ├─ BT_ReadChar → App_HandleChar（字符状态机）
      ├─ 失联/原地转/解析 超时检查
      ├─ Motor_Task
      ├─ Encoder_Update + Sync_Task   (50ms)
      ├─ Servo_Task                   (20ms)
      └─ （Display_Task / Sonar_Task / MotorMap_Task 注释停用）
```

| 模块 | 作用 |
| --- | --- |
| `app_config.h` | 全部可调参数宏 |
| `main.c` | 初始化、主循环、蓝牙命令解析、状态回帧、保护 |
| `motor.c/h` | 4 路 PWM + 8 方向脚，死区/助推/斜坡/刹车/微调/PID 修正 |
| `encoder.c/h` | 2 路硬件 + 2 路 EXTI 四倍频，统一 API（计数/差值/RPM/圈数/方向） |
| `Sync.c/h` | 速度环 PI + 编码器极性自动校准 + 空转保护 |
| `car.c/h` | 麦轮运动学（模式→四轮目标）、速度、单轮标定、组合命令 |
| `Stepper.c/h` | 步进：TIM4 节拍、加减速、细分、超时、回零 |
| `Servo.c/h` | 舵机软件 PWM 50Hz（DWT 延时） |
| `bluetooth.c/h` | USART2 中断接收环形缓冲 + 发送队列（IT 链式）|
| `text.c/h` | 极简字符串拼接（状态回帧，替 sprintf） |
| `display.c` / `OLED.c/h` | OLED 界面与 SSD1306 驱动（停用） |
| `Sonar.c/h` | 超声波非阻塞测距（停用） |
| `MotorMap.c/h` | 通道识别工具（停用） |
| CubeMX 生成 | gpio.c i2c.c tim.c usart.c stm32f1xx_it.c stm32f1xx_hal_msp.c 等 |

---

## 十、常见问题

| 现象 | 先查这些 |
| --- | --- |
| 某个轮子不转 | TB6612 STBY 是否接 3.3V（**不再由 PA15 控制**）；VM/VCC；方向脚；是否 STOP；`Motor_RefreshPins` 是否调用 |
| 转向/动作与预期相反 | `k_sign`、`k_channel`；用 `C1`~`C4` 单轮标定核对通道；电机线对调 |
| 编码器某一路计数反向 | `ENC_INVERT_MASK` 对应位；速度环有自动极性校准（需目标绝对值≥25 且实测绝对值≥3） |
| 走不直 / 低速右偏 | 负载/重心 → 速度环修正上限 ±10% 不够；可增大 `MOTOR_PID_MAX`、`MOTOR_MIN_DUTY`，或检查符号问题（见 7.4 的 err 翻号） |
| 蓝牙“只 TX 没 RX”/Broken pipe | 模块是否已断（App 状态）；HC-06 TXD 空闲应 3.3V；PA3 是否 0V（被 5V 打过）；波特率 9600 |
| 蓝牙偶发不响应 | 主循环是否有阻塞；回帧已限流（100/500ms）；发送队列满会丢帧（BT_GetTxDrops） |
| 上电后没反应 | 是否发了 `P`；速度档是否 0；IWDG 复位；供电/共地 |
| 舵机抖 | 软件 PWM 被 TIM4 中断打断；已经 64MHz；舵机供电不足也会抖 |
| 步进顶到端头还转 | 同方向 8 秒超时是最后防线；到顶要松手/发 S |
| 步进 1/16 细分回零不到底 | 回零按 1/4 全程 6400 步设计；1/16 全程 19200 步不够，先切回 1/4 |
| 全停 / 失联 | 400ms 没收到数据会停；App 心跳（100ms）是否在发 |
| OLED 花屏（启用时） | 2s 整屏重刷；缩短 I2C 线、远离电机线 |

---

## 十一、配套 Android App（`MinePilot 蓝牙助手`，另见下载目录）

* 两种连接：**经典 SPP**（HC-05/HC-06）与 **BLE FFE0/FFE1**（透传模块，App 内含 GATT 读写）；
* 每 100ms 发 `K` 心跳；连接/发送失败会清状态显示“已断开”；
* 手柄映射（当前）：左摇杆 = `F/B/A/D/Q/E/P` 与 `/FQ/` `/FE/` `/BQ/` `/BE/`；
  右摇杆左右 = `X+`/`X-`（舵机 1），右摇杆上下 = `U`/`J`（步进）；
  LB/RB = `Q`/`E`（按住重发）；LT/RT = `-`/`+`（按住每 250ms）；A=`1/8`、Y=`1/16`、
  X=`Y-`、B=`Y+`；方向键左右 = `Q/E`，上下 = `U/J`，长按下 3 秒 = `H`；
  左摇杆按下 = `S`，右摇杆按下 = `H`；Menu/Start = 断开蓝牙，View/Select = 自动重连。
* 该 App 只负责发送/接收上面的字符协议，固件不依赖蓝牙类型（SPP 或 BLE 透传都一样）。

---

## 十二、最近重要改动（相对早期 README）

* 主频 8MHz → **64MHz（PLL）**，PWM 预分频 7 → 63（仍 10kHz），降低中断抢占对软件 PWM 的影响；
* 蓝牙发送改 **非阻塞队列（IT）**，状态回帧限流；失联 400ms 停车；
* OLED 与超声波停用（代码保留）；STBY 改硬件上拉，PA15 释放；
* 新增步进（TIM4 中断、细分、超时、回零）、双舵机（软件 PWM）、速度环（PI、自动校准、保护）；
* 修速度环右轮（负目标）误差符号：`if (tgt < 0) err = -err;`；
* 速度默认 10%；`+` 不再自动切前进；`A/D` 对应右/左平移（已对调）；
* 编码器减速比按当前设置 1:30（13×30×4=1560 计数/圈）。
