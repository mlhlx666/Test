# TEST 工程：四电机麦轮小车（2 片 TB6612 + 4 路编码器 + HC-06 + OLED）

`C:\Project\Test`（CubeMX + CLion 工程）。在原来"单电机蓝牙调速 + OLED"的基础上扩展成
**四电机麦轮小车**：4 路 PWM 驱动 2 片 TB6612，4 路编码器测速，蓝牙控制前进/后退/转向/平移。

---

## 一、功能一览

| 功能 | 说明 |
| --- | --- |
| 速度档位 | 0 ~ 100%，10% 一档，上电为 0 |
| `+` / `=` | 速度 +10%（到 100% 为止）；停止状态下按 `+` 自动切到前进 |
| `-` / `_` | 速度 -10%（到 0 为止） |
| `F` / `B` | 前进 / 后退 |
| `L` / `R` | 前进左转 / 前进右转（边走边转） |
| `A` / `D` | 左平移 / 右平移（麦轮特有） |
| `Q` / `E` | 原地左转 / 原地右转 |
| `P` | 停止（保留速度档位，按方向键可继续） |
| `1`~`4` | 单轮标定：只转 FL/FR/RL/RR 中的一个（30%），用来核对接线 |
| `0` | 结束单轮标定 |
| 命令回执 | 每执行一条命令回 `MODE=FWD SPD=50 AVG=119.6\r\n` |
| OLED | 模式、速度、进度条、四轮转速、编码器参数、累计计数/圈数 |
| 编码器 | FL/FR 硬件正交解码（TIM2/TIM1），RL/RR 用 EXTI 软件四倍频 |

---

## 二、引脚分配（核心）

| 功能 | 引脚 | 说明 |
| --- | --- | --- |
| **FL PWM** | **PA6** | TIM3_CH1 |
| **FR PWM** | **PA7** | TIM3_CH2 |
| **RL PWM** | **PB8** | TIM4_CH3（PB0 实测无输出，已改到 PB8） |
| **RR PWM** | **PB9** | TIM4_CH4（PB1 实测无输出，已改到 PB9） |
| FL 方向 | **PB12 / PB13** | IN1 / IN2 |
| FR 方向 | **PB14 / PB15** | IN1 / IN2 |
| RL 方向 | **PB10 / PB11** | IN1 / IN2 |
| RR 方向 | **PB5 / PA12** | IN1 / IN2 |
| STBY（两片共用） | **PA15** | 高 = 工作（需关 JTAG，保留 SWD） |
| 编码器 FL | **PA0 / PA1** | TIM2 硬件四倍频 |
| 编码器 FR | **PA8 / PA9** | TIM1 硬件四倍频 |
| 编码器 RL | **PA4 / PA5** | EXTI 软件四倍频 |
| 编码器 RR | **PA10 / PA11** | EXTI 软件四倍频 |
| OLED | **PB6 / PB7** | I2C1（SCL/SDA，0x78） |
| HC-06 | **PA2 / PA3** | USART2（TX/RX，交叉接） |
| SWD | **PA13 / PA14** | 下载调试 |

> **为什么这么分**：F103C8T6 只有 TIM1~TIM4，一个定时器不能同时做 PWM 和编码器。
> 4 路 PWM 全放进 TIM3 的 4 个通道，省下的 TIM2/TIM1 做 2 路硬件正交解码，
> 另外 2 路编码器用 EXTI 软件四倍频（每个边沿一次中断，8MHz 下够用）。

---

## 三、接线

![驱动与电机接线](docs/wiring_motor.png)

![编码器/OLED/蓝牙接线](docs/wiring_io.png)

### 3.1 两片 TB6612

**模块 1（左侧：FL + RL）**

| TB6612 | 接到 |
| --- | --- |
| PWMA | PA6 |
| AIN1 / AIN2 | PB12 / PB13 |
| PWMB | PB8 |
| BIN1 / BIN2 | PB10 / PB11 |
| STBY | PA15 |
| VCC | 3.3V |
| VM | 电池 +（7.4V/12V） |
| GND | 电池 −（并和 STM32 共地） |
| AO1 / AO2 | FL 电机 |
| BO1 / BO2 | RL 电机 |

**模块 2（右侧：FR + RR）**

| TB6612 | 接到 |
| --- | --- |
| PWMA | PA7 |
| AIN1 / AIN2 | PB14 / PB15 |
| PWMB | PB9 |
| BIN1 / BIN2 | PB5 / PA12 |
| STBY | PA15（和模块 1 并联） |
| VCC / VM / GND | 同上 |

> 两片 TB6612 的 STBY 并联到 PA15 一根线；VCC 用 3.3V，**绝对不能接 12V**。

### 3.2 编码器（每个电机 4 根线）

| 电机 | A 相 | B 相 | VCC | GND |
| --- | --- | --- | --- | --- |
| FL | PA0 | PA1 | 3.3V | GND |
| FR | PA8 | PA9 | 3.3V | GND |
| RL | PA4 | PA5 | 3.3V | GND |
| RR | PA10 | PA11 | 3.3V | GND |

### 3.3 OLED / 蓝牙 / 电源

| 模块 | 接线 |
| --- | --- |
| OLED | SCL→PB6，SDA→PB7，VCC→3.3V，GND→GND |
| HC-06 | TXD→PA3，RXD→PA2，VCC→5V，GND→GND（TX/RX 交叉） |
| 电源 | 电池 +→两片 VM，电池 −→两片 GND + STM32 GND（**必须共地**） |

---

## 四、编译与下载

CLion 里：新增文件后先 **Tools → CMake → Reload CMake Project**，再 Build。
生成 `cmake-build-debug/Test.hex`。

命令行：

```powershell
cmake -S C:\Project\Test -B C:\Project\Test\build -G "Unix Makefiles"
cmake --build C:\Project\Test\build -j 4
```

本次实测：**RAM 3808 B / 20 KB（18.6%），FLASH 17836 B / 64 KB（27.2%）**，0 告警。

---

## 五、蓝牙协议

| 字符 | 动作 | 回执 |
| --- | --- | --- |
| `+` / `=` | 速度 +10% | `MODE=FWD SPD=50 AVG=119.6` |
| `-` / `_` | 速度 -10% | `MODE=FWD SPD=40 AVG=95.2` |
| `F` / `B` | 前进 / 后退 | `MODE=FWD ...` |
| `L` / `R` | 前进左转 / 前进右转（边走边转） | `MODE=ARC-L ...` |
| `A` / `D` | 左平移 / 右平移 | `MODE=LEFT ...` |
| `Q` / `E` | 原地左转 / 原地右转 | `MODE=SPIN-L ...` |
| `P` | 停止 | `MODE=STOP ...` |
| `?` / `h` | 帮助 | `CMD:+ - F B L R A D Q E P` |

* 串口参数 **9600 8N1**（HC-06 出厂默认），改 `app_config.h` 的 `BT_BAUD`；
* `\r`、`\n`、空格自动忽略；
* 上电会发一帧 `MG310 4WD ready`。

---

## 六、OLED 显示

```
MG310 BT:OK          型号 / 蓝牙状态（3 秒内收到过数据 = OK）
MODE:FWD SPD: 50%    运动模式 / 速度档位
[=========       ]   速度进度条
RPM FL:120 FR:118    左前 / 右前 转速（rpm）
RPM RL:119 RR:121    左后 / 右后 转速
PPR13 GR30 CPR1560   编码器线数 / 减速比 / 输出轴一圈计数
CNT:12345 REV:8.04   左前累计脉冲 / 累计圈数
AVG:119.6 RPM        四轮平均转速（0.1rpm）
```

刷新策略：100ms 重绘一帧，只把变化的页发出去；每 2 秒整屏重刷一次（自动修复偶发花屏）。

![OLED 布局示意](docs/oled_screen.png)

---

## 七、参数与原理

### 7.1 PWM

```
系统时钟 8MHz（HSI）
PSC=7 -> 1MHz；ARR=99 -> 10kHz PWM，占空比 0~100 = 1% 一档
```

### 7.2 低速死区补偿 + 起步助推

MG310 在 0~40% 占空比下只会嗡嗡响，而且四个轮子摩擦不一样，低占空比会出现
"只有一侧转、另一侧不动"。固件做了两层处理：

| 用户档位 | 实际占空比 |
| --- | --- |
| 0% | 0（停） |
| 10% | 73% |
| 20% | 76% |
| 50% | 85% |
| 100% | 100% |

公式：`占空比 = MOTOR_MIN_DUTY + (100 - MOTOR_MIN_DUTY) × 档位% / 100`

另外从静止起步时先给 **100% 持续 400ms** 把四个电机"踹"起来，再落到目标占空比。

调参：`MOTOR_MIN_DUTY`（默认 70，仍有一侧不起就加到 75）、
`MOTOR_KICK_MS`（默认 400，可加到 500）、`MOTOR_KICK_MS=0` 关闭助推。

### 7.3 编码器

```
输出轴一圈 = 13 线 × 30 减速比 × 4 倍频 = 1560 个计数
rpm = 脉冲数 × 60000 / (1560 × dt_ms)，每 50ms 采样一次
```

四路方向如果有个别反了：`ENC_INVERT_MASK` 的 bit0=FL、bit1=FR、bit2=RL、bit3=RR，
把对应位置 1 即可（本机默认 `0x01`，即 FL 已校正）。

### 7.4 麦轮运动学（X 型安装）

```
FL = vx - vy - w      FR = vx + vy + w
RL = vx + vy - w      RR = vx - vy + w
```

化简成固件里的动作：

| 动作 | FL | FR | RL | RR |
| --- | --- | --- | --- | --- |
| 前进 | + | + | + | + |
| 后退 | − | − | − | − |
| 原地左转 | − | + | − | + |
| 原地右转 | + | − | + | − |
| 左平移 | − | + | + | − |
| 右平移 | + | − | − | + |

> O 型安装（辊子方向相反）时平移方向相反，把 `car.c` 里两行平移的符号对调即可；
> 自转方向不受影响。

---

## 八、常见问题

| 现象 | 先查这些 |
| --- | --- |
| 某个轮子不转 | ① 该路 STBY 是否共到 PA15 且为高；② 该路 VM/VCC；③ 方向脚是否接对；④ `MODE` 是否是 STOP |
| 某一侧轮子转向相反 | 对调该电机的 AO1/AO2（或 B 通道 BO1/BO2） |
| 车子走不直 | 四个电机个体差异，属正常；要精准需做速度闭环（PID） |
| 按键动作和预期不符（按 F 变成转向等） | 用蓝牙发 `1`~`4` 单独转每个轮子（应当是左前/右前/左后/右后），对不上就改 `car.c` 里的 `k_channel` 映射表 |
| 编码器某一路 CNT 负增长 | `ENC_INVERT_MASK` 对应位置 1 |
| 全部转速都是 0 | 编码器 VCC/GND、A/B 是否接对；先手转轮子看 CNT |
| OLED 花屏 | 2 秒自动重刷会修好；频繁出现则缩短 I2C 线、远离电机线、电机并 100nF |
| 蓝牙没反应 | 9600 波特率、TX/RX 交叉、5V 供电 |
| 电机只嗡嗡响 | 增大 `MOTOR_MIN_DUTY` / `MOTOR_KICK_MS` |

---

## 九、代码结构

```
main.c
 ├─ MX_GPIO_Init / MX_I2C1_Init / MX_TIM3_Init / MX_USART2_UART_Init  (CubeMX)
 ├─ Motor_Init()     STBY 低 -> 8 方向脚 -> 10kHz -> 4 路 PWM -> STBY 高
 ├─ Encoder_Init()   TIM2(FL) / TIM1(FR) 硬件 + PA4/5、PA10/11 EXTI(RL/RR)
 ├─ BT_Init()        9600 + USART2 接收中断
 ├─ Display_Init()   OLED 开机画面
 ├─ Car_Init()       四轮运动学，上电停止
 └─ while(1)
      ├─ BT_ReadChar() -> Car_HandleCommand() -> 回执
      ├─ Motor_Task()      结束四路各自的起步助推
      ├─ Encoder_Update()  每 50ms 更新四轮转速/圈数/方向
      └─ Display_Task()    每 100ms 重绘 + 分页刷屏
```

| 模块 | 作用 |
| --- | --- |
| `motor.c` | 4 路 PWM + 8 方向脚 + 共享 STBY，死区补偿/助推 |
| `encoder.c` | 2 路硬件编码器 + 2 路 EXTI 四倍频，统一 API |
| `car.c` | 麦轮运动学 + 蓝牙命令解析 |
| `display.c` | OLED 8 行界面 + 分页刷新 + 花屏自愈 |
| `bluetooth.c` | USART2 收字节中断 + 环形缓冲 + 发送 |
| `text.c` | 极简字符串拼接（替代 sprintf） |
| `OLED.c/h` | 从 `Project\PWM_EC11` 复制的 SSD1306 驱动（硬件 I2C） |

中断占用：

| 中断 | 优先级 | 用途 |
| --- | --- | --- |
| USART2_IRQn | 2 | 每字节一次，存环形缓冲 |
| EXTI4 / EXTI9_5 / EXTI15_10 | 3 | RL/RR 编码器的 A/B 边沿计数 |
| SysTick | 15 | HAL 时基 |
