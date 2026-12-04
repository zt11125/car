# 循迹小车 RevA 交接文档

更新于 2026-12-04

## 当前进度

RevA 使用 STM32F103C8T6、Keil MDK 和 HAL。循迹代码按 `Car_PID_Base` 的结构和命名组织，并接入亚博八路数字灰度模块。D 盘工程已通过完整构建，**正确固件为 `MDK-ARM\car\car.hex`**。

借来的车在原固件下经过实车验证。此前的 **J_MR 无输出电压和烧录后多次鸣响**出现在误烧固件后的测试中。使用本交接版本重新烧录后的实车结果待记录。

## 工程与固件

| 用途 | 路径或版本 |
| --- | --- |
| RevA 工作目录 | `D:\program\stm\stmproject\car_RevA` |
| Keil 主工程 | `D:\program\stm\stmproject\car_RevA\MDK-ARM\car.uvprojx`，目标 `car` |
| 最新 HEX | `D:\program\stm\stmproject\car_RevA\MDK-ARM\car\car.hex` |
| CubeMX 配置 | `D:\program\stm\stmproject\car_RevA\car.ioc` |
| 兼容入口 | `D:\program\stm\stmproject\car_RevA\MDK-ARM\car_RevA.uvprojx`，目标 `car_RevA`，其最新 HEX 与主工程输出逐字节一致 |
| 代码结构参考 | `D:\program\stm\stmproject\car\Car_PID_Base\MDK-ARM\Car_PID_Base.uvprojx` |

本次主工程 HEX 生成于 **2026-12-04 15:21:28**，文件大小 **98,045 字节**。如需核对烧录文件，SHA-256 为 `937B6B4E3C716B02D105BDB4B7C6BAA11A9DBA1DCC2FB5B68FE82B9409B7EA6A`。

## RevA 接线

### 八路灰度与温感

| 信号 | RevA 接口 | STM32 | 配置 |
| --- | --- | --- | --- |
| AD0 | J_S1 第 3 脚 | PA0 | 地址输出，最低位 |
| AD1 | J_S2 第 3 脚 | PA2 | 地址输出 |
| AD2 | J_S3 第 3 脚 | PA3 | 地址输出，最高位 |
| OUT | J_S4 第 3 脚 | PA4 | 数字输入 |
| TEMP | J_TEMP 第 3 脚 | PA1 | ADC1 通道 1，通过 DMA 采集 |

J_S1～J_S5 的第 1 脚是 3.3 V，第 2 脚是 GND。八路模块的电源线接实际 5 V，GND 与主控共地。PA4 接入前须确认模块 OUT 的高电平与 3.3 V 输入兼容。J_S5 信号脚空闲。

TIM1 每 1 ms 选通或读取一路灰度，下一次中断读取前一次选中的通道。循迹环每 10 ms 使用一帧八路数据。OLED 的 `RAW` 显示 X1～X8 的原始数字电平，`X1-X8` 显示归一化后的读数，黑线为 1，白底为 0。

### 电机、电源和按键

| 功能 | 引脚或接口 |
| --- | --- |
| 左轮 `J_ML` | TB6612 A 通道，PA6 为 TIM3_CH1 PWM，PB10/PB11 为 AIN1/AIN2 |
| 右轮 `J_MR` | TB6612 B 通道，第 1、2 脚分别接 BO1、BO2。PA7 为 TIM3_CH2 PWM，PB12/PB13 为 BIN1/BIN2 |
| STBY | PB14，运行时拉高，停车时拉低 |
| 供电 `J_PWR` | 第 1、2 脚 `LOG+` / `LOG−` 为逻辑电源。第 3、4 脚 `MOT+` / `MOT−` 为电机电源 |
| START / STOP / MODE / DIST | PB15 / PA8 / PB0 / PB1，输入上拉，按下为低 |
| OLED | PB6/PB7，I2C1，地址 0x3C |
| 蜂鸣器 / LED | PB9 蜂鸣器低电平触发。PB8 为 TIM4_CH3 LED PWM |

原理图将逻辑 GND 和电机 PGND 在外部负极分配点单点相连。逻辑入口使用稳压 5 V，电机支路电压按 TT 电机额定值设置。借用实车布线以实际走线为准。参考工程 `Car_PID_Base` 的右轮 PWM 是 PA0（TIM2_CH1），RevA 右轮 PWM 是 PA7（TIM3_CH2）。

## 控制逻辑与答辩定位

| 代码位置 | 打开后重点看什么 |
| --- | --- |
| `User/APP/app.c` | `App_Init()`、`Display()`、`StopAndClear()`、`Key_Get()`、`App_Task()`。文件末尾的 TIM1 回调是 10 ms 循迹环 |
| `User/PID/alg_pid.c`、`alg_pid.h` | 沿用 Base 的 `PID_t` 和 `pid_compute()`。圆、方、椭圆、五角星分别使用 `circle`、`square`、`oval`、`star` |
| `User/MOTOR/bsp_motor.c` | `Set_LeftMotor(int16_t PWM)`、`Set_RightMotor(int16_t PWM)` 的正转、反转和零输出分支，以及 STBY 控制 |
| `User/Line_Tracking_Sensor/LT_Sensor.c` | `LT_Sensor_Tick()` 选通和采集，`LT_Sensor_Get()` 得到循迹读数。黑白校准由此模块管理 |
| `User/KEY/bsp_key.c` | `Key_GetState()`、`Key_Tick()`、`Key_GetNum()`。沿用 Base 的按键编号，1 启动、2 切模式、3 停车 |
| `User/Motor_config.h` | `CarState_t`、PWM 参数、灰度极性与朝向、温感参数 |

运行和故障沿用 Base 的 `Mode`、`Start`、`ST_FAULT`、`fault_message`。超时使用 `lap_done`、`run_timeout` 和 `run_time_ms`。RevA 由循迹 PID 计算 `DeltaSpeed`，再分配给左右轮的开环 PWM。编码器源码在 Keil 的 `ENCODER` 分组中供对照。RevA 当前使用 TIM3 输出电机 PWM，两轮速度闭环、自动定距和按脉冲计圈需要接入编码器后恢复。

Keil 的 **Watch 1** 已预置 `Mode`、`Start`、`Sensor_Data`、`line_position`、`DeltaSpeed`、`duty_left`、`duty_right`、四组 PID 和 `count3`。展示循迹时可展开当前模式的 PID，观察 `Actual`、`Error0` 和 `Out` 如何随黑线位置变化。

| 参数 | 当前值和含义 |
| --- | --- |
| `STANDARD_DUTY` | 28%，直行和循迹的基础 PWM |
| `STRAIGHT_DUTY_MAX` | 45%，每轮最终 PWM 上限 |
| `SPEED_RAGE` | 34 个百分点，两轮纠偏差值上限 |
| `LEFT_DUTY_TRIM`、`RIGHT_DUTY_TRIM` | 都为 0，分别给左、右轮加固定 PWM 偏移 |
| `START_RAMP_MS`、`RUN_TIMEOUT_MS` | 250 ms 起步渐增，运行 20 s 后停车 |
| `LINE_LOST_TIMEOUT_MS` | 全黑或全白持续 300 ms 后进入丢线故障 |
| `GRAY_X1_ON_RIGHT` | 0，默认 X1 在车头左侧。实车安装方向相反时设为 1 |
| `TEMP_NTC_BETA_K` | 0，只显示温感输入电压。填写实际 Beta 值后编译温度计算分支 |

## 烧录与实车验收

1. 打开本页列出的 `car.uvprojx`，确认当前目标为 `car`。用 Keil 下载或在烧录工具中明确选择本页列出的 HEX，记录实际使用的文件名。
2. 架空车轮并接通实车原有电机电源。复位后确认 OLED 进入 `SELECT MODE`，轮子静止。保持 `default` 直行模式，短按 START，观察约 250 ms 后两轮是否达到 `PWM L:28% R:28%`。核对实际方向和 STOP，随后再落地。
3. 停车时把八个探头同时放在白底，按一次 DIST。看到 `BLACK THEN DIST` 后，在足够宽的黑色表面再按一次 DIST。看到 `CAL OK` 后，让黑线从车头左侧移到右侧，核对 `X1-X8`、`line_position` 和左右轮纠偏。校准值存于 RAM，复位后恢复默认极性。
4. 直行通过后再试圆、方、椭圆和五角星。检查丢线时是否停车并显示 `LINE LOST`，按 MODE 退出故障。ADC 故障显示 `ADC ERROR`，处理后复位。

如果正确固件在直行模式下仍显示 `PWM R:28%` 而右轮不转，优先确认当前固件和实车的引脚对应关系。在屏幕显示 PWM 的时段核对 `J_MR` 两脚间的输出、`J_PWR` 第 3、4 脚的电机电源、驱动板 STBY 和 PA7 的实际信号。OLED 的 PWM 数值记录软件占空比。

## 验证记录

- 两个 D 盘 Keil 入口均完成编译、链接和 HEX 生成，**0 错误、0 警告**。
- 主机模拟覆盖 256 种灰度组合、四种循迹模式、黑白校准、转向符号、丢线停车、STOP、20 s 超时与 ADC 故障。电机和按键模块另验证了 PWM 通道、方向、限幅、STBY、去抖和 STOP 优先级。
- 现版独立看门狗的标称超时约 600 ms。前台和控制中断都正常运行时才喂狗。复位后电机回到待机，需再次按 START。模拟的正常启动过程未触发软件蜂鸣。
- 正确 HEX 的实车烧录、左右轮起转、探头左右顺序和黑白极性待复验。
