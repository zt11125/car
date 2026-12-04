# 循迹车 RevA 固件

基于 car 的 2284b29 版本，使用 STM32F103C8T6、HAL 和 Keil MDK。目录、BSP 分层和 OLED 驱动沿用原工程。

[RevA 交接文档](Doc/car_RevA_交接文档.md)

## 打开工程

- Keil 使用 `MDK-ARM/car.uvprojx`，目标名称为 `car`，构建输出为 `MDK-ARM/car/car.hex`。
- `car.ioc` 记录 RevA 的 CubeMX 外设配置。直接编译使用随附的 Core 和 User 源码。需要重新生成时，先在副本上生成并确认 Keil 的 User 分组和应用入口。
- `User/Motor_config.h` 集中放置左右轮方向、PWM、灰度默认极性和探头方向和温感参数。

## 代码位置

- `CarState_t` 在 `User/Motor_config.h` 参数区末尾。MODE 键循环 `ST_STAIGHT` 至 `ST_STAR`，故障使用 `ST_FAULT` 和 `fault_message`，超时使用 `lap_done` 和 `run_timeout`。
- `Mode`、`Start`、`DeltaSpeed`、`Sensor_Data` 及四个循迹 PID `circle`、`square`、`oval`、`star` 在 `User/APP/app.c` 顶部，PID 定义在应用函数之前。将各模式的 `kp`、`ki`、`kd` 直接改在各自的 `PID_t` 定义里。
- 应用层沿用 `App_Init()`、`Display()`、`StopAndClear()`、`Key_Get()`、`App_Task()` 的顺序。原 TIM1 回调在 `User/APP/app.c` 末尾。
- 八路灰度由 `User/Line_Tracking_Sensor/LT_Sensor.c` 选通和归一化。`app.c` 的 TIM1 回调按 `Car_PID_Base` 的结构运行 10 ms 循迹环，用 `switch(Mode)` 分别计算四个循迹 PID。`SPEED_RAGE` 是左右轮 PWM 差值上限。温感 ADC、DMA 及回调在 `Core/Src/adc.c`。
- 左右轮输出在 `User/MOTOR/bsp_motor.c` 开头，按键、蜂鸣器、LED 和 OLED 的驱动各自在原 BSP 目录。

## RevA 引脚

| 外设 | 连接和固件用途 |
|---|---|
| TB6612 左轮 A | PA6 PWMA（TIM3_CH1）、PB10 AIN1、PB11 AIN2 |
| TB6612 右轮 B | PA7 PWMB（TIM3_CH2）、PB12 BIN1、PB13 BIN2 |
| 电机使能 | PB14 STBY，运行时使能，停车时关闭 |
| 八路灰度选址 | AD0 接 J_S1.3（PA0）、AD1 接 J_S2.3（PA2）、AD2 接 J_S3.3（PA3） |
| 八路灰度输出 | OUT 接 J_S4.3（PA4），J_S5 信号脚未用 |
| TEMP | PA1，ADC1 通道 1 |
| START / STOP / MODE / DIST | PB15 / PA8 / PB0 / PB1，输入上拉，按键接地 |
| OLED | PB6 / PB7，I2C1，默认地址 0x3C |
| 蜂鸣器 / LED | PB9 低电平启动蜂鸣，PB8 TIM4_CH3 低电平点亮 LED |
| USART1 | PA9 TX、PA10 RX，115200 |
| SWD | 模块自带 SWD 端口，PA13 SWDIO、PA14 SWCLK |

TIM1 每 1 ms 处理按键、蜂鸣器、LED 和一路灰度。选中探头后，于下一次 1 ms 中断读取 OUT。每 10 ms 使用一组八路读数，并通过 ADC1 和 DMA1 Channel1 读取温感。TIM3 用于双轮 20 kHz PWM。

八路模块的 5V 接实际 5V 电源，GND 与主控共地。J_S1～J_S4 的 1 脚是 3V3。接入 PA4 前核对 OUT 的高电平与 STM32 3.3 V 输入兼容。

## Keil 调试

- 工程树展开 `User/APP`、`User/PID`、`MOTOR`、`KEY` 和 `Line_Tracking_Sensor`。两轮驱动入口为 `Set_LeftMotor(int16_t PWM)`、`Set_RightMotor(int16_t PWM)`，实际输出使用 TIM3 左轮 CH1、右轮 CH2 和 PB14 STBY。
- Watch 1 预置 `Mode`、`Start`、`Sensor_Data`、`line_position`、`DeltaSpeed`、`duty_left`、`duty_right`、四个 `PID_t` 和 `count3`。展开对应模式的 PID 可查看 `Target`、`Actual`、`Error0`、`Out`。
- `ENCODER` 分组提供 Base 的编码器源码供对照，RevA 的构建排除了该模块，因为当前硬件将 TIM3 用作电机 PWM，且未接两轮编码器。

## 操作

- START 启动或停车，STOP 停车，MODE 切换直行和原循迹模式。循迹启动时需要同时读到黑和白。八路全黑或全白持续 300 ms 时进入 `ST_FAULT` 并停车，按 MODE 退出丢线故障。ADC 故障需要复位。
- 停车时，把八个探头同时放在白底，按一次 DIST。看到 `BLACK THEN DIST` 后，把八个探头同时放在足够宽的黑色表面，再按一次 DIST。每路在两次测量间都改变电平时，OLED 显示 `CAL OK`。校准值保存在 RAM 中，复位后恢复 `GRAY_DEFAULT_BLACK_HIGH`。
- OLED 上的 L/R 是左右 PWM 百分比。`X1-X8` 以黑线为 1，`RAW` 显示八路原始 GPIO 电平。默认 X1 在车头左侧，若实际在右侧，将 `GRAY_X1_ON_RIGHT` 设为 1。
- RevA 缺少两轮编码器接口，电机使用开环 PWM，保留原循迹 PID。当前目标没有编码器速度闭环、自动定距或脉冲计圈。循迹丢线 300 ms 或运行到 20 s 后停车。超时页沿用 Base 的 `lap_done`、`run_timeout` 和 `run_time_ms`。
- 温感默认显示 TEMP 输入电压。已接裸 NTC 时，在板上按原理图安装 10 kΩ R1，并将 NTC 接 TEMP 与 GND。按实际器件填写 `TEMP_NTC_BETA_K`、`TEMP_NTC_R25_OHM` 后可显示温度。
- 前台和控制中断都正常运行时才喂独立看门狗，标称超时约 600 ms。复位后电机处于停车状态，需要再次按 START。
- 默认巡航 PWM 为 28%，上限 45%。第一次测试先架空轮子确认正向。方向反了可改 `LEFT_MOTOR_REVERSED` 或 `RIGHT_MOTOR_REVERSED`，左右有偏差可调 `LEFT_DUTY_TRIM` 或 `RIGHT_DUTY_TRIM`。
