#include "app.h"
#include "tim.h"
#include "alg_pid.h"
#include "bsp_oled.h"
#include "bsp_key.h"
#include "LT_Sensor.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "Motor_config.h"
#include "bsp_led.h"
#include "Beep.h"
#include <stdio.h>

// #include "bsp_dht11.h"
// #include "UART_Transmit.h"

volatile uint16_t count1,count3;
volatile uint8_t Mode=ST_STAIGHT,Start=0;//START为0时强制进入s0，为1时取消状态位固定
float DeltaSpeed;
static uint16_t encoder_last;
volatile int16_t encoder_cnt1=0;
uint16_t Sensor_Data[5];
static uint32_t last_oled_tick = 0;

// OLED 累加编码器脉冲，求平均后再换算速度。
static volatile int32_t oled_left_speed_sum = 0;
static volatile int32_t oled_right_speed_sum = 0;
static volatile uint32_t oled_speed_samples = 0;
// static uint32_t last_uart_tick = 0;
static uint16_t line_lost_ms = 0;
// static const char *volatile fault_message = "LINE LOST";
char line[20] = "";

// static volatile int16_t g_duty_l = 0;
static volatile int16_t g_duty_r = 0;

static uint32_t left_pulse  = 0;
static uint32_t right_pulse = 0;
static uint32_t pulse       = 0;
// static int32_t straight_pulse_error = 0;
// static uint32_t straight_left_forward_ms = 0;
// static uint32_t straight_right_forward_ms = 0;
// static volatile int32_t right_nonforward_counts = 0;
// static volatile int16_t fault_right_duty = -1;
static int8_t right_encoder_direction = 0;
static int32_t right_encoder_probe_count = 0;
// static volatile uint32_t right_encoder_a_edges = 0;
// static volatile uint32_t right_encoder_b_edges = 0;
// static uint32_t right_forward_a_edges = 0;
// static uint32_t right_forward_b_edges = 0;
static uint32_t run_target_pulse = 0;
static uint32_t run_start_tick   = 0;
static uint32_t run_time_ms      = 0;
static uint8_t  lap_done         = 0;
static uint8_t  run_timeout      = 0;

PID_t circle=
{
	.kp=30.0f,
	.ki=0.0f,
	.kd=3.0f,
	.Target=0,//轨迹环要居中
	.OutMax=100,
	.OutMin=-100
};
PID_t square=
{
	.kp=18.0f,
	.ki=0.0f,
	.kd=3.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t oval=
{
	.kp=12.0f,
	.ki=0.0f,
	.kd=2.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t star=
{
	.kp=12.0f,
	.ki=0.0f,
	.kd=2.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t Leftspeed=//双环轨迹加速度再加个位置环
{
	.kp=SPEED_CH1_KP,
	.ki=SPEED_KI,
	.kd=SPEED_KD,
	.OutMax=100,
	.OutMin=0
};
PID_t Rightspeed=
{
	.kp=SPEED_CH2_KP,
	.ki=SPEED_KI,
	.kd=SPEED_KD,
	.OutMax=100,
	.OutMin=0
};
PID_t PosPID =
{
    .kp = 0.03f,
    .ki = 0.0f,
    .kd = 0.0f,
    .Target = 0,
    .Actual = 0,
    .OutMax = 50,       //最大速度
    .OutMin = 0         //不可以倒车
};


// typedef struct
// {
	// float v;
	// float duty;
// } FfPoint;

// static const FfPoint FF_L[] =
// {
	// {  0.0f,  15.5f},
	// {  3.0f,  20.0f},
	// {  5.0f,  30.0f},
	// { 12.2f,  40.0f},
	// { 13.1f,  50.0f},
	// { SPEED_V100, 100.0f},
// };

// static const FfPoint FF_R[] =
// {
	// {  0.0f,  16.0f},
	// {  2.0f,  20.0f},
	// {  6.0f,  30.0f},
	// { 11.7f,  40.0f},
	// { 13.4f,  50.0f},
	// { SPEED_V100, 100.0f},
// };

// static float ff_lookup(const FfPoint *tab, int n, float v)
// {
	// int i;
	// if (v <= tab[0].v)
	// {
		// return tab[0].duty;
	// }
	// for (i = 1; i < n; i++)
	// {
		// if (v <= tab[i].v)
		// {
			// float k = (v - tab[i - 1].v) / (tab[i].v - tab[i - 1].v);
			// return tab[i - 1].duty + k * (tab[i].duty - tab[i - 1].duty);
		// }
	// }
	// return tab[n - 1].duty;
// }

static void apply_motor_duty(int16_t left, int16_t right)
{
	// g_duty_l = left;
	g_duty_r = right;
	Set_LeftMotor(left);
	Set_RightMotor(right);
}

// static int16_t speed_duty(PID_t *pid, const FfPoint *table, int points, int16_t limit)
// {
	// float previous_integral = pid->ErrorInt;
	// pid_compute(pid);
	// if (pid->Error0 > SPEED_INT_BAND || pid->Error0 < -SPEED_INT_BAND)
		// pid->ErrorInt = previous_integral;

	// float feedforward = pid->Target > 0.1f ? ff_lookup(table, points, pid->Target / SPEED_SCALE) : 0.0f;
	// int16_t duty = (int16_t)(feedforward + pid->Out);
	// if (duty < 0) return 0;
	// if (duty > limit) return limit;
	// return duty;
// }

static int32_t right_forward_delta(int16_t raw_delta, uint32_t elapsed_ms)
{
	if ((elapsed_ms < START_RAMP_MS || right_encoder_direction == 0) && g_duty_r > 0)
	{
		// 起步期间允许连续反向计数纠正先前的极性判断。
		if ((raw_delta > 0 && right_encoder_probe_count < 0) ||
		    (raw_delta < 0 && right_encoder_probe_count > 0))
			right_encoder_probe_count = 0;
		right_encoder_probe_count += raw_delta;
		if (right_encoder_probe_count >= RIGHT_ENCODER_DIRECTION_PULSES)
			right_encoder_direction = 1;
		else if (right_encoder_probe_count <= -RIGHT_ENCODER_DIRECTION_PULSES)
			right_encoder_direction = -1;
	}
	return (int32_t)raw_delta * right_encoder_direction;
}

// static const char *right_encoder_fault_message(void)
// {
	// uint8_t a_seen = right_encoder_a_edges != right_forward_a_edges;
	// uint8_t b_seen = right_encoder_b_edges != right_forward_b_edges;
	// if (!a_seen)
		// return b_seen ? "ENC R NO A" : "ENC R NO EDGE";
	// if (!b_seen)
		// return "ENC R NO B";
	// return right_encoder_direction == 0 ? "ENC R NO DIR" : "ENC R NO FWD";
// }

void App_Init(void)//所有外接需要初始值的初始化部分
{

	LED_Init();
    // DHT11_Init();

	if (OLED_Init() == HAL_OK)
    {
        Display();
        OLED_Update();
    }
	HAL_TIM_Base_Start_IT(&htim1);
	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);

	encoder_last=Encoder_GetLeftCnt();
	Beep(100);
}


// static void Display_Env(void)
// {
    // DHT11_Status st = DHT11_GetStatus();
    // if (st == DHT11_OK)
    // {
        // OLED_Printf(1, 48, OLED_6X8, "Temp:%.1f C", (double)DHT11_GetTemperature());
        // OLED_Printf(1, 56, OLED_6X8, "RH:%.1f %%", (double)DHT11_GetHumidity());
    // }
    // else
    // {
        // OLED_Printf(1, 48, OLED_6X8, "Temp:--");
        // OLED_Printf(1, 56, OLED_6X8, "RH:--");
    // }

    // if (!Start && Mode != ST_FAULT && !lap_done && (st == DHT11_OK || st == DHT11_BAD_CHECKSUM))
    // {
        // const uint8_t *raw = DHT11_GetRawData();
        // OLED_Printf(1, 32, OLED_6X8, "Raw:%02X %02X %02X %02X %02X",
                    // (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2],
                    // (unsigned)raw[3], (unsigned)raw[4]);
    // }
// }

// static void Format_EnvWarning(void)
// {
    // static const char *const warning[] = { "NO RESP", "RESP TIME", "DATA TIME" };
    // DHT11_Status st = DHT11_GetStatus();
    // if (st >= DHT11_NO_RESPONSE && st <= DHT11_DATA_TIMEOUT)
        // snprintf(line, sizeof(line), "DHT %s", warning[st - DHT11_NO_RESPONSE]);
    // else if (DHT11_IsOverTemp())
        // snprintf(line, sizeof(line), "OVER TEMP %dC", (int)DHT11_GetTemperature());
// }

void Display(void)//给屏幕留的显示函数
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	int32_t left_speed_sum = oled_left_speed_sum;
	int32_t right_speed_sum = oled_right_speed_sum;
	uint32_t speed_samples = oled_speed_samples;
	float left_target = 0.0f;
	float right_target = 0.0f;
	// int left_pwm = 0;
	// int right_pwm = 0;
	if (Start)
	{
		left_target = Leftspeed.Target;
		right_target = Rightspeed.Target;
		// left_pwm = g_duty_l;
		// right_pwm = g_duty_r;
	}
	oled_left_speed_sum = 0;
	oled_right_speed_sum = 0;
	oled_speed_samples = 0;
	__set_PRIMASK(primask);

	float left_display_speed = 0.0f;
	float right_display_speed = 0.0f;
	if (speed_samples != 0)
	{
		left_display_speed = (float)left_speed_sum * SPEED_SCALE / speed_samples;
		right_display_speed = (float)right_speed_sum * SPEED_SCALE / speed_samples;
	}

	if (Mode == ST_FAULT)
    {
        // snprintf(line, sizeof(line), "%s", fault_message);
        snprintf(line, sizeof(line), "LINE LOST");
    }
    else if (Start && line_lost_ms > 0)
    {
        snprintf(line, sizeof(line), "LOSING %d%%", (int)(line_lost_ms * 100U / LINE_LOST_TIMEOUT_MS));
    }
    else
    {
        line[0] = '\0';
        // Format_EnvWarning();
    }

	OLED_Clear();
	// Display_Env();
	if(Mode==ST_FAULT)//故障
	{
		// OLED_Printf(1,8,OLED_6X8,"error error error");
		OLED_Printf(1,16,OLED_6X8,"%-20s",line);
		OLED_Printf(1, 24, OLED_6X8, "PRESS MODE");
		// if (fault_right_duty >= 0)
			// OLED_Printf(1, 32, OLED_6X8, "Rcnt:%ld P:%d%%", (long)right_nonforward_counts, fault_right_duty);
		return ;
	}

	if (!Start && lap_done)//完成页面
    {
        float mm = ((float)pulse * 1000.0 / (float)FIXED_PULSES_PER_METER);

        if (run_timeout)
        {
            OLED_Printf(1, 8, OLED_6X8, "TIMEOUT");
        }
        else if (Mode == ST_FIXED)
        {
            OLED_Printf(1, 8, OLED_6X8, "FIXED DONE");
        }
        else
        {
            OLED_Printf(1, 8, OLED_6X8, "LAP DONE");
        }

        OLED_Printf(1, 16, OLED_6X8, "p:%lu/%lu",(unsigned long)pulse,(unsigned long)run_target_pulse);
        OLED_Printf(1, 24, OLED_6X8, "t:%.2f s",run_time_ms / 1000.0);
        OLED_Printf(1, 32, OLED_6X8, "d:%f mm",mm);
        OLED_Printf(1, 40, OLED_6X8, "%-20s", line);

        return;
    }

	if(Start)
	{

		if (Mode == ST_FIXED)
		{
			float mm = ((float)pulse * 1000.0 / FIXED_PULSES_PER_METER);

			OLED_Printf(1,  1, OLED_6X8, "mode:fixed");
			OLED_Printf(1, 16, OLED_6X8, "d:%f/1000mm",mm);
			// OLED_Printf(1, 24, OLED_6X8, "L:%.1f/%.0f P:%d%%", left_display_speed, left_target, left_pwm);
			OLED_Printf(1, 24, OLED_6X8, "L:%.1f/%.1f", left_display_speed, left_target);
			// OLED_Printf(1, 32, OLED_6X8, "R:%.1f/%.0f P:%d%%", right_display_speed, right_target, right_pwm);
			OLED_Printf(1, 32, OLED_6X8, "R:%.1f/%.1f", right_display_speed, right_target);
			OLED_Printf(1, 40, OLED_6X8, "%-20s", line);

			return;
		}
	
		switch(Mode)			//运行态页面
		{
			case ST_STAIGHT:OLED_Printf(1,1,OLED_6X8,"mode:default");break;
			case ST_CIRCLE:OLED_Printf(1,1,OLED_6X8,"mode:circle");break;
			case ST_SQUARE:OLED_Printf(1,1,OLED_6X8,"mode:square");break;
			case ST_OVAL:OLED_Printf(1,1,OLED_6X8,"mode:oval");break;
			case ST_STAR:OLED_Printf(1,1,OLED_6X8,"mode:star");break;
			default :break;
		}

		// OLED_Printf(1,8,OLED_6X8,"channel1~5: %d %d %d %d %d",Sensor_Data[0],Sensor_Data[1],Sensor_Data[2],Sensor_Data[3],Sensor_Data[4]);
		// OLED_Printf(1, 16, OLED_6X8, "L:%.1f/%.0f P:%d%%", left_display_speed, left_target, left_pwm);
		OLED_Printf(1, 16, OLED_6X8, "L:%.1f/%.1f", left_display_speed, left_target);
		// OLED_Printf(1, 24, OLED_6X8, "R:%.1f/%.0f P:%d%%", right_display_speed, right_target, right_pwm);
		OLED_Printf(1, 24, OLED_6X8, "R:%.1f/%.1f", right_display_speed, right_target);
		// OLED_Printf(1, 32, OLED_6X8, "p:%u", pulse);
		OLED_Printf(1,40,OLED_6X8,"%-20s",line);

	}
	else//停止态界面
	{
		OLED_Printf(1,  0, OLED_6X8, "SELECT MODE");

		OLED_Printf(1,  8, OLED_6X8, "default");
		OLED_Printf(64, 8, OLED_6X8, "circle");
		OLED_Printf(1,  16, OLED_6X8, "square");
		OLED_Printf(64, 16, OLED_6X8, "oval");
		OLED_Printf(1,  24, OLED_6X8, "star");
		OLED_Printf(64, 24, OLED_6X8, "fixed");

		OLED_Printf(1, 40, OLED_6X8, "%-20s", line);

		if (Mode == ST_STAIGHT)//光标显示
		{
			OLED_ReverseArea(1, 8, 6 * 7, 8);
		}
		else if (Mode == ST_CIRCLE)
		{
			OLED_ReverseArea(64, 8, 6 * 6, 8);
		}
		else if (Mode == ST_SQUARE)
		{
			OLED_ReverseArea(1, 16, 6 * 6, 8);
		}
		else if (Mode == ST_OVAL)
		{
			OLED_ReverseArea(64, 16, 6 * 4, 8);
		}
		else if (Mode == ST_STAR)
		{
			OLED_ReverseArea(1, 24, 6 * 4, 8);
		}
		else if (Mode == ST_FIXED)
		{
			OLED_ReverseArea(64, 24, 6 * 5, 8);
		}

	}
}

void StopAndClear(void)      //停车同时清控制状态
{
    Start=0;                      
    apply_motor_duty(0, 0);

    encoder_last = Encoder_GetLeftCnt();
    (void)Encoder_GetRightSpeed(&encoder_cnt1);
    oled_left_speed_sum = 0;
    oled_right_speed_sum = 0;
    oled_speed_samples = 0;

    Leftspeed.ErrorInt=0;  Rightspeed.ErrorInt=0;
    Leftspeed.Error0=0;    Leftspeed.Error1=0;    
    Rightspeed.Error0=0;   Rightspeed.Error1=0;

    circle.ErrorInt=0;  circle.Error0=0;  circle.Error1=0;
    square.ErrorInt=0;  square.Error0=0;  square.Error1=0;
    oval.ErrorInt=0;    oval.Error0=0;    oval.Error1=0;
	star.ErrorInt=0;    star.Error0=0;    star.Error1=0;

    PosPID.ErrorInt = 0;
    PosPID.Error0   = 0;
    PosPID.Error1   = 0;
    PosPID.Out      = 0;

    count1=0;  count3=0;
    line_lost_ms=0;
    DeltaSpeed=0;
}

static uint32_t Run_TargetPulse(void)//确认本轮目标脉冲
{
    switch (Mode)
    {
        case ST_CIRCLE: return LAP_PULSE_CIRCLE;
        case ST_SQUARE: return LAP_PULSE_SQUARE;
        case ST_OVAL:   return LAP_PULSE_OVAL;
        case ST_STAR:   return LAP_PULSE_STAR;
        case ST_FIXED:  return (uint32_t)FIXED_PULSES_PER_METER;
        default:        return 0;
    }
}

static void Run_Reset(void)//重置(和stopandclear不一样！！！)
{
    left_pulse  = 0;
    right_pulse = 0;
    pulse       = 0;
    // straight_pulse_error = 0;
    // straight_left_forward_ms = 0;
    // straight_right_forward_ms = 0;
    // right_nonforward_counts = 0;
    // fault_right_duty = -1;
    right_encoder_direction = 0;
    right_encoder_probe_count = 0;
    // right_forward_a_edges = right_encoder_a_edges;
    // right_forward_b_edges = right_encoder_b_edges;

    run_target_pulse = Run_TargetPulse();
    run_start_tick   = HAL_GetTick();
    run_time_ms      = 0;
    lap_done         = 0;
    run_timeout      = 0;

    PosPID.ErrorInt = 0;
    PosPID.Error0   = 0;
    PosPID.Error1   = 0;
    PosPID.Out      = 0;
}

static void Run_Stop(void)
{
	run_time_ms = HAL_GetTick() - run_start_tick;
	lap_done = 1;
	StopAndClear();
}

static void Run_Timeout(void)
{
	run_time_ms = HAL_GetTick() - run_start_tick;
	lap_done = 1;
	run_timeout = 1;
	StopAndClear();
}

// static uint8_t update_straight_control(uint32_t elapsed_ms, int32_t leftdelta,
                                       // int32_t rightdelta, float *difference)
// {
	// if (leftdelta > 0 || elapsed_ms < START_RAMP_MS)
		// straight_left_forward_ms = elapsed_ms;
	// if (rightdelta > 0 || elapsed_ms < START_RAMP_MS)
	// {
		// straight_right_forward_ms = elapsed_ms;
		// right_nonforward_counts = 0;
	// }
	// else
		// right_nonforward_counts += rightdelta;
	// if (rightdelta > 0)
	// {
		// right_forward_a_edges = right_encoder_a_edges;
		// right_forward_b_edges = right_encoder_b_edges;
	// }

	// uint8_t left_timeout = elapsed_ms - straight_left_forward_ms >= STRAIGHT_ENCODER_TIMEOUT_MS;
	// uint8_t right_timeout = elapsed_ms - straight_right_forward_ms >= STRAIGHT_ENCODER_TIMEOUT_MS;
	// if (left_timeout || right_timeout)
	// {
		// if (right_timeout)
			// fault_right_duty = g_duty_r;
		// fault_message = left_timeout ? (right_timeout ? "ENCODER L/R" : "ENCODER L")
		                             // : right_encoder_fault_message();
		// StopAndClear();
		// Mode = ST_FAULT;
		// Beep(100);
		// return 0;
	// }

	// if (elapsed_ms >= START_RAMP_MS && right_encoder_direction != 0)
		// straight_pulse_error += leftdelta - rightdelta;
	// if (straight_pulse_error > STRAIGHT_SYNC_MAX_PULSES)
		// straight_pulse_error = STRAIGHT_SYNC_MAX_PULSES;
	// else if (straight_pulse_error < -STRAIGHT_SYNC_MAX_PULSES)
		// straight_pulse_error = -STRAIGHT_SYNC_MAX_PULSES;
	// *difference = straight_pulse_error * STRAIGHT_SYNC_GAIN;
	// return 1;
// }

void Key_Get(void)
{
	switch (Key_GetNum())
		{
		
		 case 3:			//停车
				StopAndClear();
				Beep(100);
				break;

		 case 1: 					//启动
			 if (Start == 0 && Mode != ST_FAULT)
				{
					StopAndClear();
					Run_Reset();
					Beep(100);
					Start = 1;
				}
			else
				{
					StopAndClear();
					Beep(100);
					Start = 0;
				}
			break;
		 case 2:				//按下mode切模式
		 		if (Start) StopAndClear(); //停车

				lap_done = 0;
				run_timeout = 0;

				if(Mode<ST_FIXED)Mode++;
				else Mode=ST_STAIGHT;
			break;
		 default:
			 break;
	 }
	
}

void App_Task(void)//所有东西的应用层
{

	Key_Get();
	
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - last_oled_tick) >= 200)//200ms定时器
    {
        last_oled_tick = now;
		// DHT11_Update();
		// LED_SetTemperature(DHT11_GetTemperature());
        Display();
        OLED_Update();
    }
	// if ((uint32_t)(now - last_uart_tick) >= 1000)  //1s定时器
    // {
        // last_uart_tick = now;
        // UART_SendTemperature();

		// if (DHT11_IsOverTemp()) Beep(100); 	//超温警报
    // }
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)//总计时器
{
	
	if(htim->Instance==TIM1)//良好习惯
	{
		Beep_Tick(); //顺便复用
		LED_Breath_Tick();
		Key_Tick();

		if(Start)
		{	
			count1++;
			count3++;

			/*速度环部分(5ms)*/

			if(count1>=5)
			{		
				count1=0;
				
				uint32_t elapsed_ms = HAL_GetTick() - run_start_tick;
				uint16_t encoder_count = Encoder_GetLeftCnt();

				// 前进时左轮 TIM3 计数减少，右轮 EXTI 极性由启动时的计数确定。
				int32_t leftdelta = -(int32_t)(int16_t)(encoder_count - encoder_last);
				int16_t right_raw_delta = Encoder_GetRightSpeed(&encoder_cnt1);
				int32_t rightdelta = right_forward_delta(right_raw_delta, elapsed_ms);
				Leftspeed.Actual = (float)leftdelta * SPEED_SCALE;
				Rightspeed.Actual = (float)rightdelta * SPEED_SCALE;

				oled_left_speed_sum += leftdelta;
				oled_right_speed_sum += rightdelta;
				oled_speed_samples++;

				encoder_last = encoder_count;

				left_pulse += (uint32_t)((leftdelta < 0) ? -leftdelta : leftdelta );
				right_pulse += (uint32_t)((right_raw_delta < 0) ? -right_raw_delta : right_raw_delta);
				pulse = (left_pulse + right_pulse ) / 2;			//获得脉冲数

				if (run_target_pulse != 0)
                {
                    if (pulse >= run_target_pulse)
                    {
                        Run_Stop();
						return ; 
                    }
                    else if (elapsed_ms >= RUN_TIMEOUT_MS)
                    {
                        Run_Timeout();
						return ;
                    }
                }


				float base_speed = STANDARD_SPEED;	
				float different = Mode == ST_STAIGHT ? 0.0f : DeltaSpeed;

				// if (Mode == ST_STAIGHT)
				// {
					// if (!update_straight_control(elapsed_ms, leftdelta, rightdelta, &different))
						// return;
					// if (elapsed_ms < START_RAMP_MS)
					// {
						// Leftspeed.Target = base_speed;
						// Rightspeed.Target = base_speed;
						// apply_motor_duty(STRAIGHT_START_DUTY, STRAIGHT_START_DUTY);
						// return;
					// }
				// }

				
				if(run_target_pulse != 0)
				{
					PosPID.Target = (float)run_target_pulse;
					PosPID.Actual = (float)pulse;
					pid_compute(&PosPID);

					if((float)PosPID.Out < base_speed)
					{
					base_speed = (float)PosPID.Out;//基础值改变
					}
					
					if(base_speed < FIXED_MIN_SPEED)
					{
						base_speed = FIXED_MIN_SPEED;//边界控制
					}

					if(different > base_speed) different = base_speed;
					if(different < -base_speed) different = -base_speed;

				}

				if (Mode != ST_STAIGHT && elapsed_ms < START_RAMP_MS)
				{
					float ramp = (float)elapsed_ms / START_RAMP_MS;
					base_speed *= ramp;
					different *= ramp;
				}

				// if (Mode == ST_STAIGHT)
				// {
					// // 直行纠偏只减领先轮，轮速目标上限保持为巡航速度。
					// Leftspeed.Target = base_speed;
					// Rightspeed.Target = base_speed;
					// if (different > 0.0f)
						// Leftspeed.Target -= different;
					// else
						// Rightspeed.Target += different;
				// }
				// else
				// {
					// Leftspeed.Target = base_speed - different / 2.0f;
					// Rightspeed.Target = base_speed + different / 2.0f;
				// }


				// int16_t duty_max = (Mode == ST_STAIGHT) ? STRAIGHT_DUTY_MAX : 100;
				// int16_t duty_l = speed_duty(&Leftspeed, FF_L, sizeof(FF_L) / sizeof(FF_L[0]), duty_max);
				// int16_t duty_r = speed_duty(&Rightspeed, FF_R, sizeof(FF_R) / sizeof(FF_R[0]), duty_max);
				// apply_motor_duty(duty_l, duty_r);

				Leftspeed.Target = base_speed - different / 2.0f;
				Rightspeed.Target = base_speed + different / 2.0f;
				int16_t duty_max = Mode == ST_STAIGHT ? STRAIGHT_DUTY_MAX : 100;
				Leftspeed.OutMax = duty_max;
				Rightspeed.OutMax = duty_max;
				pid_compute(&Leftspeed);
				pid_compute(&Rightspeed);
				apply_motor_duty(Leftspeed.Out, Rightspeed.Out);

			}






			/*循迹环部分*/

			if(count3>=10)
			{
				count3=0;

				LT_Sensor_Get(Sensor_Data);//读灰度

				if (Mode == ST_STAIGHT || Mode == ST_FIXED)//直行和定距模式不依赖灰度
				{
					DeltaSpeed   = 0.0;
					line_lost_ms = 0;
				}
				else if((Sensor_Data[0]||Sensor_Data[1]||Sensor_Data[2]||Sensor_Data[3]||Sensor_Data[4])==0)//脱线检查
				{
					line_lost_ms += 10;   
					if (line_lost_ms >= LINE_LOST_TIMEOUT_MS)
					{
						Beep(100);
						Start=0;
						apply_motor_duty(0, 0);
						line_lost_ms=0;
						// fault_message = "LINE LOST";
						Mode=ST_FAULT;
					}
				}
				else
				{

					line_lost_ms=0;   

					// 保持各传感器对应的电机修正方向。
					int line_position = 2 * Sensor_Data[0] + Sensor_Data[1]
					                    - Sensor_Data[3] - 2 * Sensor_Data[4];
					square.Actual = line_position;
					oval.Actual = line_position;
					circle.Actual = line_position;
					star.Actual = line_position;

					switch (Mode)
					{
						case ST_CIRCLE:
							pid_compute(&circle);
							DeltaSpeed=(float)circle.Out * SPEED_RAGE / circle.OutMax;//因为最大和最小一般是相反数所以我偷懒了
							break;
						case ST_SQUARE:pid_compute(&square);
							DeltaSpeed=(float)(square.Out*SPEED_RAGE/square.OutMax);
							break;
						case ST_OVAL:pid_compute(&oval);
							DeltaSpeed=(float)(oval.Out*SPEED_RAGE/oval.OutMax);
							break;
						case ST_STAR:pid_compute(&star);
							DeltaSpeed=(float)(star.Out*SPEED_RAGE/star.OutMax);
							break;
						default:
							break;
					}

				}
			}
		}
		
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	 if (GPIO_Pin != ENC2_A_Pin && GPIO_Pin != ENC2_B_Pin)//依旧良好习惯
        return;

    uint32_t pins = GPIOB->IDR;//快速读取，确保读取数据属于同一个瞬间
    int a = (pins & ENC2_A_Pin) != 0;//分辨对应引脚
    int b = (pins & ENC2_B_Pin) != 0;

    if (GPIO_Pin == ENC2_A_Pin)//双边沿四种加四种减//先判断是A还是B在跳变
    {
        // right_encoder_a_edges++;
        encoder_cnt1 += (a != b) ? 1 : -1;//A相跳变，不同为正转，相同为反转
    }
    else
    {
        // right_encoder_b_edges++;
        encoder_cnt1 += (a == b) ? 1 : -1;//B相跳变，相同为正转，不同为反转
	}
	//同时累加到计数器
}

