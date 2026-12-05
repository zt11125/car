#include "app.h"
#include "adc.h"
#include "iwdg.h"
#include "tim.h"
#include "alg_pid.h"
#include "bsp_oled.h"
#include "bsp_key.h"
#include "LT_Sensor.h"
#include "bsp_motor.h"
#include "Motor_config.h"
#include "bsp_led.h"
#include "Beep.h"
#if TEMP_NTC_BETA_K > 0
#include <math.h>
#endif





static volatile uint32_t count1;
volatile uint16_t count3;
volatile uint8_t Mode = ST_STAIGHT, Start = 0U;
float DeltaSpeed;
uint16_t Sensor_Data[LT_SENSOR_COUNT];
uint16_t last_Sensor_Data[LT_SENSOR_COUNT];//五角星会8个1，所以维持原样
volatile int16_t line_position;
static uint32_t last_oled_tick;
volatile int8_t duty_left;
volatile int8_t duty_right;
static volatile uint16_t temperature_sample;
static volatile bool sampled;
static uint16_t line_lost_ms;
static const char *volatile fault_message="LINE LOST";
static uint32_t run_start_tick;
static uint32_t run_time_ms;
static uint8_t lap_done;
static bool oled_ready;

PID_t circle=
{
	.kp=30.0f,
	.ki=0.0f,
	.kd=3.0f,
	.Target=0,//轨迹环要居中
	.OutMax=100,
	.OutMin=-100,
	.loop_ms=26370
};
PID_t square=
{
	.kp=40.0f,
	.ki=0.0f,
	.kd=3.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100,
	.loop_ms=33240

};
PID_t oval=
{
	.kp=20.0f,
	.ki=0.0f,
	.kd=2.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100,
	.loop_ms=52030

};
PID_t star=
{
	.kp=80.0f,
	.ki=0.0f,
	.kd=2.0f,
	.Target=0,
	.OutMax=100,
	.OutMin=-100,
	.loop_ms=200000

};


static void apply_motor_duty(int16_t left, int16_t right)
{
    if (left < -STRAIGHT_DUTY_MAX)
        left = -STRAIGHT_DUTY_MAX;
    if (left > STRAIGHT_DUTY_MAX)
        left = STRAIGHT_DUTY_MAX;

   if (right < -STRAIGHT_DUTY_MAX)
        right = -STRAIGHT_DUTY_MAX;
    else if (right > STRAIGHT_DUTY_MAX)
        right = STRAIGHT_DUTY_MAX;

    duty_left = left;
    duty_right = right;
    Set_LeftMotor(left);
    Set_RightMotor(right);
}

void App_Init(void)
{
    Motor_Init();
    LED_Init();
    oled_ready = OLED_Init() == HAL_OK;
    if (ADC1_StartTemperature() != HAL_OK)
    {
        StopAndClear();
        fault_message = "ADC ERROR";
        Mode = ST_FAULT;
    }
    if (oled_ready)
    {
        Display();
        OLED_Update();
    }
    if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
        Error_Handler();
}

static void display_temperature(uint16_t adc)
{
#if TEMP_NTC_BETA_K > 0
    if (adc == 0U || adc >= 4095U)
    {
        OLED_ShowString(0, 32, "NTC OPEN/SHORT", OLED_6X8);
        return;
    }
    float resistance = (float)TEMP_PULLUP_OHM * adc / (4095U - adc);
    float temp_c = 1.0f / (1.0f / 298.15f +
                   logf(resistance / TEMP_NTC_R25_OHM) / TEMP_NTC_BETA_K) - 273.15f;
    LED_SetTemperature(temp_c);
    temp_c += 120.0f; // OLED 显示偏移（℃）
    unsigned tenth = (unsigned)(fabsf(temp_c) * 10.0f + 0.5f);
    OLED_Printf(0, 32, OLED_6X8, "TEMP %c%u.%u C", temp_c < 0.0f ? '-' : ' ',
                tenth / 10U, tenth % 10U);
#else
    unsigned mv = ((uint32_t)adc * ADC_REFERENCE_MV + 2047U) / 4095U;
    OLED_Printf(0, 32, OLED_6X8, "TEMP %umV", mv);
#endif
}

void Display(void)//给屏幕留的显示函数
{
	uint16_t display_sensor_data[LT_SENSOR_COUNT];
	uint32_t primask=__get_PRIMASK();
	__disable_irq();
	uint8_t mode=Mode;
	uint8_t running=Start;
	uint8_t finished=lap_done;
	uint32_t elapsed=run_time_ms;
	uint16_t lost_ms=line_lost_ms;
	unsigned left_pwm=duty_left;
	unsigned right_pwm=duty_right;
	const char *fault=fault_message;
	bool adc_fault=ADC1_HasError();
	bool have_sample=sampled;
	uint16_t temperature=temperature_sample;
	const volatile uint16_t *data=Sensor_Data;
	for(unsigned i=0;i<LT_SENSOR_COUNT;i++)display_sensor_data[i]=data[i];
	__set_PRIMASK(primask);

	OLED_Clear();
	if(have_sample)
	{
		display_temperature(temperature);
		OLED_Printf(1,48,OLED_6X8,"X1-X8 %u%u%u%u%u%u%u%u",
		            (unsigned)display_sensor_data[0],(unsigned)display_sensor_data[1],
		            (unsigned)display_sensor_data[2],(unsigned)display_sensor_data[3],
		            (unsigned)display_sensor_data[4],(unsigned)display_sensor_data[5],
		            (unsigned)display_sensor_data[6],(unsigned)display_sensor_data[7]);
	}

	if(mode==ST_FAULT)//故障
	{
		OLED_Printf(1,16,OLED_6X8,"%s",fault);
		OLED_Printf(1,24,OLED_6X8,"%s",adc_fault ? "RESET REQUIRED" : "PRESS MODE");
		return;
	}

	if(!running && finished)//完成页面
	{
		OLED_Printf(1,8,OLED_6X8,"%s","STOPPED");
		OLED_Printf(1,16,OLED_6X8,"t:%u.%02u s",(unsigned)(elapsed/1000U),
		            (unsigned)((elapsed%1000U)/10U));
		return;
	}

	if(running)//运行态页面
	{
		switch(mode)
		{
			case ST_STAIGHT:OLED_Printf(1,0,OLED_6X8,"mode:default");break;
			case ST_CIRCLE:OLED_Printf(1,0,OLED_6X8,"mode:circle");break;
			case ST_SQUARE:OLED_Printf(1,0,OLED_6X8,"mode:square");break;
			case ST_OVAL:OLED_Printf(1,0,OLED_6X8,"mode:oval");break;
			case ST_STAR:OLED_Printf(1,0,OLED_6X8,"mode:star");break;
			default:break;
		}
		OLED_Printf(1,16,OLED_6X8,"PWM L:%d%% R:%d%%",left_pwm,right_pwm);
		if(lost_ms>0U)
		{
			OLED_Printf(1,24,OLED_6X8,"LOSING %u%%",(unsigned)(lost_ms*100U/LINE_LOST_TIMEOUT_MS));
		}
	}
	else//停止态界面
	{
		OLED_Printf(1,0,OLED_6X8,"SELECT MODE");
		OLED_Printf(1,8,OLED_6X8,"default");
		OLED_Printf(64,8,OLED_6X8,"circle");
		OLED_Printf(1,16,OLED_6X8,"square");
		OLED_Printf(64,16,OLED_6X8,"oval");
		OLED_Printf(1,24,OLED_6X8,"star");

		if(mode==ST_STAIGHT)OLED_ReverseArea(1,8,6*7,8);
		else if(mode==ST_CIRCLE)OLED_ReverseArea(64,8,6*6,8);
		else if(mode==ST_SQUARE)OLED_ReverseArea(1,16,6*6,8);
		else if(mode==ST_OVAL)OLED_ReverseArea(64,16,6*4,8);
		else if(mode==ST_STAR)OLED_ReverseArea(1,24,6*4,8);
	}
}

void StopAndClear(void)//停车同时清控制状态
{
	Start=0;
	Motor_Stop();
	duty_left=0;
	duty_right=0;

	circle.ErrorInt=0;  circle.Error0=0;  circle.Error1=0;  circle.Out=0;
	square.ErrorInt=0;  square.Error0=0;  square.Error1=0;  square.Out=0;
	oval.ErrorInt=0;    oval.Error0=0;    oval.Error1=0;    oval.Out=0;
	star.ErrorInt=0;    star.Error0=0;    star.Error1=0;    star.Out=0;

	line_lost_ms=0;
	line_position=0;
	DeltaSpeed=0;
}

static bool has_line(void)
{
	unsigned black=0;
	for(unsigned i=0;i<LT_SENSOR_COUNT;i++)black+=Sensor_Data[i]!=0U;
	return black!=0U && black!=LT_SENSOR_COUNT;
}

static void Run_Reset(void)//起步时重新计时
{
	run_start_tick=HAL_GetTick();
	lap_done=0;
}

void Key_Get(void)
{
	switch(Key_GetNum())
	{
		case 3://停车
			StopAndClear();
			Beep(70U);
			break;
		case 1://启动
			if(Start)
			{
				StopAndClear();
				Beep(70U);
				break;
			}
			if(Mode<ST_STAIGHT || Mode>ST_STAR || ADC1_HasError() || !sampled)break;
			if(Mode!=ST_STAIGHT && !has_line())
			{
				fault_message="LINE LOST";
				Mode=ST_FAULT;
				Beep(150U);
				break;
			}
			StopAndClear();
			Run_Reset();
			Motor_Enable();
			Beep(70U);
			Start=1;
			break;
		case 2://行驶中切模式先停车
			if(Start)StopAndClear();
			if(ADC1_HasError())break;
			lap_done=0;
			if(Mode<ST_STAR)Mode++;
			else Mode=ST_STAIGHT;
			Beep(70U);
			break;
		case KEY_DIST_CODE://运行中停车
			if(Start)
			{
				StopAndClear();
				Beep(70U);
			}
			break;
		default:
			break;
	}
}

void App_Task(void)
{
    static uint32_t last_count1;
    uint32_t control_count = count1;
    if (control_count != last_count1)
    {
        last_count1 = control_count;
		HAL_IWDG_Refresh(&hiwdg);
    }

    uint32_t now = HAL_GetTick();
    if (oled_ready && now - last_oled_tick >= DISPLAY_MS)
    {
        last_oled_tick = now;
        Display();
        OLED_Update();
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)//总计时器
{
	if(htim->Instance==TIM1)
	{
		Beep_Tick();
		LED_Breath_Tick();
		Key_Tick();

		if(ADC1_HasError())
		{
			if(Mode!=ST_FAULT)
			{
				StopAndClear();
				Beep(150U);
			}
			fault_message="ADC ERROR";
			Mode=ST_FAULT;
		}
		Key_Get();
		LT_Sensor_Tick();
		count3++;

		// 循迹环(10ms)，停车时也更新灰度和温感读数。
		if(count3>=LINE_LOOP_MS)
		{
			count3=0;
			count1++;//前台确认控制中断仍在运行后再喂狗

			if(ADC1_HasError())return;
			uint16_t temperature;
			if(!ADC1_ReadTemperature(&temperature))
			{
				StopAndClear();
				fault_message="ADC ERROR";
				Mode=ST_FAULT;
				Beep(150U);
				return;
			}
			if(!LT_Sensor_Ready())
			{
				StopAndClear();
				fault_message="GRAY ERROR";
				Mode=ST_FAULT;
				Beep(150U);
				return;
			}

			LT_Sensor_Get(Sensor_Data);//读灰度及保存上次的
			temperature_sample=temperature;
			sampled=true;

			if(Start)
			{
				uint32_t elapsed_ms=HAL_GetTick()-run_start_tick;
				if(Mode==ST_STAIGHT)//直行不依赖灰度
				{
					DeltaSpeed=0.0f;
					line_position=0;
					line_lost_ms=0;
				}
				else if(!has_line())//八路全白或全黑都无法确定线的位置
				{
					line_lost_ms+=LINE_LOOP_MS;
					
					
					fault_message="LINE LOST";
					if(line_lost_ms>=LINE_LOST_TIMEOUT_MS)
					{
						StopAndClear();
						Mode=ST_FAULT;
						Beep(150U);
						return;
					}
					apply_motor_duty(-40,40);
					return;
				}
				else
				{
					// 白底为0，黑线为1，默认 X1 到 X8 按车身从左到右。
					int16_t position=-3*Sensor_Data[0]-2*Sensor_Data[1]-Sensor_Data[2]-Sensor_Data[3]
					                 +Sensor_Data[4]+Sensor_Data[5]+2*Sensor_Data[6]+3*Sensor_Data[7];
					if(GRAY_X1_ON_RIGHT)position=-position;
					if(position>3)position=3;
					else if(position<-3)position=-3;
					line_position=position;
					square.Actual=position;
					oval.Actual=position;
					circle.Actual=position;
					star.Actual=position;

					if(line_lost_ms!=0U || elapsed_ms<=LINE_LOOP_MS)
					{
						circle.Error0=circle.Target-circle.Actual;
						square.Error0=square.Target-square.Actual;
						oval.Error0=oval.Target-oval.Actual;
						star.Error0=star.Target-star.Actual;
					}
					line_lost_ms=0;

					switch(Mode)
					{
						case ST_CIRCLE:
							pid_compute(&circle);
							DeltaSpeed=(float)circle.Out*SPEED_RAGE/circle.OutMax;
							if(elapsed_ms>=circle.loop_ms)
							{
								lap_done=1;
								StopAndClear();
								return;
							}
							break;
						case ST_SQUARE:
							pid_compute(&square);
							DeltaSpeed=(float)square.Out*SPEED_RAGE/square.OutMax;
							if(elapsed_ms>=square.loop_ms)
							{
								lap_done=1;
								StopAndClear();
								return;
							}
							break;
						case ST_OVAL:
							pid_compute(&oval);
							DeltaSpeed=(float)oval.Out*SPEED_RAGE/oval.OutMax;
							if(elapsed_ms>=oval.loop_ms)
							{
								lap_done=1;
								StopAndClear();
								return;
							}
							break;
						case ST_STAR:
							pid_compute(&star);
							DeltaSpeed=(float)star.Out*SPEED_RAGE/star.OutMax;
							if(elapsed_ms>=star.loop_ms)
							{
								lap_done=1;
								StopAndClear();
								return;
							}
							break;
						default:
							break;
					}
				}

				float base_speed=line_lost_ms ? LINE_LOST_DUTY : STANDARD_DUTY;
				float different=DeltaSpeed;
				float left_duty=base_speed-different/2.0f+LEFT_DUTY_TRIM;
				float right_duty=base_speed+different/2.0f+RIGHT_DUTY_TRIM;
				if(elapsed_ms<START_RAMP_MS)
				{
					float ramp=(float)elapsed_ms/START_RAMP_MS;
					left_duty*=ramp;
					right_duty*=ramp;
				}
				apply_motor_duty((int16_t)left_duty,(int16_t)right_duty);
			}
		}
	}
}
