#include "app.h"
#include "tim.h"
#include "alg_pid.h"
#include "bsp_oled.h"
#include "bsp_key.h"
#include "LT_Sensor.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "Motor_config.h"
#include "bsp_dht11.h"
#include "bsp_led.h"
#include "UART_Transmit.h"
#include "Beep.h"
#include <stdio.h>

volatile uint16_t count1,count3;
volatile uint8_t Mode=ST_STAIGHT,Start=0;//START为0时强制进入s0，为1时取消状态位固定
float DeltaSpeed;
float Dist;//距离
volatile uint16_t encoder_cnt,encoder_last;
volatile int16_t encoder_cnt1=0;
uint16_t Sensor_Data[5];
static uint32_t last_oled_tick = 0;
static uint32_t last_uart_tick = 0;
static uint16_t line_lost_ms = 0;
char line[20] = "";

static uint32_t left_pulse  = 0;
static uint32_t right_pulse = 0;
static uint32_t pulse       = 0;

static uint32_t run_target_pulse = 0;
static uint32_t run_start_tick   = 0;
static uint32_t run_time_ms      = 0;
static uint8_t  lap_done         = 0;
static uint8_t  run_timeout      = 0;

PID_t circle=
{
	.kp=0,
	.ki=0,
	.kd=0,
	.Target=0,//轨迹环要居中
	.OutMax=100,
	.OutMin=-100
};
PID_t square=
{
	.kp=0,
	.ki=0,
	.kd=0,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t oval=
{
	.kp=0,
	.ki=0,
	.kd=0,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t star=
{
	.kp=0,
	.ki=0,
	.kd=0,
	.Target=0,
	.OutMax=100,
	.OutMin=-100

};
PID_t Leftspeed=//双环轨迹加速度再加个位置环
{
	.kp=0,
	.ki=0,
	.kd=0,
	.OutMax=100,
	.OutMin=-100
};
PID_t Rightspeed=
{
	.kp=0,
	.ki=0,
	.kd=0,
	.OutMax=100,
	.OutMin=-100
};
PID_t PosPID =
{
    .kp = 0.05,
    .ki = 0.0,
    .kd = 0.0,
    .Target = 0,
    .Actual = 0,
    .OutMax = 50,       //最大速度
    .OutMin = 0         //不可以倒车
};

void App_Init(void)//所有外接需要初始值的初始化部分
{

	LED_Init();
    DHT11_Init();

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


static void Display_Env(DHT11_Status st)//温度湿度永远显示，不用全塞display，降低耦合度
{
    if (st == DHT11_OK)
    {
        OLED_Printf(1, 48, OLED_6X8, "Temp:%.1f C", (double)DHT11_GetTemperature());
        OLED_Printf(1, 56, OLED_6X8, "RH:%.1f %%", (double)DHT11_GetHumidity());
    }
    else
    {
        OLED_Printf(1, 48, OLED_6X8, "Temp:--");
        OLED_Printf(1, 56, OLED_6X8, "RH:--");
    }
}

void Display(void)//给屏幕留的显示函数
{	

	static const char *const dht_status_text[] =
	{
		[DHT11_WAITING] = "WAIT",
		[DHT11_OK] = "OK",
		[DHT11_NO_RESPONSE] = "NO RESP",
		[DHT11_RESPONSE_TIMEOUT] = "RESP TIME",
		[DHT11_DATA_TIMEOUT] = "DATA TIME",
		[DHT11_BAD_CHECKSUM] = "CHECKSUM"
	};

	DHT11_Status dht_status = DHT11_GetStatus();

	if (Mode == ST_FAULT)
    {
        snprintf(line, sizeof(line), "LINE LOST");
    }
    else if (Start && line_lost_ms > 0)
    {
        snprintf(line, sizeof(line), "LOSITNG %d%%",(int)(line_lost_ms * 100 / 200));
    }
    else if (dht_status == DHT11_NO_RESPONSE ||dht_status == DHT11_RESPONSE_TIMEOUT ||dht_status == DHT11_DATA_TIMEOUT)
    {
        snprintf(line, sizeof(line), "DHT %s", dht_status_text[dht_status]);
    }
    else if (DHT11_IsOverTemp())
    {
        snprintf(line, sizeof(line), "OVER TEMP %dC", (int)DHT11_GetTemperature());
    }
    else
    {
        line[0] = '\0';
    }

	OLED_Clear();
	if(Mode==ST_FAULT)//故障
	{
		OLED_Printf(1,8,OLED_6X8,"error error error");
		OLED_Printf(1,16,OLED_6X8,"%-20s",line);
		OLED_Printf(1, 24, OLED_6X8, "PRESS MODE");
        Display_Env(dht_status);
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

        Display_Env(dht_status);
        return;
    }

	if (Mode == ST_FIXED)
	{
		float mm = ((float)pulse * 1000.0 / FIXED_PULSES_PER_METER);

		OLED_Printf(1,  1, OLED_6X8, "mode:fixed");
		OLED_Printf(1, 16, OLED_6X8, "d:%f/1000mm",mm);
		OLED_Printf(1, 24, OLED_6X8, "L:%.0f R:%.0f",Leftspeed.Actual, Rightspeed.Actual);
		OLED_Printf(1, 32, OLED_6X8, "%-20s", line);

		Display_Env(dht_status);
		return;
	}
	
	if(Start)
	{
		switch(Mode)			//运行态页面
		{
			case ST_STAIGHT:OLED_Printf(1,1,OLED_6X8,"mode:default");break;
			case ST_CIRCLE:OLED_Printf(1,1,OLED_6X8,"mode:circle");break;
			case ST_SQUARE:OLED_Printf(1,1,OLED_6X8,"mode:square");break;
			case ST_OVAL:OLED_Printf(1,1,OLED_6X8,"mode:oval");break;
			case ST_STAR:OLED_Printf(1,1,OLED_6X8,"mode:star");break;
			default :break;
		}

		OLED_Printf(1,8,OLED_6X8,"channel1~5: %d %d %d %d %d",Sensor_Data[0],Sensor_Data[1],Sensor_Data[2],Sensor_Data[3],Sensor_Data[4]);
		OLED_Printf(1,16,OLED_6X8,"Left Speed:%.2f ",Leftspeed.Actual);
		OLED_Printf(1,24,OLED_6X8,"Right Speed:%.2f ",Rightspeed.Actual);
		OLED_Printf(1, 32, OLED_6X8, "p:%u", pulse);
		OLED_Printf(1,40,OLED_6X8,"%-20s",line);

		Display_Env(dht_status);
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

		if (dht_status == DHT11_OK || dht_status == DHT11_BAD_CHECKSUM)
		{
			const uint8_t *raw = DHT11_GetRawData();
			OLED_Printf(1, 32, OLED_6X8, "Raw:%02X %02X %02X %02X %02X",(unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2],(unsigned)raw[3], (unsigned)raw[4]);
		}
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
			OLED_ReverseArea(1, 24, 6 * 6, 8);
		}
		else if (Mode == ST_OVAL)
		{
			OLED_ReverseArea(64, 24, 6 * 4, 8);
		}
		else if (Mode == ST_STAR)
		{
			OLED_ReverseArea(1, 24, 6 * 4, 8);
		}
		else if (Mode == ST_FIXED)
		{
			OLED_ReverseArea(64, 24, 6 * 5, 8);
		}

		Display_Env(dht_status);

	}
}

void StopAndClear(void)      //停车同时清控制状态
{
    Start=0;                      
    Set_LeftMotor(0);
    Set_RightMotor(0);

    encoder_last = Encoder_GetLeftCnt();          
    (void)Encoder_GetRightSpeed(&encoder_cnt1);  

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

void Key_Get(void)
{
	switch (Key_GetNum())
		{
		
		 case 3:			//停车
				StopAndClear();
				break;

		 case 1: 					//启动
			 if (Start == 0 && Mode != ST_FAULT)
				{
					StopAndClear();
					Run_Reset();
					Start = 1;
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
		DHT11_Update();
		LED_SetTemperature(DHT11_GetTemperature());
        Display();
        OLED_Update();
    }
	if ((uint32_t)(now - last_uart_tick) >= 1000)  //1s定时器
    {
        last_uart_tick = now;
        UART_SendTemperature();

		if (DHT11_IsOverTemp()) Beep(100); 	//超温警报
    }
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

			if(count1>=5)//5ms
			{	
				count1=0;
				
				encoder_cnt=Encoder_GetLeftCnt();//读TIM3

				int16_t leftdelta = (int16_t)(encoder_cnt-encoder_last);//左轮测速(这种后就不用__HAL_is那个方向检查)
				int16_t rightdelat = (int16_t)Encoder_GetRightSpeed(&encoder_cnt1);//右轮测速

				Leftspeed.Actual = (float)leftdelta;
				Rightspeed.Actual = (float)rightdelat;

				encoder_last=encoder_cnt;//更新基准

				left_pulse += (uint32_t)((leftdelta < 0) ? -leftdelta : leftdelta );
				right_pulse += (uint32_t)((rightdelat < 0) ? -rightdelat : rightdelat);
				pulse = (left_pulse + right_pulse ) / 2;			//获得脉冲数

				if (run_target_pulse != 0)
                {
                    if (pulse >= run_target_pulse)
                    {
                        Run_Stop();
						return ; 
                    }
                    else if ((HAL_GetTick() - run_start_tick) >= RUN_TIMEOUT_MS)
                    {
                        Run_Timeout();
						return ;
                    }
                }


				float base_speed = STANDARD_SPEED;	
				float different = DeltaSpeed;		//避免改原始值

				

				if(run_target_pulse != 0)
				{
					PosPID.Target = (float)run_target_pulse;
					PosPID.Actual = (float)pulse;
					pid_compute(&PosPID);

					base_speed = (float)PosPID.Out;//基础值改变

					if(base_speed < FIXED_MIN_SPEED)
					{
						base_speed = FIXED_MIN_SPEED;//边界控制
					}

					if(different > base_speed) different = base_speed;
					if(different < -base_speed) different = -base_speed;

				}

				Leftspeed.Target=base_speed-different/2.0;	//DeltaSpeed可以是负数，加减无所谓，已经判断转向了
				Rightspeed.Target=base_speed+different/2.0;	

				pid_compute(&Leftspeed);	//计算pid
				pid_compute(&Rightspeed);

				Set_LeftMotor(Leftspeed.Out);//差速
				Set_RightMotor(Rightspeed.Out);

				Dist=(float)(encoder_cnt+encoder_cnt0)/2;//？此为何物

			}






			/*循迹环部分*/

			if(count3>=10)//10ms
			{
				count3=0;

				LT_Sensor_Get(Sensor_Data);//读灰度

				if (Mode == ST_FIXED)//定距模式屏蔽循迹
				{
					DeltaSpeed   = 0.0;
					line_lost_ms = 0;
				}
				else if((Sensor_Data[0]||Sensor_Data[1]||Sensor_Data[2]||Sensor_Data[3]||Sensor_Data[4])==0)//脱线检查
				{
					line_lost_ms += 10;   
					if(line_lost_ms >= 200)//持续200ms才认为脱线
					{
						Start=0;
						Set_LeftMotor(0);
						Set_RightMotor(0);
						line_lost_ms=0;
						Mode=ST_FAULT;
					}
				}
				else
				{

					line_lost_ms=0;   

					square.Actual=Sensor_Data[0]*(-2)+Sensor_Data[1]*(-1)+Sensor_Data[2]*(0)+Sensor_Data[3]*(1)+Sensor_Data[4]*(2);//权重计算
					oval.Actual=Sensor_Data[0]*(-2)+Sensor_Data[1]*(-1)+Sensor_Data[2]*(0)+Sensor_Data[3]*(1)+Sensor_Data[4]*(2);
					circle.Actual=Sensor_Data[0]*(-2)+Sensor_Data[1]*(-1)+Sensor_Data[2]*(0)+Sensor_Data[3]*(1)+Sensor_Data[4]*(2);
					star.Actual=Sensor_Data[0]*(-2)+Sensor_Data[1]*(-1)+Sensor_Data[2]*(0)+Sensor_Data[3]*(1)+Sensor_Data[4]*(2);

					switch (Mode)
					{
						case ST_STAIGHT:
							DeltaSpeed=0;
							break;
						case ST_CIRCLE:pid_compute(&circle);
							DeltaSpeed=(float)(circle.Out*SPEED_RAGE/circle.OutMax);//因为最大和最小一般是相反数所以我偷懒了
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
        encoder_cnt1 += (a != b) ? 1 : -1;//A相跳变，不同为正转，相同为反转
    else
        encoder_cnt1 += (a == b) ? 1 : -1;//B相跳变，相同为正转，不同为反转
	//同时累加到计数器
}

