#include "bsp_motor.h"
#include "Motor_config.h"

void Set_RightMotor(int16_t PWM0)//右轮用 TIM3 通道2，驱动 TB6612 B 通道
{
	if(PWM0>STRAIGHT_DUTY_MAX)PWM0=STRAIGHT_DUTY_MAX;
	else if(PWM0<-STRAIGHT_DUTY_MAX)PWM0=-STRAIGHT_DUTY_MAX;
	int32_t PWM=(int32_t)PWM0*((int32_t)__HAL_TIM_GET_AUTORELOAD(&htim3)+1)/100;//占空比转比较值
	if(RIGHT_MOTOR_REVERSED)PWM=-PWM;

	if(PWM<0)//反向
	{
		HAL_GPIO_WritePin(BIN1_GPIO_Port,BIN1_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(BIN2_GPIO_Port,BIN2_Pin,GPIO_PIN_SET);
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,(uint32_t)-PWM);
	}
	else if(PWM>0)//前进
	{
		HAL_GPIO_WritePin(BIN2_GPIO_Port,BIN2_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(BIN1_GPIO_Port,BIN1_Pin,GPIO_PIN_SET);
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,(uint32_t)PWM);
	}
	else//停车
	{
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,0);
	}
}

void Set_LeftMotor(int16_t PWM0)//左轮用 TIM3 通道1，驱动 TB6612 A 通道
{
	if(PWM0>STRAIGHT_DUTY_MAX)PWM0=STRAIGHT_DUTY_MAX;
	else if(PWM0<-STRAIGHT_DUTY_MAX)PWM0=-STRAIGHT_DUTY_MAX;
	int32_t PWM=(int32_t)PWM0*((int32_t)__HAL_TIM_GET_AUTORELOAD(&htim3)+1)/100;
	if(LEFT_MOTOR_REVERSED)PWM=-PWM;

	if(PWM<0)//反向
	{
		HAL_GPIO_WritePin(AIN1_GPIO_Port,AIN1_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(AIN2_GPIO_Port,AIN2_Pin,GPIO_PIN_SET);
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,(uint32_t)-PWM);
	}
	else if(PWM>0)//前进
	{
		HAL_GPIO_WritePin(AIN2_GPIO_Port,AIN2_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(AIN1_GPIO_Port,AIN1_Pin,GPIO_PIN_SET);
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,(uint32_t)PWM);
	}
	else//停车
	{
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
	}
}

void Motor_Init(void)
{
	Motor_Stop();
	if(HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1)!=HAL_OK ||
	   HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2)!=HAL_OK)
	{
		Error_Handler();
	}
}

void Motor_Enable(void)
{
	HAL_GPIO_WritePin(STBY_GPIO_Port,STBY_Pin,GPIO_PIN_SET);
}

void Motor_Stop(void)
{
	HAL_GPIO_WritePin(STBY_GPIO_Port,STBY_Pin,GPIO_PIN_RESET);
	Set_LeftMotor(0);
	Set_RightMotor(0);
}
