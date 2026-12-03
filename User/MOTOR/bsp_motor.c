#include "bsp_motor.h"

// 通道 1 驱动左轮，通道 2 驱动右轮。
void Set_LeftMotor(int16_t PWM0)
{
	int16_t PWM=PWM0*36;//占空比转具体值

	if(PWM<0)//反向
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, -PWM);
		HAL_GPIO_WritePin(AIN2_GPIO_Port,AIN2_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(AIN1_GPIO_Port,AIN1_Pin, GPIO_PIN_RESET);
	}
	else if(PWM>0)//前进
	{	
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, PWM);
		HAL_GPIO_WritePin(AIN1_GPIO_Port,AIN1_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(AIN2_GPIO_Port,AIN2_Pin, GPIO_PIN_RESET);
	}
	else//停车
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
	}

}

void Set_RightMotor(int16_t PWM0)
{
	int16_t PWM=PWM0*36;
	if(PWM<0)//反向
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, -PWM);
		HAL_GPIO_WritePin(BIN2_GPIO_Port,BIN2_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(BIN1_GPIO_Port,BIN1_Pin, GPIO_PIN_RESET);
	}
	else if(PWM>0)//前进
	{	
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, PWM);
		HAL_GPIO_WritePin(BIN1_GPIO_Port,BIN1_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(BIN2_GPIO_Port,BIN2_Pin, GPIO_PIN_RESET);
	}
	else
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
	}
}
