#include "LT_Sensor.h"
#include "Motor_config.h"

static uint32_t pin_state;//X1～X8 的电平依次放在 bit0～bit7
static uint8_t channel;

static void select_channel(uint8_t channel)
{
	HAL_GPIO_WritePin(GRAY1_GPIO_Port,GRAY1_Pin,(channel&1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GRAY2_GPIO_Port,GRAY2_Pin,(channel&2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GRAY3_GPIO_Port,GRAY3_Pin,(channel&4U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void LT_Sensor_Get(uint16_t Data[])
{
	uint32_t pin=GRAY_DEFAULT_BLACK_HIGH ? pin_state : (pin_state^UINT8_MAX);//统一为白底0、黑线1
	for(unsigned i=0;i<LT_SENSOR_COUNT;i++)
	{
//		last_Data[i]=Data[i];
		Data[i]=(uint16_t)((pin>>i)&1U);//依次取出 X1～X8
		
	}
//	if(Data[0]&Data[1]&Data[2]&Data[3]&Data[4]&Data[5]&Data[6]&Data[7]==1)
//	{
//		for(int i =0;i<LT_SENSOR_COUNT;i++)
//		{
//			Data[i]=last_Data[i];
//		}
//	}
	channel=0;
	select_channel(channel);
}

// GPIO 初始化先选 X1。每个地址在下一次 1ms 中断读取。
void LT_Sensor_Tick(void)
{
	if(channel<LT_SENSOR_COUNT)
	{
		uint32_t mask=1UL<<channel;
		if(HAL_GPIO_ReadPin(GRAY4_GPIO_Port,GRAY4_Pin)==GPIO_PIN_SET)pin_state|=mask;
		else pin_state&=~mask;
		channel++;
		if(channel<LT_SENSOR_COUNT)select_channel(channel);
	}
}

bool LT_Sensor_Ready(void)
{
	return channel==LT_SENSOR_COUNT;
}
