#include "bsp_key.h"

volatile uint8_t KeyNum;
volatile uint8_t value;
static uint16_t count=0;
static uint8_t PreState,CurState=0;

uint8_t Key_GetNum(void)//读取并清除按键事件
{
	uint32_t mask=__get_PRIMASK();
	__disable_irq();
	value=KeyNum;
	KeyNum=0;
	__set_PRIMASK(mask);
	return value;
}

uint8_t Key_GetState(void)//直接读取按键，STOP 优先
{
	if(HAL_GPIO_ReadPin(KEY_STOP_GPIO_Port,KEY_STOP_Pin)==GPIO_PIN_RESET)return 3;
	else if(HAL_GPIO_ReadPin(KEY_MODE_GPIO_Port,KEY_MODE_Pin)==GPIO_PIN_RESET)return 2;
	else if(HAL_GPIO_ReadPin(KEY_START_GPIO_Port,KEY_START_Pin)==GPIO_PIN_RESET)return 1;
	else if(HAL_GPIO_ReadPin(KEY_DIST_GPIO_Port,KEY_DIST_Pin)==GPIO_PIN_RESET)return KEY_DIST_CODE;
	else return 0;
}

void Key_Tick(void)//1ms 调用，连续稳定 20ms 才确认
{
	static uint8_t candidate;
	static uint8_t armed=0;
	uint8_t state=Key_GetState();

	if(state!=candidate)
	{
		candidate=state;
		count=1;
	}
	else if(count<20)count++;

	if(!armed)//复位后先等按键全部松开
	{
		armed=(candidate==0 && count==20);
		return;
	}

	if(count==20 && CurState!=candidate)
	{
		PreState=CurState;
		CurState=candidate;
		if(CurState==3 || PreState==0)KeyNum=CurState;//停车按下即停，所以单独拿出来
	}
}
