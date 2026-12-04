#include "bsp_encoder.h"

uint16_t Encoder_GetRightCnt(void)//右轮使用 TIM3 编码器通道
{
	return (uint16_t)__HAL_TIM_GetCounter(&htim3);
}

int16_t Encoder_GetLeftSpeed(volatile int16_t* encoder_cn)//左轮使用 EXTI 计数
{
	uint32_t mask=__get_PRIMASK();
	__disable_irq();
	int16_t Speed=*encoder_cn;//读数和清零之间关中断，避免漏计脉冲
	*encoder_cn=0;
	__set_PRIMASK(mask);
	return Speed;
}
