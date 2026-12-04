#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H
#include "main.h"
#include "tim.h"

uint16_t Encoder_GetRightCnt(void);
int16_t Encoder_GetLeftSpeed(volatile int16_t* encoder_cn);

#endif
