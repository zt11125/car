#ifndef __BSP_KEY_H
#define __BSP_KEY_H
#include "main.h"

#define KEY_DIST_CODE 4U

uint8_t Key_GetNum(void);
uint8_t Key_GetState(void);
void Key_Tick(void);
#endif
