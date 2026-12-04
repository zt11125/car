#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H
#include "main.h"
#include "tim.h"

void Set_LeftMotor(int16_t PWM);
void Set_RightMotor(int16_t PWM);
void Motor_Init(void);
void Motor_Enable(void);
void Motor_Stop(void);

#endif
