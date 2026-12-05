#ifndef __ALG_PID_H
#define __ALG_PID_H
#include "main.h"

typedef struct
{
	float Target;       //目标值
	float Actual;		//实际值
	float kp;           //比例系数
	float ki;			//积分系数
	float kd;			//微分系数
	float Error0;		//本次误差
	float Error1;		//上次误差
	float ErrorInt;		//误差累积
	int16_t OutMax;		//输出上限
	int16_t OutMin;		//输出下限
	int16_t Out;		//实际输出
	uint32_t loop_ms;
}PID_t;

void pid_compute(PID_t* PID_Data);

#endif
