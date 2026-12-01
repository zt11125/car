#include "alg_pid.h"

static float Out;

void pid_compute(PID_t* PID_Data)
{
	float kp=PID_Data->kp, ki=PID_Data->ki, kd=PID_Data->kd;	//取系数

	PID_Data->Error1=PID_Data->Error0;							//更新误差
	
	PID_Data->Error0=PID_Data->Target-PID_Data->Actual;			//记录本次误差
	
	PID_Data->ErrorInt+=PID_Data->Error0;						//误差累积
	


	if(ki*PID_Data->ErrorInt>15)//积分限幅

		PID_Data->ErrorInt=15.0f/ki;
	
		else if(ki*PID_Data->ErrorInt<-15)						

			PID_Data->ErrorInt=-15.0f/ki;
	


	Out=(kp*PID_Data->Error0+ki*PID_Data->ErrorInt+kd*(PID_Data->Error0-PID_Data->Error1)); //pid计算到out
	
	if(Out>PID_Data->OutMax)			//输出限幅

		PID_Data->Out = (int)PID_Data->OutMax;
	
		else if(Out<PID_Data->OutMin)

			PID_Data->Out=(int)PID_Data->OutMin;
		
		else PID_Data->Out=(int)Out;			//转整形

}
