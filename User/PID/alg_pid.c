#include "alg_pid.h"

void pid_compute(PID_t* PID_Data)
{
	float kp=PID_Data->kp, ki=PID_Data->ki, kd=PID_Data->kd;
	PID_Data->Error1=PID_Data->Error0;//保存上次误差
	PID_Data->Error0=PID_Data->Target-PID_Data->Actual;//计算本次误差

	if(ki!=0.0f)//启用积分时才累加和限幅
	{
		PID_Data->ErrorInt+=PID_Data->Error0;
		float integral=ki*PID_Data->ErrorInt;
		float integral_limit=(float)PID_Data->OutMax;
		if(integral>integral_limit)PID_Data->ErrorInt=integral_limit/ki;
		else if(integral<-integral_limit)PID_Data->ErrorInt=-integral_limit/ki;
	}

	float Out=kp*PID_Data->Error0+ki*PID_Data->ErrorInt
	         +kd*(PID_Data->Error0-PID_Data->Error1);
	if(Out>PID_Data->OutMax)PID_Data->Out=(int)PID_Data->OutMax;//输出限幅
	else if(Out<PID_Data->OutMin)PID_Data->Out=(int)PID_Data->OutMin;
	else PID_Data->Out=(int)Out;//转成整数作为输出
}
