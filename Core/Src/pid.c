#include "pid.h"
void PID_Init(PID_t *p,float kp,float ki,float kd,float out_max,float sum_max){
	p->kp = kp;p->ki = ki;p->kd = kd;
	p->target_v = 0;p->actual_v = 0;
	p->err =0;p->err_last = 0;
	p->sum = 0;p->out = 0;
	p->out_max = out_max;
	p->sum_max = sum_max;
}
void PID_SetTarget(PID_t *p,float target_v){p->target_v = target_v;}

void PID_Reset(PID_t* p){
	p->err = 0;p->err_last = 0;
	p->sum = 0;p->out = 0;
}

float PID_Calc(PID_t *p,float actual_v)
{
	p->actual_v = actual_v;
	p->err = p->target_v - actual_v;//e(t)
	//积分累加 
	p->sum += p->err;
	if(p->sum > p->sum_max) p->sum = p->sum_max;
	if (p->sum < -p->sum_max) p->sum = -p->sum_max;
	//微分 差分
	float d = p->err - p->err_last;
	p->err_last = p->err;
	//位置PID
	p->out = p->kp * p->err + p->ki * p->sum + p->kd*d;
	
	//限幅
	if(p->out > p->out_max){
		p->out = p->out_max;
		if(p->err > 0.0f) p->sum -= p->err;
	}
	if(p->out < -p->out_max){
		p->out = -p->out_max;
		if(p->err<0.0f) p->sum -= p->err;
	}
	
	return p->out;
		
}