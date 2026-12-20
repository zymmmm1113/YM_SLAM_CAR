#ifndef __PID_H__
#define __PID_H__

//先确认编码器是否工作，做好四倍频频谱，然后开环标定KP，标定好之后计算Ki

typedef struct{
	float kp,ki,kd;									 //比例积分微分  
	/*
	//kp:误差每1脉冲/s,输出kp个CCR  out = kp * err,
	
	但是p控制最终只会停在一个能够维持的速度,就比如说满速（100%占空比）为5000脉冲/s ，kp = 0.84
	我的目标是1500，需要30%的占空比（1500/5000）=1260ccr，但是如果要达到，err = 1260/0.84 = 1500，当前速度就是0（err = target - actual）
	kp = (ARR+1) / SPEED_MAX,SPEED_MAX表示在CCR = ARR+1时，占空比最大时，读取到的脉冲数
	将kp调大，这种静态误差会减小，但是永远不可能到0
	
	这个公式象征着速度差1脉冲/s就补1脉冲/s，如果电机无延迟，那确实可以，但是我添加到滑动窗口又5拍的延迟，就会导致控制量延后
	所以需要将增益 L = kp * a 调整一下 

	经验设置 L=0.3 KP = 0.3 / a  p向只是设定一个初值作为阻尼，真正决定PID快慢的是i项
	
	
	*/
	/*
	ki:  kp最终会稳定在一定值，我想要actual到达target就需要用积分拉大占空比，
	当误差恒为e时，每秒积分需要增加 100*ki*e(TIM6采样为10ms) CCR
	
	利用标定直线spd = a*CCR + b
	Δspd = a * ΔCCR => ΔCCR = Δspd/a
	联立  
	T = ΔCCR / (100 * ki * e) = (Δspd/a)/(100 * ki * e)
	ki = 1/(100*a*T)  T表示我规定多少时间让静差消掉
	
	*/
	float target_v;                    //目标速度
	float actual_v;										 //实测速度
	float err,err_last;					       //本次，上次误差
	float sum;												 //积分累加
	float out;												 //输出
	float out_max;										 //输出限幅
	float sum_max;										 //积分限幅
}PID_t;

void PID_Init(PID_t *P,float kp,float ki,float kd,float out_max,float sum_max);

void PID_SetTarget(PID_t *P,float target_v);

float PID_Calc(PID_t *p,float actual_v);

void PID_Reset(PID_t *p);
/*
最小二乘拟合spd = a*CCR + b

a = (n·Σxy − Σx·Σy)  / (n·Σx² − (Σx)²)
b = (Σy − a·Σx) / n

M1CCR1300spd=600
CCR1700spd=880
CCR2100spd=1160
CCR2500spd=1450
CCR3000spd=1790
CCR3500spd=2120
CCR4200spd=2620
M2CCR1300spd=740
CCR1700spd=1000
CCR2100spd=1260
CCR2500spd=1520
CCR3000spd=1860
CCR3500spd=2180
CCR4200spd=2650
M3CCR1300spd=600
CCR1700spd=860
CCR2100spd=1080
CCR2500spd=1340
CCR3000spd=1650
CCR3500spd=1960
CCR4200spd=2390
M4CCR1300spd=620
CCR1700spd=850
CCR2100spd=1100
CCR2500spd=1330
CCR3000spd=1620
CCR3500spd=1920
CCR4200spd=2370  
*/
#endif
