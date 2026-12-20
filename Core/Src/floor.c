#include "stdint.h"
#include "floor.h"
#include "pid.h"

extern PID_t 													pid[MOTOR_NUM];
volatile float  											target_v[MOTOR_NUM];


/*
以轮1为例
轮辊子会和轴发生相对滑动，前进的时候速度沿辊子轴向上，记为VL，电机转动线速度记作V
质心速度为 v1x = VL*sin(45) + V  v1y = -vl*cos(45)

对整体分析，V1x = vx + wz*sqrt((H/2)**2+(L/2)**2)*sinθ(θ表示轮心与车中心连线与x轴夹角)
V2y = vy + wz**sqrt((H/2)**2+(L/2)**2)*cosθ

联立解得 V2 = vx-vy-wz*(H/2+L/2)
				 V1 = vx+vy+wz*(H/2+L/2)
				 V3 = vx+vy-wz*(H/2+L/2)
				 v4 = vx-vy+wz*(H/2+L/2)

vx = (V2 + V1 + V3 + V4)/4
vy = (-v2 + v1 + v3 - v4)/4
wz = (-v2 + v1 - v3 + v4)/2H+2L

*/
void Floor_Init(void){
	for(uint8_t i=0;i<MOTOR_NUM;i++){
		target_v[i] = 0.0f;
		pid[i].target_v = 0.0f;
	}
}

void Floor_Mix(const Floor_cmd *cmd,float w[MOTOR_NUM]){
	float vx = cmd->vx;
	float vy = cmd->vy;
	float wz = cmd->wz;
	
	if(wz>WZ_MAX)wz = WZ_MAX;
	if(wz<-WZ_MAX) wz = -WZ_MAX;

	w[ID_FL] = vx-vy-wz*(H/2+L/2);
	w[ID_FR] = vx+vy+wz*(H/2+L/2);
	w[ID_BL] = vx+vy-wz*(H/2+L/2);
	w[ID_BR] = vx-vy+wz*(H/2+L/2);
	
	
	//公共限幅，一旦某一电机过大，所有电机按比例下调
	float p = 0.0f;
	for(uint8_t i = 0;i<MOTOR_NUM;i++){
		float a = (w[i]<0.0f) ? -w[i]:w[i];
		if(a>p)p = a;
	}
	if(p > SPEED_MAX){
		float k = SPEED_MAX/p;
		for(uint8_t i = 0;i<MOTOR_NUM;i++)w[i] *= k;
	}
	
}

//解算之后下发
void Floor_Drive(const Floor_cmd *cmd)
{
	float w[MOTOR_NUM];
	Floor_Mix(cmd,w);
	for(uint8_t i=0;i<MOTOR_NUM;i++)target_v[i]=w[i];
	
	
}
//保持四个轮的加速度
void Floor_Track(uint8_t i){
//	 
	float d = target_v[i] - pid[i].target_v;
	if(d>SPEED_STEP) d = SPEED_STEP;
	if(d<-SPEED_STEP) d = -SPEED_STEP;
	pid[i].target_v += d;
	
}


void Floor_Forward(float v)   { Floor_cmd c = {  v, 0.0f, 0.0f }; Floor_Drive(&c); }
void Floor_Back(float v)      { Floor_cmd c = { -v, 0.0f, 0.0f }; Floor_Drive(&c); }
void Floor_Turnleft(float w)  { Floor_cmd c = { 0.0f, 0.0f,  w }; Floor_Drive(&c); }
void Floor_Turnright(float w) { Floor_cmd c = { 0.0f, 0.0f, -w }; Floor_Drive(&c); }
void Floor_stop(void)          { Floor_cmd c = { 0.0f, 0.0f, 0.0f }; Floor_Drive(&c); }

