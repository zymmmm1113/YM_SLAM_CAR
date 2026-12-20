#ifndef __FLOOR_H__
#define __FLOOR_H__

#include "motor.h"
//底盘运动学

#define ID_FL          1u          //左前轮
#define ID_FR          0u          //右前
#define ID_BL          2u          //左后
#define ID_BR          3u          //右后

#define SPEED_MAX      2000.0f     //脉冲速度上限
#define SPEED_STEP     40.0f       //脉冲加速度上限
#define WZ_MAX         1200.0f     //自转上限

#define H              161.2452f    //前后轮中心距
#define L              210.f        //左右轮中心距

extern volatile float  								target_v[MOTOR_NUM];

typedef struct
{
	float vx;												 //前进为正		
	float vy;                        //向左为正
	float wz;											 //逆时针为正  俯视
} Floor_cmd;






void Floor_Init(void);
void Floor_Mix(const Floor_cmd *cmd,float w[MOTOR_NUM]);
void Floor_Drive(const Floor_cmd *cmd);
void Floor_Track(uint8_t i);

void Floor_Forward(float v);
void Floor_Back(float v);
void Floor_Turnleft(float v);
void Floor_Turnright(float v);
void Floor_stop(void);


#endif
