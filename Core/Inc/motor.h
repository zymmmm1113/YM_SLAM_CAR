#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <stdint.h>

#define MOTOR_M1             0u
#define MOTOR_M2             1u
#define MOTOR_M3             2u
#define MOTOR_M4             3u
#define MOTOR_NUM            4u
#define MOTOR_DIR_M1    (+1)
#define MOTOR_DIR_M2    (-1)
#define MOTOR_DIR_M3    (-1)     
#define MOTOR_DIR_M4    (+1) 
#define MOTOR_PWM_MAX        4200           //ARR + 1

void Motor_Init(void);
void Motor_SetPWM(uint8_t idx,int32_t out);
void Motor_StopAll(void);

#endif

