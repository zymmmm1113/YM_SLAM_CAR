#include "motor.h"
#include "tim.h"
#include "main.h"

void Motor_Init(void)
{
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);//M4          
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);//M2
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);//M3
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);//M2
	
	Motor_StopAll();
}

void Motor_StopAll(void)
{
	for(uint8_t i=0;i<MOTOR_NUM;i++)Motor_SetPWM(i,0);
}

static const int8_t s_dir[MOTOR_NUM] = {
	MOTOR_DIR_M1, MOTOR_DIR_M2, MOTOR_DIR_M3, MOTOR_DIR_M4
};

void Motor_SetPWM(uint8_t idx,int32_t out){
	uint32_t ccr;
	uint8_t in1,in2;
	out *= s_dir[idx];
	if(out > MOTOR_PWM_MAX) out = MOTOR_PWM_MAX;
	if(out < -MOTOR_PWM_MAX) out = -MOTOR_PWM_MAX;
	
	if(out > 0) {in1 = 1;in2 = 0;ccr = out;}//正转
	else if(out < 0) {in1 = 0;in2 = 1;ccr = -out;}//反转
	else{in1 = 0,in2 = 0;ccr = 0;}
	
	
	switch(idx){
		case MOTOR_M1:
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,in1?GPIO_PIN_SET:GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,in2?GPIO_PIN_SET:GPIO_PIN_RESET);
			__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,ccr);
			break;
		case MOTOR_M2:
			HAL_GPIO_WritePin(GPIOE,GPIO_PIN_8,in1?GPIO_PIN_SET:GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOE,GPIO_PIN_9,in2?GPIO_PIN_SET:GPIO_PIN_RESET);
			__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_4 ,ccr);
			break;
		case MOTOR_M3:
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,in1?GPIO_PIN_SET:GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,in2?GPIO_PIN_SET:GPIO_PIN_RESET);
			__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3 ,ccr);
			break;
		case MOTOR_M4:
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,in1?GPIO_PIN_SET:GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,in2?GPIO_PIN_SET:GPIO_PIN_RESET);
			__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4 ,ccr);
			break;
	}
}

