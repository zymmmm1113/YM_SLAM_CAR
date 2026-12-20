#include "encoder.h"
#include "main.h"

#define ENC_NUM 4        //编码器个数

volatile int32_t S[ENC_NUM] = {0};    //总里程表
static int32_t S_last[ENC_NUM] = {0}; //上一次的里程      （总里程 - 上一次例程） / 采样周期 = 速度

void Encoder_Init(void){
	for(uint8_t i = 0;i<ENC_NUM ;i++){
		S[i] = 0;
		S_last[i] = 0;
	}
	
}
//获取总里程
int32_t Encoder_GetTotal(uint8_t idx)
{
	if(idx >= ENC_NUM) return 0;
	int32_t v;
	__disable_irq(); //原子读取不可被中断打断
	v = S[idx];
	__enable_irq();
	return v;
}
//获取里程差
int32_t Encoder_GetDelta(uint8_t idx){
	if(idx >= ENC_NUM) return 0;
	
	int32_t now;
	__disable_irq();
	now = S[idx];
	__enable_irq();
	int32_t d = now - S_last[idx];
	
	S_last[idx] = now;
	return d;
}
//四倍频解码  1个PWM周期2个采样点，AB相共计4个采样点
//正向 A相领先B相90°，
/*
			A        B        状态码
			0        0          0
			0				 1					1
			1				 0          2
			1			   1          3
正向时 状态码在采样时状态码位 2->3->1->0依次循环
反向时 状态码为0->1->3->2

把上一次的状态和本次的状态组合起来就能够判断这一次时正转(+1)还是反转(-1)

last           now             index(索引)                          值
0(00)          0(00)         0<<2|0 = 0(左移两位按位或)              0
0(00)          1(01)         0<<2|1 = 1                              -1
0(00)          2(10)         0<<2|2 = 2                              +1
0(00)          3(11)         0<<2|3 = 3跳变                          0
1(01)          0(00)         1<<2|0 = 4 														 +1
1(01)          1(01)         1<<2|1 = 5没动                          0
1(01)          2(10)         1<<2|2 = 6                              0
...................
16种整合为数组即四倍调频解码
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){

	static const int8_t Q[16] = {
		0,-1,1,0,
		1,0,0,-1,
		-1,0,0,1,
		0,1,-1,0
	};
	static uint8_t last[ENC_NUM] = {0};
	/*a,b表示ab相状态，now表示当前的状态码，Q表示四倍调频码*/    
	#define ENC_STEP(i,port,pa,pb)  															\
		if (GPIO_Pin == pa || GPIO_Pin == pb){  										\
			uint8_t a = (HAL_GPIO_ReadPin(port,pa)==GPIO_PIN_SET);		\
			uint8_t b = (HAL_GPIO_ReadPin(port,pb)==GPIO_PIN_SET);		\
			uint8_t now = (uint8_t)((a<<1)|b);												\
			S[i] += Q[(last[i] << 2) | now];													\
			last[i] = now;																						\
			return;																										\
		}
	ENC_STEP(0,GPIOA,GPIO_PIN_1,GPIO_PIN_0);//M1
	ENC_STEP(1,GPIOA,GPIO_PIN_6,GPIO_PIN_7);//M2
	ENC_STEP(2,GPIOD,GPIO_PIN_12,GPIO_PIN_13);//M3
	ENC_STEP(3,GPIOC,GPIO_PIN_8,GPIO_PIN_9);//M4
	
}
