/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "floor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

//运动速度标定用 脉冲/S -> mm/s
#define CAL_SPD  1000.0f     //目标速度
#define CAL_PRINT_MS  200u   //计数打印周期
//控制用
#define CMD_LEN  8u          //一帧八字节 FF(1) + mode(1) + vx(2) + wz(2) + sign(1) + FE(1)
#define CMD_TIMEOUT  400u   //超过200ms 判定丢包停车
#define V_PER_1m      6935.0f//走1m需要的脉冲数
#define V_PER_MM      (V_PER_1m * 0.001f)
#define WZ_OPP        1.000f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
PID_t            pid[MOTOR_NUM];
volatile float   speed[MOTOR_NUM];   //实测速度
//volatile float   target[MOTOR_NUM];  //目标速度           现在为target_v由floor赋值
volatile int32_t pwm[MOTOR_NUM];		 //当前PWM
//PID参数
static const float MOTOR_a[MOTOR_NUM] = {0.611f,0.651f,0.634f,0.532f};
static const float MOTOR_b[MOTOR_NUM] = {-477.6f, -160.9f, -245.7f, -214.2f};  //死驱CCR  =  -b/a  782 247 387 403
static const float MOTOR_KP[MOTOR_NUM] = {0.49f,0.4608f,0.4731f,0.5639f};  //L / a  L = 0.3  差1脉冲/s补0.3脉冲/s
static const float MOTOR_KI[MOTOR_NUM] = {0.025f,   0.023f,   0.024f,   0.028f}; //积分，我想要让它在200ms内将差补全就 ki = kp/20




//由于TIM6计数间隔为10ms，分辨率为100，也就是说误差最小只能到100脉冲/s，为了不重头计算Ki，牺牲一点时间记录5组新的脉冲增量
//然后加起来作为N*10ms的总脉冲数

#define SPD_W 5u                                    //窗口数
static int32_t spd_buf[MOTOR_NUM][SPD_W];						//4*5*4共80个字节
static uint8_t spd_pos = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 把整数按十进制追加到 buf[pos..] 里，返回新的 pos
// 参数 buf : 目标缓冲区
// 参数 pos : 当前写入位置
// 参数 v   : 要写的整数（可负）
static uint16_t Telemetry_AppendInt(char* buf, uint16_t pos, int32_t v)
{
    char    tmp[12];                    // 临时逆序缓冲，最长 "-2147483648"
    uint8_t n   = 0;                    // tmp 里已写入的字符数
    uint8_t neg = 0;                    // 是否为负数
    if(v < 0){ neg = 1; v = -v; }       // 取绝对值，负号最后补
    if(v == 0) tmp[n++] = '0';
    while(v > 0){ tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
    if(neg) tmp[n++] = '-';
    while(n > 0) buf[pos++] = tmp[--n]; // 逆序写回（低位在后）
    return pos;
}

// 把 4 个电机的 指令目标 / 斜坡目标 / 实测 / PWM 打成一行发出去
// 格式： SPD M1=cmd/tgt/act/pwm M2=... M3=... M4=...\r\n
// 为什么拼成一行再发：UART_SendStr/UART_SendInt 每调用一次就阻塞一轮发送，
//                     一行里调用 20 多次非常亏；拼好再发只要 1 次 UART_SendBuf
static void Telemetry_Send(void)
{
    char     buf[160];                  // 一整行遥测文本（约 90 字节）
    uint16_t n = 0;                     // buf 里已写入的字符数

    buf[n++] = 'S'; buf[n++] = 'P'; buf[n++] = 'D';
    for(uint8_t i = 0; i < MOTOR_NUM; ++i){
        buf[n++] = ' ';
        buf[n++] = 'M';
        buf[n++] = (char)('1' + i);                       // M1..M4
        buf[n++] = '=';
        n = Telemetry_AppendInt(buf, n, (int32_t)target_v[i]);      //混控给的指令目标
        buf[n++] = '/';
        n = Telemetry_AppendInt(buf, n, (int32_t)pid[i].target_v);  //斜坡后的 PID 目标
        buf[n++] = '/';
        n = Telemetry_AppendInt(buf, n, (int32_t)speed[i]);         //编码器实测
        buf[n++] = '/';
			n = Telemetry_AppendInt(buf, n, pwm[i]);                    //当前 占空量
    }
    buf[n++] = '\r';
    buf[n++] = '\n';
    UART_SendBuf((const uint8_t*)buf, n);   // 一次阻塞发送，整行原子
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
	
	
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
	
	
	
  /* USER CODE BEGIN 2 */
	Motor_Init();
	Encoder_Init();
	UART_InitRx();
	Floor_Init();


//			//开环标定确定Kp起点
//			const int32_t test_ccr[] = {1300,1700,2100,2500,3000,3500,4200};
//		
//			const uint8_t N = sizeof(test_ccr) / sizeof(test_ccr[0]);
//			
//			for(uint8_t m = 0;m<MOTOR_NUM;m++){
//				UART_SendStr("M");
//				UART_SendInt(m+1);
//				for(uint8_t k = 0;k<N;k++){
//					Motor_SetPWM(m,test_ccr[k]);
//					HAL_Delay(1200);
//					
//					int32_t c1 = Encoder_GetTotal(m);
//					HAL_Delay(100);
//					int32_t c2 = Encoder_GetTotal(m);
//					
//					int32_t spd = (c2-c1) * 10; //100ms
//					UART_SendStr("CCR");
//					UART_SendInt(test_ccr[k]);
//					UART_SendStr("spd=");
//					UART_SendInt(spd);
//					UART_SendStr("\r\n");
//				
//				}
//			}
//			UART_SendStr("==done==\r\n");
//      while(1){}
		
//		if (UART_RxAvailable() > 0u)
//		{
//			uint8_t  tmp[64];
//			uint16_t n = UART_ReadRx(tmp, sizeof(tmp));
//			UART_SendBuf(tmp, n);          /* 收到什么发回什么 */
//		}
	
	
	for(uint8_t i = 0;i<MOTOR_NUM;i++){
		
		PID_Init(&pid[i],MOTOR_KP[i],MOTOR_KI[i],0.0f,(float)MOTOR_PWM_MAX,(float)MOTOR_PWM_MAX/MOTOR_KI[i]);
		target_v[i] = 0.0f;
		PID_SetTarget(&pid[i],target_v[i]);
	}
	HAL_TIM_Base_Start_IT(&htim6);//10ms闭环
	
	
	
	//UART_SendStr("PIDSTART\r\n");

	
	
//	target[0] = 0;// 目标为0
//	
//	HAL_Delay(5000);
//	Motor_StopAll();
	
//	UART_SendStr("UART OK\r\n");
//	static const uint8_t TESTPKT[] = {0xFF, 11, 12, 0xFE};
//	UART_SendBuf(TESTPKT,sizeof(TESTPKT));
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	//验证 PID static const float ki_e[] = {0.0f,500.0f,1200.0f,1800.0f,1200.0f,500.0f,0.0f};
	//uint8_t ki_e_ = 0;
	
	
	//static uint32_t t_last = 0;
	//static uint32_t t_last1 = 0;
	
	//控制
	static uint8_t step = 0;              	//mode 0停车 1保持航向 2向目标点 3标定
	static uint8_t Rxstate = 0;           	//收帧状体 0=等帧头 1-7=已收字节数
	static uint8_t cmd_state = 0;						// = 1 收到一帧完整命令
	static uint32_t  rx_t = 0;							// 最近一次收到有效帧的时刻
	static uint32_t  t_last_telem = 0;			// 上一次遥测上报的时刻(ms)，用来限速 100ms 一条
	static uint32_t  rx_byte_t = 0;          	// 最近一次收到字节的时刻，半帧超时
	static uint8_t   rx_buf[CMD_LEN] = {0}; // 组帧
	static int16_t   vx   = 0;
	static int16_t   wz   = 0;
	int cnt = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//		
//			if(HAL_GetTick()-t_last >= 2000u){
//				t_last = HAL_GetTick();
//				ki_e_ = (uint8_t)((ki_e_ + 1u)%(sizeof(ki_e)/sizeof(ki_e[0])));//环形计数器
//				for(uint8_t i = 0;i<MOTOR_NUM;i++){
//					target[i] = ki_e[ki_e_];
//					
//					if (target[i] == 0){
//						PID_Reset(&pid[i]);
//						
//						PID_SetTarget(&pid[i],0.0f); 
//						
//					}else{
//						PID_SetTarget(&pid[i],target[i]);
//					}
					//让积分清零，out也为0，直接滑行，不用刹车,刹车是指的IN1和IN2都SET，短接轮子不动
					
//					
//				}
//			}
			//解包
			if (UART_RxAvailable() > 0u)
			{
				uint8_t  tmp[64];
				uint8_t  rx_start = 0;
				
				uint16_t n = UART_ReadRx(tmp, sizeof(tmp));
				for(uint8_t i = 0;i<n;i++){
					if(Rxstate == 0u){
						
						if(tmp[i]==0xFFu){
							
							rx_buf[0] = tmp[i];
							
							Rxstate = 1u;
							rx_t = HAL_GetTick();
						}
					} 
					else{
						rx_buf[Rxstate] = tmp[i];//按位置往后存
						Rxstate ++;
						rx_byte_t = HAL_GetTick();
						if(Rxstate >= CMD_LEN){
							Rxstate = 0u;
							if(rx_buf[CMD_LEN-1u] == 0xFEu){
								step = rx_buf[1];//mode
								
								vx = (int16_t)(((uint16_t)rx_buf[2]<<8)|rx_buf[3]);//mm/s
								
								wz = (int16_t)(((uint16_t)rx_buf[4]<<8)|rx_buf[5]);//mrad/s
								
								rx_t = HAL_GetTick();
								cmd_state = 1u;
							}
							
						}
					}
				}
				
				         
			}

			//if(Rxstate != 0u&&(HAL_GetTick()-rx_byte_t)>200u){Rxstate = 0u;UART_SendStr("TIMEOUT");}
			if(step != 0u && (HAL_GetTick()-rx_t)>CMD_TIMEOUT){step = 0u;Floor_stop();}

				
			
			//控制
			if(cmd_state == 1u){
				Floor_cmd c;
				c.vy = 0.0f;
				c.vx = (float)vx * V_PER_MM ; //脉冲/mm
				c.wz = (float)wz * 0.001f * V_PER_MM * WZ_OPP;  //mrad/s -> rad/s -> 脉冲/rad
				switch(step){
					case 0:Floor_stop();        break;
					case 1:Floor_Drive(&c);     break;
					case 2:Floor_Drive(&c);     break;
					//标定给脉冲
					case 3:{
						int32_t c0[MOTOR_NUM];
						int32_t sum = 0;
						uint32_t t0;
						
						for(uint8_t k = 0u;k<MOTOR_NUM;k++) c0[k] = Encoder_GetTotal(k);
						t0 = HAL_GetTick();
						Floor_Forward(CAL_SPD);
						while(1){
							sum = 0;
							for(uint8_t k = 0u;k<MOTOR_NUM;k++) sum += Encoder_GetTotal(k)-c0[k];
							if(sum >= (int32_t)(vx*MOTOR_NUM)) break;
							if((HAL_GetTick() - t0) > 15000u){UART_SendStr("CAT TIMEOUT");break;}
							HAL_Delay(10);
						}
						Floor_stop();
						HAL_Delay(1500);
						
						sum = 0;
						UART_SendStr("CAL");
						for(uint8_t k = 0u;k<MOTOR_NUM;k++){
							int32_t d = Encoder_GetTotal(k)-c0[k];
							sum += d;
							UART_SendStr(" M"); UART_SendInt(k+1);
							UART_SendStr(":");  UART_SendInt(d);
						}
						UART_SendStr(" mean:"); UART_SendInt(sum/(int32_t)MOTOR_NUM);
						UART_SendStr(" ms:");   UART_SendInt((int32_t)(HAL_GetTick()-t0));
						UART_SendStr("\r\n");
						
						UART_FlushRx();//丢掉标定期间堆下来的旧帧，免得结束后又动
						step = 0u;
						break;
							
					}
					default: Floor_stop();      break;
				}
				cmd_state = 0u;
			}
			
			
			//发送四路电机实时脉冲速度和当前脉冲速度
			if(HAL_GetTick() - t_last_telem >= 100u){
				t_last_telem = HAL_GetTick();
				Telemetry_Send();
			}
			
			//测试编码器代码1
//			if(HAL_GetTick()-t_last1 >= 100){
//				t_last1 = HAL_GetTick();
//				for(uint8_t i = 0;i<MOTOR_NUM;i++){
//					UART_SendStr("M");
//					UART_SendInt(i+1);
//					UART_SendStr("target_v:");
//					UART_SendInt((int32_t)target_v[i]);
//					UART_SendStr(",");
//					UART_SendStr("actual_v:");
//					UART_SendInt((int32_t)speed[i]);
//					UART_SendStr(",");
//					UART_SendStr("PWM:");
//					UART_SendInt(pwm[i]);
//					UART_SendStr(i < 3u ? "," : "\r\n");
//				}
//			}
		
		
		

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim->Instance != TIM6) return;//只处理TIM6
	
	for(uint8_t i = 0;i<MOTOR_NUM;i++){
		float d = (float)Encoder_GetDelta(i);   //v = s / t 脉冲/s
		
		spd_buf[i][spd_pos] = d;
		
		int32_t sum = 0;
		for(uint8_t k = 0;k<SPD_W;k++)sum += spd_buf[i][k];
		
		speed[i] = (float)sum * 20.0;// 1/50  speed
		
		Floor_Track(i);
		
		if(pid[i].target_v == 0.0f){
			PID_Reset(&pid[i]);
			pwm[i] = 0;
			Motor_SetPWM(i, 0);             
			continue;
		}
		
		float out = PID_Calc(&pid[i],speed[i]);

		
		if(out > -100.0f && out < 100.0f) out = 0.0f;
		pwm[i] = (int32_t)out;
		
		Motor_SetPWM(i,(int32_t)out);	
	}
	spd_pos = (uint8_t)((spd_pos + 1u) % SPD_W);
}


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
