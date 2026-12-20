/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"

/* USER CODE BEGIN 0 */
#include <string.h>    
#define UART_RX_BUF_SIZE  256u
#define UART_RX_BUF_MASK  (UART_RX_BUF_SIZE - 1u)
//环形缓冲区
static uint8_t  s_rxBuf[UART_RX_BUF_SIZE];
static volatile uint16_t s_rxHead = 0; //写指针，用来给中断修改，接收到数据写进缓冲区
static volatile uint16_t s_rxTail = 0;//读指针给主循环修改，主循环需要数据的时候索引下标取出
//256为一圈，刚开始两者都为0 中断接收到数据rxHead + 1，主循环需要数据Tail+1,二者相等缓冲区空，相差1就是满
static uint8_t  s_rxByte;
/* USER CODE END 0 */

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 DMA Init */
    /* USART1_TX Init */
    hdma_usart1_tx.Instance = DMA2_Stream7;
    hdma_usart1_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart1_tx);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
void UART_SendBuf(const uint8_t *data,uint16_t len){
	if(data == NULL || len == 0u) return; //0u -> unsigned int
	HAL_UART_Transmit(&huart1,(uint8_t *)data,len,1000u);
}
//字符串
void UART_SendStr(const char *str){
	if(str==NULL) return;
	UART_SendBuf((const uint8_t *)str,(uint16_t)strlen(str));
}
//将字符串以HEX数据包形式发出
void UART_SendHexStr(const uint8_t *data,uint16_t len){
	static const char HEX[] = "0123456789ABCDEF";
	char out[3u * 32u + 2u];//一个字节0xAA 变成"AA " 三个字符（空格也算一个） 2u留给换行符\r\n,32表示32位分成2个16位
	uint16_t n = 0;
	for(uint16_t i = 0;i < len && n < (sizeof(out)-4u);i++){
		out[n++] = HEX[(data[i]>> 4) & 0x0Fu]; //原来的数右移四位先排高八位，和00001111做与运算
		out[n++] = HEX[(data[i]) & 0x0Fu];//低八位
		out[n++] = ' ';
	}
	out[n++] = '\r';
	out[n++] = '\n';
	UART_SendBuf((const uint8_t *)out, n); 
}

//接收
void UART_InitRx(void){
	s_rxHead = 0;
	s_rxTail = 0;
	HAL_UART_Receive_IT(&huart1,&s_rxByte,1);
	
}
uint16_t UART_RxAvailable(void)//待提取字节数
{
	return (uint16_t)((s_rxHead - s_rxTail) & UART_RX_BUF_MASK); //255 1111 1111 与运算限制大小在0-255之间
}
uint16_t UART_ReadRx(uint8_t *dst,uint16_t maxLen){
	uint16_t n = 0;
	while( n < maxLen && s_rxTail != s_rxHead){
		//相等为空
		dst[n++] = s_rxBuf[s_rxTail];//主函数取出
		s_rxTail = (uint16_t)((s_rxTail + 1u) & UART_RX_BUF_MASK);//让读数前进1位
	}
	return n;
}
void UART_FlushRx(void) //清空缓存
{
	s_rxTail = s_rxHead;
}

//HAL回调
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		uint16_t next = (uint16_t)((s_rxHead + 1u)&UART_RX_BUF_MASK);
		if (next != s_rxTail)              /* 缓冲没满才存，满了丢弃,Head和Tail相差1位就是满了 */
			{
					s_rxBuf[s_rxHead] = s_rxByte;//缓冲填充
					s_rxHead = next;
			}
			HAL_UART_Receive_IT(&huart1, &s_rxByte, 1);   /* 重新武装，必须！ */
	}
}
//防止溢出
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart1, &s_rxByte, 1);
    }
}

void UART_SendInt(int32_t v){
	char tmp[12];
	char out[12];
	
	uint8_t n = 0;
	uint8_t n_low = 0;
	if(v < 0){n_low = 1;v = -v;}
	if(v == 0){ tmp[n++] = '0'; } 
	while(v > 0){tmp[n++] = (char)('0' + (v%10));v/=10;}
	
	if(n_low){
		tmp[n++] = '-';
	}
	for(uint8_t i = 0;i<n;i++) out[i] = tmp[n-1-i];
	UART_SendBuf((const uint8_t *)out,n);
}

/* USER CODE END 1 */
