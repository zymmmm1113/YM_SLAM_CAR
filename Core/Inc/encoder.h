#ifndef __ENCODER_H__
#define __ENCODER_H__

#include <stdint.h>

void Encoder_Init(void);
//取某一路上次调用以来的计数差
int32_t Encoder_GetDelta(uint8_t idx);
//取莫一路的累计总计数
int32_t Encoder_GetTotal(uint8_t idx);

#endif
