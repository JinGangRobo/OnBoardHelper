#ifndef __OPTICAL_FLOW_H
#define __OPTICAL_FLOW_H
#include "stm32f4xx.h"

extern void
Optical_Usart_Init(void);

const uint8_t OFS_HEADER  = 0;
const uint8_t OFS_DADDR   = 1;
const uint8_t OFS_FUNC_ID = 2;
const uint8_t OFS_OF_PACK = 3;
const uint8_t OFS_AT_PACK = 4;

#endif
