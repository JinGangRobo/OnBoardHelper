#ifndef __OPTICAL_FLOW_H
#define __OPTICAL_FLOW_H
#include "stm32f4xx.h"

extern void
Optical_Usart_Init(void);

typedef enum
{
  OFS_HEADER  = 0,
  OFS_DADDR   = 1,
  OFS_FUNC_ID = 2,
  OFS_OF_PACK = 3,
  OFS_AT_PACK = 4,
} OpticalFlowState;

#endif
