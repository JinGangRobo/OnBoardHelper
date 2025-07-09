#ifndef __CONTROL_H
#define __CONTROL_H
#include "stm32f4xx.h"

typedef enum
{
  RC_CONTROL = 1,
  SDK_RC_PROXY = 2,
  SDK_PID_BREAKING = 3,
  SDK_PID_STABLING = 4,
} ControlMode;

extern void
control_task(void);
extern void
calculate_position(void);
extern void
control_mode(void);

#endif