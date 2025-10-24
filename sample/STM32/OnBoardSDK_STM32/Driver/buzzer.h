#ifndef __BUZZER_H
#define __BUZZER_H
#include "stm32f4xx.h"

extern void
Buzzer_Init(uint16_t arr, uint16_t psc);
extern void
Servo_Init(uint16_t arr, uint16_t psc);
extern void
servo_off(void);
extern void
set_servo_speed(float speed);
extern void
buzzer_on(uint16_t psc, uint16_t pwm);
extern void
buzzer_off(void);
extern void
buzzer_note(double   note,
            float    volume,
            uint16_t duration_ms,
            uint16_t after_delay_ms);

#endif
