#include "buzzer.h"
#include "timer.h"

void
Servo_Init(uint16_t arr, uint16_t psc)
{
  GPIO_InitTypeDef        GPIO_InitStructure;
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
  TIM_OCInitTypeDef       TIM_OCInitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOI, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

  GPIO_PinAFConfig(GPIOI, GPIO_PinSource7, GPIO_AF_TIM8);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_7;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
  GPIO_Init(GPIOI, &GPIO_InitStructure);

  RCC_APB2PeriphResetCmd(RCC_APB2Periph_TIM8, ENABLE);
  RCC_APB2PeriphResetCmd(RCC_APB2Periph_TIM8, DISABLE);

  TIM_TimeBaseInitStructure.TIM_Period        = arr - 1;
  TIM_TimeBaseInitStructure.TIM_Prescaler     = psc - 1;
  TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
  TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseInit(TIM8, &TIM_TimeBaseInitStructure);

  TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
  TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
  TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
  TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
  TIM_OCInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_Low;
  TIM_OCInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Set;
  TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCIdleState_Reset;
  TIM_OCInitStructure.TIM_Pulse        = 0;
  TIM_OC3Init(TIM8, &TIM_OCInitStructure);

  TIM_OC3PreloadConfig(TIM8, TIM_OCPreload_Enable);
  TIM_ARRPreloadConfig(TIM8, ENABLE);
  TIM_CtrlPWMOutputs(TIM8, ENABLE);
  TIM_Cmd(TIM8, ENABLE);

  servo_off();
}

void
Buzzer_Init(uint16_t arr, uint16_t psc)
{
  GPIO_InitTypeDef        GPIO_InitStructure;
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
  TIM_OCInitTypeDef       TIM_OCInitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

  GPIO_PinAFConfig(GPIOD, GPIO_PinSource14, GPIO_AF_TIM4);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_14;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
  GPIO_Init(GPIOD, &GPIO_InitStructure);

  RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, ENABLE);
  RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, DISABLE);

  TIM_TimeBaseInitStructure.TIM_Period        = arr - 1;
  TIM_TimeBaseInitStructure.TIM_Prescaler     = psc - 1;
  TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
  TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

  TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
  TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
  TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
  TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
  TIM_OCInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_Low;
  TIM_OCInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Set;
  TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCIdleState_Reset;
  TIM_OCInitStructure.TIM_Pulse        = 0;
  TIM_OC3Init(TIM4, &TIM_OCInitStructure);

  TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
  TIM_ARRPreloadConfig(TIM4, ENABLE);
  TIM_CtrlPWMOutputs(TIM4, ENABLE);
  TIM_Cmd(TIM4, ENABLE);

  buzzer_off();
}

void
buzzer_on(uint16_t psc, uint16_t pwm)
{
  TIM4->PSC = psc;
  TIM_SetCompare3(TIM4, pwm);
}

void
buzzer_off(void)
{
  TIM_SetCompare3(TIM4, 0);
}

void
servo_on(uint16_t psc, uint16_t pwm)
{
  TIM8->PSC = psc;
  TIM_SetCompare3(TIM8, pwm);
  // 确保TIM8的PWM输出使能（高级定时器需要）
  TIM_CtrlPWMOutputs(TIM8, ENABLE);
}

void
servo_off(void)
{
  TIM_SetCompare3(TIM8, 0);
}

void
set_servo_speed(float speed)
{
  // 限制速度范围在-100到100之间
  if (speed < -100.0f)
  {
    speed = -100.0f;
  }
  else if (speed > 100.0f)
  {
    speed = 100.0f;
  }

  uint16_t ccr_value;
  if (speed == 0.0f)
  {
    ccr_value = 1500; // 停止
  }
  else if (speed > 0.0f)
  {
    // 正向旋转：1500-2000
    ccr_value = (uint16_t)(1500 + (speed / 100.0f) * 500);
  }
  else
  {
    // 反向旋转：1500-1000
    ccr_value = (uint16_t)(1500 + (speed / 100.0f) * 500);
  }

  // 设置PWM占空比
  TIM_SetCompare3(TIM8, ccr_value);
}

void
buzzer_note(double   note,
            float    volume,
            uint16_t duration_ms,
            uint16_t after_delay_ms)
{
  if (volume > 1.0f)
  {
    volume = 1.0f;
  }
  else if (volume < 0.0f)
  {
    volume = 0.0f;
  }
  // 禁用定时器
  // __HAL_TIM_DISABLE(&htim4);
  TIM_Cmd(TIM4, DISABLE);

  // 重置定时器计数器
  // htim4.Instance->CNT = 0;
  TIM_SetCounter(TIM4, 0);

  // 设置自动重装载寄存器（ARR），以控制PWM信号的频率
  // htim4.Instance->ARR = (8 * 21000 / note - 1) * 1u;
  // htim4.Instance->ARR = (5 * 100000 / note - 1) * 1u;
  TIM_SetAutoreload(TIM4, (8 * 21000 / note - 1) * 1u);

  // 设置比较寄存器（CCR3），以控制PWM信号的占空比
  // htim4.Instance->CCR3 = (8 * 10500 / note - 1) * volume * 1u;
  TIM_SetCompare3(TIM4, (8 * 10500 / note - 1) * volume * 1u);

  // 重新启用定时器
  // __HAL_TIM_ENABLE(&htim4);
  TIM_Cmd(TIM4, ENABLE);

  // 启动PWM信号
  // HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  TIM_CtrlPWMOutputs(TIM4, ENABLE);

  if (duration_ms == 0)
  {
    return;
  }

  delay_nms(duration_ms); // 延时指定的持续时间

  buzzer_off();

  delay_nms(after_delay_ms);
}
