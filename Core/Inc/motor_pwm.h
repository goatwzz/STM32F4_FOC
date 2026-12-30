#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H
#include "main.h"

/* OCxPE is enabled by HAL_TIM_PWM_ConfigChannel. Mask update events while
 * writing the group, so a carrier boundary cannot latch one new phase and two
 * old phases. A boundary inside this short interval keeps the complete old
 * vector until the next UEV; the counter and ADC CC4 trigger keep running. */
static inline void MotorPWM_WriteCompare(TIM_HandleTypeDef *timer,
                                          uint32_t a, uint32_t b, uint32_t c)
{
  uint32_t was_disabled = timer->Instance->CR1 & TIM_CR1_UDIS;
  timer->Instance->CR1 |= TIM_CR1_UDIS;
  __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, a);
  __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_2, b);
  __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_3, c);
  if (was_disabled == 0U) timer->Instance->CR1 &= ~TIM_CR1_UDIS;
}
#endif
