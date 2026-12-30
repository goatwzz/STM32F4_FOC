#ifndef MOTOR_SAFETY_H
#define MOTOR_SAFETY_H
#include "main.h"
/* Fault path: no HAL locks, FPU, interrupts or initialized control objects. */
static inline void MotorSafety_DisableBridges(void)
{
  M1_ENABLE_GPIO_Port->BSRR = (uint32_t)M1_ENABLE_Pin << 16U;
  M2_ENABLE_GPIO_Port->BSRR = (uint32_t)M2_ENABLE_Pin << 16U;
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM8->BDTR &= ~TIM_BDTR_MOE;
}
#endif
