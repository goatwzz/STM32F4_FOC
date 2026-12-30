#ifndef MOTOR_ENABLE_H
#define MOTOR_ENABLE_H
#include "main.h"
#include "foc_config.h"

/* CubeMX names identify physical nets, not their verified PWM ownership.
 * Keep physical indexes stable for diagnostics: 0=PD15, 1=PC4. */
static inline GPIO_TypeDef *MotorEnable_PhysicalPort(uint8_t index)
{
  return index == 0U ? M1_ENABLE_GPIO_Port : M2_ENABLE_GPIO_Port;
}
static inline uint16_t MotorEnable_PhysicalPin(uint8_t index)
{
  return index == 0U ? M1_ENABLE_Pin : M2_ENABLE_Pin;
}
static inline uint8_t MotorEnable_IndexForMotor(uint8_t motor)
{
  return motor == 1U ? FOC_M1_ENABLE_INDEX : FOC_M2_ENABLE_INDEX;
}
static inline GPIO_TypeDef *MotorEnable_PortForMotor(uint8_t motor)
{
  return MotorEnable_PhysicalPort(MotorEnable_IndexForMotor(motor));
}
static inline uint16_t MotorEnable_PinForMotor(uint8_t motor)
{
  return MotorEnable_PhysicalPin(MotorEnable_IndexForMotor(motor));
}
#endif
