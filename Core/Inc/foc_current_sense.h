#ifndef FOC_CURRENT_SENSE_H
#define FOC_CURRENT_SENSE_H
#include <stdint.h>
#include "foc_config.h"

/* Argument is a PWM phase slot: M1 A/B=0/1, M2 A/B=2/3.
 * Result selects the physical ADC channel, whose own offset/sign is applied
 * before it enters Clarke/Park. Do not swap the offsets or polarity settings. */
static inline uint8_t FOC_CurrentAdcIndex(uint8_t phase_slot)
{
  if (phase_slot < 2U)
    return (uint8_t)(2U * FOC_M1_ADC_GROUP + ((phase_slot & 1U) ^ FOC_M1_CURRENT_SWAP_AB));
  if (phase_slot < 4U)
    return (uint8_t)(2U * FOC_M2_ADC_GROUP + ((phase_slot & 1U) ^ FOC_M2_CURRENT_SWAP_AB));
  return phase_slot;
}
/* ADC group index is physical; the result is the owning PWM/encoder motor. */
static inline uint8_t FOC_CurrentMotorFromAdcGroup(uint8_t group)
{
  if (group == FOC_M1_ADC_GROUP) return 1U;
  if (group == FOC_M2_ADC_GROUP) return 2U;
  return 0U;
}
#endif
