#include "foc_trace.h"
#include <stddef.h>
_Static_assert((FOC_TRACE_CAPACITY & (FOC_TRACE_CAPACITY - 1U)) == 0U, "Trace capacity must be a power of two");
_Static_assert(sizeof(FOC_TraceFrame) == 44U, "Unexpected trace layout");
static FOC_TraceFrame records[2][FOC_TRACE_CAPACITY];
static volatile uint16_t head[2], count[2];
static volatile uint32_t generation;
static volatile uint8_t armed;
static uint8_t stop_state;
static uint16_t sample_every = 1U, skipped[2];
void FOC_TraceArm(void)
{
  FOC_TraceArmDecimated(1U);
}
void FOC_TraceArmDecimated(uint16_t every)
{
  armed = 0U;
  head[0] = head[1] = count[0] = count[1] = 0U;
  skipped[0] = skipped[1] = 0U;
  sample_every = every ? every : 1U;
  generation++;
  stop_state = 0U;
  armed = 1U;
}
void FOC_TraceFreezeWithState(uint8_t state)
{
  if (armed) stop_state = state;
  armed = 0U;
}
void FOC_TraceFreeze(void) { FOC_TraceFreezeWithState(0U); }
void FOC_TracePush(uint8_t motor_index, const FOC_TraceFrame *frame)
{
  if (!armed || motor_index < 1U || motor_index > 2U) return;
  uint8_t i = (uint8_t)(motor_index - 1U);
  if (++skipped[i] < sample_every) return;
  skipped[i] = 0U;
  records[i][head[i]] = *frame;
  head[i] = (uint16_t)((head[i] + 1U) & (FOC_TRACE_CAPACITY - 1U));
  if (count[i] < FOC_TRACE_CAPACITY) count[i]++;
}
FOC_TraceInfo FOC_TraceGetInfo(void)
{
  FOC_TraceInfo info = {generation, {count[0], count[1]}, (uint8_t)!armed, stop_state};
  return info;
}
uint8_t FOC_TraceRead(uint8_t motor_index, uint16_t offset, FOC_TraceFrame *out)
{
  if (armed || out == NULL || motor_index < 1U || motor_index > 2U) return 0U;
  uint8_t i = (uint8_t)(motor_index - 1U);
  if (offset >= count[i]) return 0U;
  uint16_t index = (uint16_t)((head[i] + FOC_TRACE_CAPACITY - count[i] + offset) & (FOC_TRACE_CAPACITY - 1U));
  *out = records[i][index];
  return 1U;
}
