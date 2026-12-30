#ifndef FOC_TRACE_H
#define FOC_TRACE_H
#include <stdint.h>
#define FOC_TRACE_CAPACITY 512U
#define FOC_TRACE_OUTER_FLAG 0x8000U
typedef union
{
  struct { uint16_t compare[3], reserved; } pwm;
  struct
  {
    int16_t velocity_mrad_s, command_mrad_s, request_ma;
    uint16_t encoder_us_flags;
  } outer;
} FOC_TracePayload;
typedef struct
{
  uint32_t cycle;
  float ia, ib, id, iq, iq_target, vd, vq, angle;
  FOC_TracePayload payload;
} FOC_TraceFrame;
typedef struct
{
  uint32_t generation;
  uint16_t count[2];
  uint8_t frozen;
  uint8_t stop_state;
} FOC_TraceInfo;
void FOC_TraceArm(void);
void FOC_TraceArmDecimated(uint16_t every);
void FOC_TraceFreeze(void);
void FOC_TraceFreezeWithState(uint8_t state);
void FOC_TracePush(uint8_t motor_index, const FOC_TraceFrame *frame);
FOC_TraceInfo FOC_TraceGetInfo(void);
uint8_t FOC_TraceRead(uint8_t motor_index, uint16_t offset, FOC_TraceFrame *out);
#endif
