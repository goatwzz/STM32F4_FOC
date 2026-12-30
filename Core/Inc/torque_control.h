#ifndef TORQUE_CONTROL_H
#define TORQUE_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  TORQUE_CONTROL_IDLE = 0,
  TORQUE_CONTROL_ALIGNING,
  TORQUE_CONTROL_RUNNING,
  TORQUE_CONTROL_FAULT_OVERCURRENT,
  TORQUE_CONTROL_FAULT_ENCODER,
  TORQUE_CONTROL_FAULT_OVERSPEED,
  TORQUE_CONTROL_FAULT_TIMEOUT,
  TORQUE_CONTROL_FAULT_ADC,
  TORQUE_CONTROL_FAULT_ALIGNMENT,
  TORQUE_CONTROL_FAULT_SCHEDULER,
  TORQUE_CONTROL_FAULT_CURRENT_SENSE,
  TORQUE_CONTROL_FAULT_CURRENT_TRACKING,
  TORQUE_CONTROL_FAULT_MOTOR_MAP,
  TORQUE_CONTROL_FAULT_THERMAL,
  TORQUE_CONTROL_FAULT_BUS_VOLTAGE
} TorqueControl_State_t;

typedef enum
{
  TORQUE_CONTROL_MODE_DIRECT = 0,
  TORQUE_CONTROL_MODE_SPEED,
  TORQUE_CONTROL_MODE_POSITION,
  TORQUE_CONTROL_MODE_OPENLOOP, /* reported while legacy open-loop owns PWM */
  TORQUE_CONTROL_MODE_LINK,
  TORQUE_CONTROL_MODE_KNOB
} TorqueControl_Mode_t;

typedef enum
{
  TORQUE_ALIGN_SENSE_PENDING = 0,
  TORQUE_ALIGN_SENSE_OK,
  TORQUE_ALIGN_SENSE_LOW,
  TORQUE_ALIGN_SENSE_POLARITY,
  TORQUE_ALIGN_SENSE_PHASE,
  TORQUE_ALIGN_SENSE_SAMPLES
} TorqueControl_AlignSense_t;

typedef struct
{
  uint8_t failed_motor; /* 1/2; zero if neither current check failed */
  uint8_t travel_failed_motor;
  uint8_t reason[2];
  int16_t ia_ma[2], ib_ma[2], id_ma[2], iq_ma[2];
  int16_t travel_counts[2];
  uint32_t samples[2];
  int16_t expected_counts[2];
  int32_t effective_poles_milli[2]; /* measured electrical/mechanical ratio, not auto configuration */
} TorqueControl_AlignDiagnostic_t;

typedef struct
{
  uint8_t checked_mask, failed_pwm;
  int16_t norm_ma[2][2]; /* [single PWM test][logical current feedback] */
  uint32_t samples[2][2];
} TorqueControl_OwnerDiagnostic_t;
void TorqueControl_GetOwnerDiagnostic(TorqueControl_OwnerDiagnostic_t *out);

typedef struct
{
  uint8_t pwm, enable_mask, enable_readback;
  int16_t norm_ma[2], physical_ma[4];
  uint32_t samples[2];
  uint16_t compare[3];
  uint32_t cr1, ccer, bdtr;
} TorqueControl_RouteRecord_t;
uint8_t TorqueControl_GetRouteMask(void);
uint8_t TorqueControl_GetRouteRecord(uint8_t row, TorqueControl_RouteRecord_t *out);

typedef struct
{
  int32_t requested_rpm_milli, command_rpm_milli[2], velocity_rpm_milli[2];
  int16_t request_ma[2], target_ma[2], integral_ma[2];
  uint16_t encoder_update_us[2];
} TorqueControl_SpeedDiagnostic_t;
void TorqueControl_GetSpeedDiagnostic(TorqueControl_SpeedDiagnostic_t *out);

/* Latched until a new start. Calling Stop preserves evidence of a failure. */
void TorqueControl_GetAlignDiagnostic(TorqueControl_AlignDiagnostic_t *out);

void TorqueControl_Init(void);
void TorqueControl_SetGains(const uint8_t *percent);
float TorqueControl_SpeedKp(void);
float TorqueControl_AxisSpeedKp(uint8_t axis);
float TorqueControl_SpeedKi(void);
/* Electrical zero/direction cache is RAM-only and survives normal stops.
 * Power-up, explicit recalibration and a control fault require full alignment. */
uint8_t TorqueControl_HasCalibration(void);
uint8_t TorqueControl_ForgetCalibration(void);
uint8_t TorqueControl_ClearFault(void);
uint8_t TorqueControl_RecoveryReady(void);
uint8_t TorqueControl_StopAxis(void);
unsigned TorqueControl_PeakRpm(unsigned index);
unsigned TorqueControl_PeakMs(unsigned index);

uint8_t TorqueControl_AcquisitionReady(void);
uint8_t TorqueControl_LastStartReusedCalibration(void);
uint32_t TorqueControl_CalibrationGeneration(void);
/* Positive speed/position/current means increasing encoder raw angle.
 * Position is multi-turn, relative to this start (or end of first alignment). */
uint8_t TorqueControl_StartPosition(uint16_t raw1, uint16_t raw2, float radians);
void TorqueControl_SetSpeedRpm(int16_t rpm);
void TorqueControl_SetPosition(float radians);
float TorqueControl_GetPosition(uint8_t motor_index);
float TorqueControl_GetVelocity(uint8_t motor_index);
int16_t TorqueControl_GetId(uint8_t motor_index);
uint8_t TorqueControl_PositionSettled(void);
void TorqueControl_SetAcquisitionReady(uint8_t ready);
void TorqueControl_UpdateBusAndTemp(uint16_t bus_mv, int16_t ntc1_deci_c, int16_t ntc2_deci_c);
uint16_t TorqueControl_GetBusMv(void);
int16_t TorqueControl_GetNtcDeciC(uint8_t channel);
uint8_t TorqueControl_CanOpenLoop(void);
void TorqueControl_Tick1ms(void);
float TorqueControl_ExpectedSampleHz(void);
void TorqueControl_CheckAdcDeadline(uint32_t cycles);
extern volatile uint32_t foc_current_samples[2];
extern volatile uint32_t foc_current_max_cycles;
extern volatile uint32_t foc_adc_irq_max_cycles;
extern volatile uint32_t foc_encoder_max_gap_ms;
extern volatile int8_t foc_encoder_direction[2];
uint8_t TorqueControl_Start(uint16_t encoder1_raw, uint16_t encoder2_raw);
uint8_t TorqueControl_StartLiveCurrent(uint16_t raw1, uint16_t raw2);
uint8_t TorqueControl_StartLink(uint16_t a, uint16_t b, uint8_t leader, int16_t signed_limit_ma);
uint8_t TorqueControl_StartKnob(uint16_t a, uint16_t b);
uint8_t TorqueControl_Gear(void);
void TorqueControl_SetGear(int gear);
enum { KNOB_TEETH=10, KNOB_SPRING, KNOB_FREE, KNOB_GLIDE, KNOB_HOME=19,
       KNOB_DAMPED=100, KNOB_DAMPED_MAX=200 };
uint8_t TorqueControl_KnobValid(int code);
void TorqueControl_KnobSelect(int code);
void TorqueControl_AbsoluteHome(uint16_t first, uint16_t second);
int TorqueControl_KnobCode(void);
float TorqueControl_KnobOrigin(unsigned axis);
uint8_t TorqueControl_StartPulse(uint16_t raw1, uint16_t raw2, uint8_t brief);
uint8_t TorqueControl_StartSpeed(uint16_t encoder1_raw, uint16_t encoder2_raw,
                                 int16_t target_rpm);
void TorqueControl_Stop(void);
void TorqueControl_Process(uint32_t now, uint16_t encoder1_raw,
                           uint16_t encoder2_raw, uint8_t encoder_valid_mask,
                           int16_t rpm1, int16_t rpm2);
void TorqueControl_CurrentSample(uint8_t motor_index, int16_t ia_ma,
                                 int16_t ib_ma);
void TorqueControl_AdjustTarget(int16_t delta_ma);
void TorqueControl_SetTarget(int16_t target_ma);
int16_t TorqueControl_GetTarget(void);
int16_t TorqueControl_GetEffectiveTarget(uint8_t motor_index);
int16_t TorqueControl_GetIq(uint8_t motor_index);
TorqueControl_State_t TorqueControl_GetState(void);
TorqueControl_Mode_t TorqueControl_GetMode(void);
uint8_t TorqueControl_IsActive(void);

#ifdef __cplusplus
}
#endif

#endif /* TORQUE_CONTROL_H */
