#include <stdlib.h>
#include "torque_control.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_haptics.h"
#include "open_loop_motor.h"
#include "motor_pwm.h"
#include "motor_enable.h"
#include "foc_trace.h"
#include "foc_current_sense.h"
#include <math.h>
#include <string.h>

extern TIM_HandleTypeDef htim1, htim8;
/* Narrow-band feedback at measured mechanical orders. Each complex
 * resonator accumulates only the repeating part of the speed error. */
static const uint8_t orders[]={2,7,8,12,14,16,24,26,28,36};
#define ORDER_COUNT (sizeof(orders)/sizeof(orders[0]))
typedef struct {
  float re, im, c, s, gain_re, gain_im;
} Resonator;
typedef struct {
  Resonator bands[ORDER_COUNT];
  unsigned count;
  float target;
} Ripple;
typedef struct
{
  TIM_HandleTypeDef *timer;
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin, last_raw;
  uint8_t poles;
  int8_t direction;
  float counts, sweep_start, zero;
  float velocity, position, speed_command, iq_command, current_dt, emf_duty;
  volatile float angle, electrical_velocity;
  volatile uint32_t angle_cycle, encoder_tick, adc_tick;
  volatile float iq_target, id, iq;
  FOC_PIController d_pi, q_pi, speed_pi;
  Ripple ripple;
  volatile int32_t align_sum_ia_ma, align_sum_ib_ma;
  volatile uint32_t align_samples;
  volatile float ia, ib;
  volatile float observed_velocity, observed_command, observed_request;
  volatile uint16_t observed_encoder_us;
  uint32_t encoder_cycle;
  uint32_t tracking_tick;
  uint8_t tracking_pending;
  float sample_velocity, fast_velocity, drive_cap;
  uint8_t speed_pending;
  uint32_t speed_since, longest_peak_ms;
  uint16_t command_compare[3];
} Motor;
static Motor motors[2];
static float gain[5] = {1,1,1,1,1};
void TorqueControl_SetGains(const uint8_t *percent)
{
  if (TorqueControl_IsActive()) return;
  for (unsigned i=0; i<5; ++i) gain[i] = percent ? percent[i]*0.01f : 1.0f;
}

static volatile TorqueControl_State_t state;
static volatile TorqueControl_Mode_t mode;
static volatile uint8_t acquisition_ready;
static volatile uint8_t calibration_valid;
static uint8_t start_reused_calibration;
static uint32_t calibration_generation;
static volatile float alignment_angle;
static volatile int16_t target_ma = 25;
static volatile float target_velocity, target_position;
static volatile uint32_t foreground_tick;
static uint32_t state_tick, speed_tick, position_tick, settle_tick;
static volatile uint32_t run_tick;
static volatile uint8_t pulse_test;
static uint8_t live_current;
static uint8_t stop_axis;
static struct {
  uint16_t anchor[2];
  uint32_t since, last;
  uint8_t valid;
} rest;
static float peak_speed[2];
unsigned TorqueControl_PeakRpm(unsigned index)
{
  return index<2 ? (unsigned)(peak_speed[index]*(60.0f/FOC_TWO_PI)+0.5f) : 0U;
}
uint8_t TorqueControl_StopAxis(void) { return stop_axis; }
enum { PULSE_LONG = 40U, PULSE_BRIEF = 16U, PULSE_END_MS = 500U };
static volatile uint8_t alignment_stage;
static uint8_t settle_pending, position_settled;
static volatile uint8_t alignment_sample_enable;
static volatile float bus_voltage_v = FOC_NOMINAL_BUS_V;
static volatile uint16_t bus_mv_measured;
static volatile int16_t ntc_deci_c[2] = {FOC_NTC_INVALID_DECI_C, FOC_NTC_INVALID_DECI_C};
static uint8_t thermal_trip_pending, bus_trip_pending;
static uint32_t thermal_trip_tick, bus_trip_tick;
static TorqueControl_AlignDiagnostic_t alignment_diagnostic;
static TorqueControl_OwnerDiagnostic_t owner_diagnostic;
enum { ALIGN_OWNER_M1 = 4U, ALIGN_OWNER_M2 = 5U, ALIGN_ROUTE = 6U };
static TorqueControl_RouteRecord_t route_records[FOC_ROUTE_CASES];
static uint8_t route_mask, route_case;
static volatile uint8_t route_active, route_applied, route_pwm;
volatile uint32_t foc_current_samples[2];
volatile uint32_t foc_current_max_cycles, foc_encoder_max_gap_ms;
volatile uint32_t foc_adc_irq_max_cycles;
volatile int8_t foc_encoder_direction[2];

/* ==== 1. Gain Scheduling & Low-Level Bridge Control ==== */

float TorqueControl_SpeedKp(void)
{
  return TorqueControl_AxisSpeedKp(1U);
}

float TorqueControl_SpeedKi(void)
{
  /* At crawl speed the dominant load varies slowly enough for the integral
   * term to reject it. Fade the boost out before the mid-speed range. */
  float ki=FOC_SPEED_KI;
  if (mode==TORQUE_CONTROL_MODE_SPEED) {
    float rpm=fabsf(target_velocity)*(60.f/FOC_TWO_PI);
    ki+=0.32f*FOC_Clamp((15.f-rpm)/10.f,0,1);
  }
  return ki*gain[3];
}

float TorqueControl_AxisSpeedKp(uint8_t axis)
{
  float kp = FOC_SPEED_KP;
  if (mode == TORQUE_CONTROL_MODE_POSITION && TorqueControl_IsActive())
    kp = FOC_POSITION_SPEED_KP;
  else if (mode == TORQUE_CONTROL_MODE_SPEED && TorqueControl_IsActive())
  {
    float rpm = fabsf(target_velocity) * (60.0f / FOC_TWO_PI);
    if (rpm < 10.0f)
      kp = FOC_SPEED_KP_LOW + ((axis==2U ? FOC_SPEED_KP_CREEP_M2 : FOC_SPEED_KP_CREEP) - FOC_SPEED_KP_LOW) *
           fminf(1.0f, (10.0f-rpm)/5.0f);
    else if (rpm < 20.0f)
      kp = FOC_SPEED_KP_LOW + (FOC_SPEED_KP_20 - FOC_SPEED_KP_LOW) * ((rpm-10.0f)/10.0f);
    else if (rpm < 35.0f)
      kp += (FOC_SPEED_KP_20 - kp) * ((35.0f-rpm)/15.0f);
    else if (rpm>100.0f)
      kp = FOC_SPEED_KP_HIGH + (0.0115f-FOC_SPEED_KP_HIGH)*fminf(1.0f,(rpm-100.0f)/50.0f);
    else
      kp += (FOC_SPEED_KP_HIGH - kp) * fminf(1.0f, (rpm-35.0f)/35.0f);
  }
  return kp*gain[2];
}

static uint32_t Lock(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  return saved;
}
static void Unlock(uint32_t saved) { __set_PRIMASK(saved); }

static void WriteDuty(Motor *m, FOC_Duty duty)
{
  float period = (float)(__HAL_TIM_GET_AUTORELOAD(m->timer) + 1U);
  uint32_t a = (uint32_t)(duty.a * period), b = (uint32_t)(duty.b * period), c = (uint32_t)(duty.c * period);
  MotorPWM_WriteCompare(m->timer, a, b, c);
  m->command_compare[0] = (uint16_t)a;
  m->command_compare[1] = (uint16_t)b;
  m->command_compare[2] = (uint16_t)c;
}

static void Disable(TorqueControl_State_t new_state)
{
  uint32_t saved = Lock();
  /* Publish inactive state before clearing EN. No ISR re-enables a bridge. */
  state = new_state;
  rest.valid = 0U;
  if (new_state >= TORQUE_CONTROL_FAULT_OVERCURRENT) calibration_valid = 0U;
  route_active = route_applied = 0U;
  FOC_TraceFreezeWithState((uint8_t)new_state);
  alignment_sample_enable = 0U;
  OpenLoopMotor_StopAll();
  for (uint8_t i = 0; i < 2U; ++i)
  {
    motors[i].iq_target = 0.0f;
    WriteDuty(&motors[i], (FOC_Duty){0.5f, 0.5f, 0.5f});
  }
  Unlock(saved);
}

/* ==== 2. Lifecycle, Fault Recovery & Bus/Thermal Protection ==== */

void TorqueControl_Init(void)
{
  state = TORQUE_CONTROL_IDLE;
  acquisition_ready = calibration_valid = start_reused_calibration = 0U;
  calibration_generation = 0U;
  bus_voltage_v = FOC_NOMINAL_BUS_V;
  bus_mv_measured = 0U;
  ntc_deci_c[0] = ntc_deci_c[1] = FOC_NTC_INVALID_DECI_C;
  thermal_trip_pending = bus_trip_pending = 0U;
  memset(motors, 0, sizeof(motors));
  motors[0].timer = &htim1;
  motors[0].enable_port = MotorEnable_PortForMotor(1U);
  motors[0].enable_pin = MotorEnable_PinForMotor(1U);
  motors[0].poles = FOC_M1_POLE_PAIRS;
  motors[1].timer = &htim8;
  motors[1].enable_port = MotorEnable_PortForMotor(2U);
  motors[1].enable_pin = MotorEnable_PinForMotor(2U);
  motors[1].poles = FOC_M2_POLE_PAIRS;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  /* APB2 timer clock doubles when APB2 has a prescaler. Center-aligned
   * period is 2*ARR ticks: 4199 -> ~20.005 kHz at 168 MHz. */
  uint32_t timer_hz = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0U) timer_hz *= 2U;
  for (uint8_t i = 0; i < 2U; ++i)
    motors[i].current_dt = 2.0f * (float)__HAL_TIM_GET_AUTORELOAD(motors[i].timer) *
                           (float)(motors[i].timer->Init.Prescaler + 1U) / (float)timer_hz;
  TorqueControl_Stop();
}

void TorqueControl_Stop(void)
{
  uint32_t saved = Lock();
  Disable(state >= TORQUE_CONTROL_FAULT_OVERCURRENT ? state : TORQUE_CONTROL_IDLE);
  settle_pending = position_settled = 0U;
  Unlock(saved);
}

uint8_t TorqueControl_HasCalibration(void) { return calibration_valid; }
uint8_t TorqueControl_AcquisitionReady(void) { return acquisition_ready; }
uint8_t TorqueControl_LastStartReusedCalibration(void) { return start_reused_calibration; }
uint32_t TorqueControl_CalibrationGeneration(void) { return calibration_generation; }
uint8_t TorqueControl_ForgetCalibration(void)
{
  uint32_t saved = Lock();
  uint8_t allowed = (uint8_t)(!TorqueControl_IsActive() &&
    !OpenLoopMotor_IsRunning(1U) && !OpenLoopMotor_IsRunning(2U));
  if (allowed) calibration_valid = 0U;
  Unlock(saved);
  return allowed;
}
/* The running speed estimate freezes on a fault. Check both raw encoders
 * against fixed anchors instead, including wrap at the 14-bit boundary. */
static void ObserveRest(uint32_t now, uint16_t a, uint16_t b, uint8_t mask)
{
  if (!mask) return; /* Foreground passes without a scheduled sample. */
  if (mask!=3U) { rest.valid=0U; return; }
  if (!rest.valid || now-rest.last>=FOC_ENCODER_TIMEOUT_MS ||
      abs(FOC_EncoderDelta(a,rest.anchor[0]))>24 ||
      abs(FOC_EncoderDelta(b,rest.anchor[1]))>24) {
    rest.anchor[0]=a;
    rest.anchor[1]=b;
    rest.since=now;
    rest.valid=1U;
  }
  rest.last=now;
}

uint8_t TorqueControl_RecoveryReady(void)
{
  uint32_t now=HAL_GetTick();
  return state>=TORQUE_CONTROL_FAULT_OVERCURRENT && rest.valid &&
         now-rest.last<FOC_ENCODER_TIMEOUT_MS && now-rest.since>=500U &&
         acquisition_ready && !OpenLoopMotor_IsRunning(1U) && !OpenLoopMotor_IsRunning(2U);
}

uint8_t TorqueControl_ClearFault(void)
{
  uint32_t saved = Lock();
  uint8_t allowed = (uint8_t)(state >= TORQUE_CONTROL_FAULT_OVERCURRENT);
  if (allowed) state = TORQUE_CONTROL_IDLE; /* EN remains off; never auto-restart. */
  Unlock(saved);
  return allowed;
}

void TorqueControl_SetAcquisitionReady(uint8_t ready)
{
  acquisition_ready = ready && OpenLoopMotor_PwmReady();
  if ((acquisition_ready == 0U) && (TorqueControl_IsActive() ||
      OpenLoopMotor_IsRunning(1U) || OpenLoopMotor_IsRunning(2U)))
    Disable(TORQUE_CONTROL_FAULT_ADC);
}

void TorqueControl_UpdateBusAndTemp(uint16_t bus_mv, int16_t ntc1_deci_c, int16_t ntc2_deci_c)
{
  uint32_t now = HAL_GetTick();
  uint32_t saved = Lock();
  bus_mv_measured = bus_mv;
  ntc_deci_c[0] = ntc1_deci_c;
  ntc_deci_c[1] = ntc2_deci_c;
  if (bus_mv > 0U)
  {
    float v = (float)bus_mv * 0.001f;
    bus_voltage_v = FOC_Clamp(v, FOC_BUS_V_MIN, FOC_BUS_V_MAX);
  }
  Unlock(saved);

  if (!TorqueControl_IsActive())
  {
    thermal_trip_pending = 0U;
    bus_trip_pending = 0U;
    return;
  }

  uint8_t over_temp = (uint8_t)(
    (ntc1_deci_c != FOC_NTC_INVALID_DECI_C && ntc1_deci_c >= FOC_NTC_TRIP_DECI_C) ||
    (ntc2_deci_c != FOC_NTC_INVALID_DECI_C && ntc2_deci_c >= FOC_NTC_TRIP_DECI_C));
  if (over_temp)
  {
    if (!thermal_trip_pending) { thermal_trip_pending = 1U; thermal_trip_tick = now; }
    else if (now - thermal_trip_tick >= FOC_THERMAL_CONFIRM_MS)
      Disable(TORQUE_CONTROL_FAULT_THERMAL);
  }
  else thermal_trip_pending = 0U;

  if (bus_mv > 0U)
  {
    float v = (float)bus_mv * 0.001f;
    if (v < FOC_BUS_V_MIN || v > FOC_BUS_V_MAX)
    {
      if (!bus_trip_pending) { bus_trip_pending = 1U; bus_trip_tick = now; }
      else if (now - bus_trip_tick >= FOC_BUS_V_CONFIRM_MS)
        Disable(TORQUE_CONTROL_FAULT_BUS_VOLTAGE);
    }
    else bus_trip_pending = 0U;
  }
  else bus_trip_pending = 0U;
}

uint16_t TorqueControl_GetBusMv(void) { return bus_mv_measured; }
int16_t TorqueControl_GetNtcDeciC(uint8_t channel)
{
  return (channel < 2U) ? ntc_deci_c[channel] : FOC_NTC_INVALID_DECI_C;
}

uint8_t TorqueControl_CanOpenLoop(void)
{
  uint32_t saved = Lock();
  uint32_t now = HAL_GetTick();
  uint8_t ready = (uint8_t)(acquisition_ready && (state == TORQUE_CONTROL_IDLE) &&
    now - motors[0].adc_tick < FOC_ADC_TIMEOUT_MS &&
    now - motors[1].adc_tick < FOC_ADC_TIMEOUT_MS);
  Unlock(saved);
  return ready;
}

static uint8_t Start(uint16_t raw1, uint16_t raw2, TorqueControl_Mode_t requested)
{
  uint16_t raw[2] = {raw1, raw2};
  uint32_t gate_lock = Lock();
  uint32_t now = HAL_GetTick();
  uint8_t rejected = (uint8_t)(!acquisition_ready || (state != TORQUE_CONTROL_IDLE) ||
      OpenLoopMotor_IsRunning(1U) || OpenLoopMotor_IsRunning(2U) ||
      now - motors[0].adc_tick >= FOC_ADC_TIMEOUT_MS ||
      now - motors[1].adc_tick >= FOC_ADC_TIMEOUT_MS);
  Unlock(gate_lock);
  if (rejected) return 0U;
  stop_axis=0;
  peak_speed[0]=peak_speed[1]=0.0f;
  uint8_t reuse = calibration_valid;
  memset(&alignment_diagnostic, 0, sizeof(alignment_diagnostic));
  memset(&owner_diagnostic, 0, sizeof(owner_diagnostic));
  memset(route_records, 0, sizeof(route_records));
  route_mask = route_case = route_active = route_applied = 0U;
  alignment_sample_enable = 0U;
  for (uint8_t i = 0; i < 2U; ++i)
  {
    Motor *m = &motors[i];
    m->last_raw = raw[i];
    m->counts = m->position = m->velocity = 0.0f;
    if (!reuse) m->zero = 0.0f;
    m->sweep_start = m->speed_command = m->iq_command = 0.0f;
    m->iq_target = m->id = m->iq = 0.0f;
    m->angle = reuse ? FOC_Wrap((float)m->direction * raw[i] *
                   ((float)m->poles * FOC_TWO_PI / 16384.0f) - m->zero) : 0.0f;
    m->emf_duty = m->electrical_velocity = 0.0f;
    m->angle_cycle = DWT->CYCCNT;
    if (!reuse) m->direction = 0;
    foc_encoder_direction[i] = m->direction;
    m->align_sum_ia_ma = m->align_sum_ib_ma = 0;
    m->align_samples = 0U;
    if (!reuse) m->ia = m->ib = 0.0f;
    else
    {
      uint32_t sample_lock = Lock();
      float ia = m->ia, ib = m->ib;
      Unlock(sample_lock);
      FOC_DQ measured = FOC_ClarkePark(ia, ib, sinf(m->angle), cosf(m->angle));
      m->id = measured.d;
      m->iq = measured.q;
    }
    m->observed_velocity = m->observed_command = m->observed_request = 0.0f;
    m->observed_encoder_us = 0U;
    m->encoder_cycle = DWT->CYCCNT;
    m->tracking_pending = 0U;
    m->drive_cap = -1.0f;
    m->sample_velocity = m->fast_velocity = 0.0f;
    m->speed_pending = 0U;
    m->longest_peak_ms = 0U;
    m->encoder_tick = now; /* Never manufacture a fresh ADC timestamp. */
    m->d_pi = m->q_pi = (FOC_PIController){FOC_CURRENT_KP*gain[0], FOC_CURRENT_KI*gain[1], 0.0f, 0.0f};
    memset(&m->ripple,0,sizeof(m->ripple));
    m->speed_pi = (FOC_PIController){TorqueControl_SpeedKp(), TorqueControl_SpeedKi(), 0.0f, 0.0f};
    WriteDuty(m, (FOC_Duty){0.5f, 0.5f, 0.5f});
  }
  mode = requested;
  pulse_test = live_current = 0U;
  state_tick = speed_tick = position_tick = foreground_tick = now;
  alignment_stage = ALIGN_OWNER_M1;
  settle_pending = position_settled = 0U;
  alignment_angle = 0.0f;
  FOC_TraceArmDecimated(requested == TORQUE_CONTROL_MODE_DIRECT ? 1U : FOC_OUTER_TRACE_EVERY);
  uint32_t saved = Lock();
  uint32_t enabled_at = HAL_GetTick();
  if (!acquisition_ready || state != TORQUE_CONTROL_IDLE ||
      enabled_at - motors[0].adc_tick >= FOC_ADC_TIMEOUT_MS ||
      enabled_at - motors[1].adc_tick >= FOC_ADC_TIMEOUT_MS)
  {
    FOC_TraceFreeze();
    Unlock(saved);
    return 0U;
  }
  start_reused_calibration = reuse;
  run_tick = now;
  state = reuse ? TORQUE_CONTROL_RUNNING : TORQUE_CONTROL_ALIGNING;
  HAL_GPIO_WritePin(motors[0].enable_port, motors[0].enable_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(motors[1].enable_port, motors[1].enable_pin, reuse ? GPIO_PIN_SET : GPIO_PIN_RESET);
  Unlock(saved);
  return 1U;
}

uint8_t TorqueControl_Start(uint16_t raw1, uint16_t raw2)
{
  return Start(raw1, raw2, TORQUE_CONTROL_MODE_DIRECT);
}
uint8_t TorqueControl_StartLiveCurrent(uint16_t raw1, uint16_t raw2)
{
  if (!TorqueControl_Start(raw1,raw2)) return 0U;
  live_current=1U;
  return 1U;
}

/* ==== 3. Haptic & Link Public Facade (delegates to foc_haptics.c) ==== */

static uint8_t KnobRunning(void)
{
  return (uint8_t)(mode == TORQUE_CONTROL_MODE_KNOB && state == TORQUE_CONTROL_RUNNING);
}

uint8_t TorqueControl_StartLink(uint16_t a, uint16_t b, uint8_t leader, int16_t limit)
{
  const int max_ma = (int)(FOC_CURRENT_LIMIT_A * 1000.0f + 0.5f);
  if (!calibration_valid || leader > 2U || !limit || limit < -max_ma || limit > max_ma ||
      state != TORQUE_CONTROL_IDLE) return 0U;
  FOC_Haptics_StartLink(leader, limit);
  return Start(a, b, TORQUE_CONTROL_MODE_LINK);
}

uint8_t TorqueControl_KnobValid(int code) { return FOC_Haptics_KnobValid(code); }
float TorqueControl_KnobOrigin(unsigned axis) { return FOC_Haptics_KnobOrigin(axis); }
int TorqueControl_KnobCode(void) { return FOC_Haptics_KnobCode(KnobRunning()); }
uint8_t TorqueControl_Gear(void) { return FOC_Haptics_KnobGear(KnobRunning()); }
void TorqueControl_SetGear(int next) { FOC_Haptics_SetGear(next, KnobRunning()); }

void TorqueControl_KnobSelect(int code)
{
  const float pos[2] = {motors[0].position, motors[1].position};
  const float vel[2] = {motors[0].velocity, motors[1].velocity};
  FOC_Haptics_KnobSelect(code, pos, vel, KnobRunning());
}

void TorqueControl_AbsoluteHome(uint16_t first, uint16_t second)
{
  const float pos[2] = {motors[0].position, motors[1].position};
  const float vel[2] = {motors[0].velocity, motors[1].velocity};
  const uint16_t raw[2] = {motors[0].last_raw, motors[1].last_raw};
  FOC_Haptics_AbsoluteHome(pos, vel, raw, first, second, KnobRunning());
}

uint8_t TorqueControl_StartKnob(uint16_t a, uint16_t b)
{
  if (!calibration_valid || state != TORQUE_CONTROL_IDLE) return 0U;
  FOC_Haptics_StartKnob();
  return Start(a, b, TORQUE_CONTROL_MODE_KNOB);
}

uint8_t TorqueControl_StartPulse(uint16_t raw1, uint16_t raw2, uint8_t brief)
{
  if (!TorqueControl_Start(raw1, raw2)) return 0U;
  pulse_test = brief ? PULSE_BRIEF : PULSE_LONG;
  return 1U;
}
void TorqueControl_SetSpeedRpm(int16_t rpm)
{
  target_velocity = FOC_Clamp((float)rpm, -FOC_SPEED_TARGET_RPM,
                              FOC_SPEED_TARGET_RPM) * (FOC_TWO_PI / 60.0f);
}
uint8_t TorqueControl_StartSpeed(uint16_t raw1, uint16_t raw2, int16_t rpm)
{
  if (TorqueControl_IsActive()) return 0U;
  TorqueControl_SetSpeedRpm(rpm);
  return Start(raw1, raw2, TORQUE_CONTROL_MODE_SPEED);
}
void TorqueControl_SetPosition(float radians)
{
  if (!isfinite(radians)) return;
  target_position = FOC_Clamp(radians, -100.0f * FOC_TWO_PI, 100.0f * FOC_TWO_PI);
  settle_pending = position_settled = 0U;
  if ((state == TORQUE_CONTROL_RUNNING) && mode == TORQUE_CONTROL_MODE_POSITION)
    state_tick = HAL_GetTick();
}
uint8_t TorqueControl_StartPosition(uint16_t raw1, uint16_t raw2, float radians)
{
  if (TorqueControl_IsActive() || !isfinite(radians)) return 0U;
  TorqueControl_SetPosition(radians);
  return Start(raw1, raw2, TORQUE_CONTROL_MODE_POSITION);
}

/* Caller holds the interrupt lock. Physical EN pins deliberately stay named
 * independently of PWM ownership: bit 0=PD15, bit 1=PC4. */
/* ==== 4. Wiring Route Diagnostic & Alignment Calibration ==== */

static void RouteBlank(uint32_t now)
{
  route_applied = 0U;
  route_pwm = (uint8_t)(route_case / 3U + 1U);
  for (uint8_t i=0U; i<2U; ++i)
  {
    HAL_GPIO_WritePin(MotorEnable_PhysicalPort(i),MotorEnable_PhysicalPin(i),GPIO_PIN_RESET);
    WriteDuty(&motors[i], (FOC_Duty){0.5f,0.5f,0.5f});
    motors[i].align_sum_ia_ma = motors[i].align_sum_ib_ma = 0;
    motors[i].align_samples = 0U;
  }
  state_tick = now;
}

static void RouteDiagnostic(uint32_t now)
{
  uint32_t elapsed = now - state_tick;
  if (elapsed < FOC_ROUTE_BLANK_MS) return;
  if (!route_applied)
  {
    uint32_t saved = Lock();
    if (state != TORQUE_CONTROL_ALIGNING) { Unlock(saved); return; }
    uint8_t mask = (uint8_t)(route_case % 3U + 1U);
    for (uint8_t i=0U; i<2U; ++i)
      HAL_GPIO_WritePin(MotorEnable_PhysicalPort(i),MotorEnable_PhysicalPin(i),
        (mask & (1U << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    route_applied = 1U;
    Unlock(saved);
  }
  if (elapsed < FOC_ROUTE_BLANK_MS + FOC_ROUTE_HOLD_MS - FOC_ROUTE_SENSE_MS) return;
  if (elapsed < FOC_ROUTE_BLANK_MS + FOC_ROUTE_HOLD_MS)
  {
    alignment_sample_enable = 1U;
    return;
  }
  uint32_t saved = Lock();
  alignment_sample_enable = 0U;
  TorqueControl_RouteRecord_t *r = &route_records[route_case];
  r->pwm = route_pwm;
  r->enable_mask = (uint8_t)(route_case % 3U + 1U);
  for (uint8_t i=0U; i<2U; ++i)
  {
    Motor *m = &motors[i];
    uint32_t n = m->align_samples;
    float ia = n ? (float)m->align_sum_ia_ma / (float)n : 0.0f;
    float ib = n ? (float)m->align_sum_ib_ma / (float)n : 0.0f;
    uint8_t a = FOC_CurrentAdcIndex((uint8_t)(2U*i));
    uint8_t b = FOC_CurrentAdcIndex((uint8_t)(2U*i+1U));
    uint8_t group = (uint8_t)(a/2U);
    r->physical_ma[a] = (int16_t)lroundf(ia);
    r->physical_ma[b] = (int16_t)lroundf(ib);
    r->norm_ma[group] = (int16_t)lroundf(hypotf(ia,(ia+2.0f*ib)*0.57735026919f));
    r->samples[group] = n;
    if (HAL_GPIO_ReadPin(MotorEnable_PhysicalPort(i),MotorEnable_PhysicalPin(i)) == GPIO_PIN_SET)
      r->enable_readback |= (uint8_t)(1U << i);
  }
  TIM_HandleTypeDef *timer = motors[route_pwm-1U].timer;
  r->compare[0] = (uint16_t)__HAL_TIM_GET_COMPARE(timer,TIM_CHANNEL_1);
  r->compare[1] = (uint16_t)__HAL_TIM_GET_COMPARE(timer,TIM_CHANNEL_2);
  r->compare[2] = (uint16_t)__HAL_TIM_GET_COMPARE(timer,TIM_CHANNEL_3);
  r->cr1 = timer->Instance->CR1;
  r->ccer = timer->Instance->CCER;
  r->bdtr = timer->Instance->BDTR;
  route_mask |= (uint8_t)(1U << route_case);
  if (++route_case < FOC_ROUTE_CASES)
  {
    RouteBlank(now);
    Unlock(saved);
  }
  else
  {
    Unlock(saved);
    Disable(TORQUE_CONTROL_FAULT_MOTOR_MAP);
  }
}

static void Align(uint32_t now)
{
  uint32_t elapsed = now - state_tick;
  if (route_active)
  {
    RouteDiagnostic(now);
    return;
  }
  if (alignment_stage == ALIGN_OWNER_M1 || alignment_stage == ALIGN_OWNER_M2)
  {
    if (elapsed < FOC_OWNER_HOLD_MS - FOC_OWNER_SENSE_MS) return;
    if (elapsed < FOC_OWNER_HOLD_MS)
    {
      alignment_sample_enable = 1U;
      return;
    }
    uint8_t test = (alignment_stage == ALIGN_OWNER_M1) ? 0U : 1U;
    float norm[2];
    uint32_t saved = Lock();
    if (state != TORQUE_CONTROL_ALIGNING) { Unlock(saved); return; }
    alignment_sample_enable = 0U;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      uint32_t n = m->align_samples;
      float ia = n ? (float)m->align_sum_ia_ma / (float)n : 0.0f;
      float ib = n ? (float)m->align_sum_ib_ma / (float)n : 0.0f;
      norm[i] = hypotf(ia, (ia + 2.0f * ib) * 0.57735026919f);
      owner_diagnostic.norm_ma[test][i] = (int16_t)lroundf(norm[i]);
      owner_diagnostic.samples[test][i] = n;
      m->align_sum_ia_ma = m->align_sum_ib_ma = 0;
      m->align_samples = 0U;
    }
    /* No field is applied to the other bridge. A same-field dual-motor sweep
     * cannot distinguish crossed feedback; this separate excitation can. */
    owner_diagnostic.checked_mask |= (uint8_t)(1U << test);
    uint8_t valid = (uint8_t)(owner_diagnostic.samples[test][0] >= FOC_ALIGN_MIN_SAMPLES &&
      owner_diagnostic.samples[test][1] >= FOC_ALIGN_MIN_SAMPLES &&
      norm[test] >= FOC_OWNER_MIN_MA && norm[1U-test] < 0.25f * norm[test] + 10.0f);
    if (!valid)
    {
      owner_diagnostic.failed_pwm = (uint8_t)(test + 1U);
      /* Collect every PWM/EN combination, including both EN high. A no-current
       * result in one assumed pair is not enough to distinguish EN from ADC. */
      route_active = 1U;
      route_case = 0U;
      alignment_stage = ALIGN_ROUTE;
      RouteBlank(now);
      Unlock(saved);
      return;
    }
    for (uint8_t i = 0U; i < 2U; ++i)
    {
      WriteDuty(&motors[i], (FOC_Duty){0.5f,0.5f,0.5f});
      HAL_GPIO_WritePin(motors[i].enable_port, motors[i].enable_pin, GPIO_PIN_RESET);
    }
    if (test == 0U)
    {
      alignment_stage = ALIGN_OWNER_M2;
      HAL_GPIO_WritePin(motors[1].enable_port, motors[1].enable_pin, GPIO_PIN_SET);
    }
    else
    {
      alignment_stage = 0U;
      for (uint8_t i = 0U; i < 2U; ++i)
      {
        motors[i].counts = motors[i].position = motors[i].velocity = 0.0f;
        HAL_GPIO_WritePin(motors[i].enable_port, motors[i].enable_pin, GPIO_PIN_SET);
      }
    }
    state_tick = now;
    Unlock(saved);
    return;
  }
  if (alignment_stage == 0U && elapsed >= FOC_ALIGN_HOLD_MS)
  {
    for (uint8_t i = 0; i < 2U; ++i) motors[i].sweep_start = motors[i].counts;
    alignment_stage = 1U;
    state_tick = now;
  }
  else if (alignment_stage == 1U)
  {
    alignment_angle = (float)FOC_ALIGN_TURNS * FOC_TWO_PI * FOC_Clamp((float)elapsed /
                                           (float)FOC_ALIGN_SWEEP_MS, 0.0f, 1.0f);
    if (elapsed >= FOC_ALIGN_SWEEP_MS)
    {
      alignment_angle = 0.0f; /* 2pi and zero are the same vector */
      alignment_stage = 2U;
      state_tick = now;
    }
  }
  else if (alignment_stage == 2U)
  {
    if (elapsed < FOC_ALIGN_SETTLE_MS - FOC_ALIGN_SENSE_WINDOW_MS) return;
    if (!alignment_sample_enable && elapsed < FOC_ALIGN_SETTLE_MS)
      alignment_sample_enable = 1U;
    if (elapsed < FOC_ALIGN_SETTLE_MS) return;
    int32_t sum_ia[2], sum_ib[2];
    uint32_t samples[2];
    uint32_t saved = Lock();
    alignment_sample_enable = 0U;
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      sum_ia[i] = m->align_sum_ia_ma;
      sum_ib[i] = m->align_sum_ib_ma;
      samples[i] = m->align_samples;
    }
    Unlock(saved);
    uint8_t travel_failed = 0U;
    /* Validate both motors before resetting any measured current or position.
     * A stopped motor retains the averaged evidence for UART/LCD diagnostics. */
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      float delta = m->counts - m->sweep_start;
      float expected = (float)FOC_ALIGN_TURNS * 16384.0f / (float)m->poles;
      alignment_diagnostic.travel_counts[i] = (int16_t)delta;
      alignment_diagnostic.expected_counts[i] = (int16_t)lroundf(expected);
      alignment_diagnostic.effective_poles_milli[i] = fabsf(delta) > 1.0f
        ? (int32_t)lroundf((float)FOC_ALIGN_TURNS * 16384000.0f / fabsf(delta)) : 0;
      if (fabsf(fabsf(delta) - expected) > expected * FOC_ALIGN_TRAVEL_TOLERANCE)
      {
        travel_failed = 1U;
        if (alignment_diagnostic.travel_failed_motor == 0U)
          alignment_diagnostic.travel_failed_motor = (uint8_t)(i + 1U);
      }
      float ia = samples[i] ? (float)sum_ia[i] / (float)samples[i] : 0.0f;
      float ib = samples[i] ? (float)sum_ib[i] / (float)samples[i] : 0.0f;
      /* Stationary alpha field: Id=Ia and Iq=(Ia+2*Ib)/sqrt(3).
       * Preserve the original 10 mA / cross-axis thresholds, but apply them
       * to a 100 ms mean rather than one 150 us filtered endpoint. */
      float id = ia;
      float iq = (ia + 2.0f * ib) * 0.57735026919f;
      uint8_t reason = TORQUE_ALIGN_SENSE_OK;
      if (samples[i] < FOC_ALIGN_MIN_SAMPLES) reason = TORQUE_ALIGN_SENSE_SAMPLES;
      else if (id <= -10.0f) reason = TORQUE_ALIGN_SENSE_POLARITY;
      else if (id < 10.0f) reason = TORQUE_ALIGN_SENSE_LOW;
      else if (fabsf(iq) > 0.35f * fabsf(id) + 10.0f) reason = TORQUE_ALIGN_SENSE_PHASE;
      alignment_diagnostic.samples[i] = samples[i];
      alignment_diagnostic.ia_ma[i] = (int16_t)lroundf(ia);
      alignment_diagnostic.ib_ma[i] = (int16_t)lroundf(ib);
      alignment_diagnostic.id_ma[i] = (int16_t)lroundf(id);
      alignment_diagnostic.iq_ma[i] = (int16_t)lroundf(iq);
      alignment_diagnostic.reason[i] = reason;
      if (reason != TORQUE_ALIGN_SENSE_OK && alignment_diagnostic.failed_motor == 0U)
        alignment_diagnostic.failed_motor = (uint8_t)(i + 1U);
    }
    if (travel_failed)
    {
      Disable(TORQUE_CONTROL_FAULT_ALIGNMENT);
      return;
    }
    if (alignment_diagnostic.failed_motor != 0U)
    {
      Disable(TORQUE_CONTROL_FAULT_CURRENT_SENSE);
      return;
    }
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      float delta = m->counts - m->sweep_start;
      m->direction = (delta > 0.0f) ? 1 : -1;
      foc_encoder_direction[i] = m->direction;
      m->zero = (float)m->direction * (float)m->last_raw *
                 ((float)m->poles * FOC_TWO_PI / 16384.0f);
    }
    /* Match the reference lifecycle: remove alignment voltage and let current
     * decay before enabling the PI. Keep the electrical zero latched at the
     * energized position; do not replace it with the released rotor position. */
    alignment_stage = 3U;
    state_tick = now;
  }
  else if (alignment_stage == 3U && elapsed >= FOC_ALIGN_RELEASE_MS)
  {
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      float angle = FOC_Wrap((float)m->direction * m->last_raw *
                            ((float)m->poles * FOC_TWO_PI / 16384.0f) - m->zero);
      uint32_t sample_lock = Lock();
      float ia = m->ia, ib = m->ib;
      Unlock(sample_lock);
      FOC_DQ measured = FOC_ClarkePark(ia, ib, sinf(angle), cosf(angle));
      uint32_t saved = Lock();
      m->angle = angle;
      m->angle_cycle = DWT->CYCCNT;
      m->electrical_velocity = m->velocity = m->position = m->counts = 0.0f;
      m->observed_velocity = m->observed_command = m->observed_request = 0.0f;
      m->id = measured.d;
      m->iq = measured.q;
      m->iq_target = 0.0f;
      Unlock(saved);
    }
    state_tick = speed_tick = position_tick = now;
    run_tick = now;
    uint32_t saved = Lock();
    if (state == TORQUE_CONTROL_ALIGNING)
    {
      calibration_valid = 1U;
      calibration_generation++;
      state = TORQUE_CONTROL_RUNNING;
    }
    Unlock(saved);
  }
}

unsigned TorqueControl_PeakMs(unsigned index)
{
  return index<2 ? motors[index].longest_peak_ms : 0U;
}

/* The extra speed range is only for hand input against braking torque.
 * peak_ms records time above 200 RPM, not a shutdown timer. */
/* ==== 5. Outer Speed/Position Loop & Harmonic Ripple Cancellation ==== */

static uint8_t SpeedTrip(Motor *m, uint32_t now)
{
  float speed=fabsf(m->velocity);
  if (speed<=FOC_OVERSPEED_RAD_S) {
    m->speed_pending=0U;
    return 0U;
  }
  uint8_t already_braking=m->speed_pending;
  if (!already_braking) {
    m->speed_pending=1U;
    m->speed_since=now;
  }
  uint32_t duration=now-m->speed_since;
  if (duration>m->longest_peak_ms) m->longest_peak_ms=duration;
  /* Only raise the trip boundary as the actual command ramp approaches
   * 200 RPM. A large target must not mask runaway during startup. */
  if (mode==TORQUE_CONTROL_MODE_SPEED)
    return speed>=fabsf(m->speed_command)+FOC_SPEED_MARGIN_RAD_S;
  if (mode!=TORQUE_CONTROL_MODE_KNOB &&
      !(mode==TORQUE_CONTROL_MODE_LINK && !FOC_Haptics_LinkLeader())) return 1U;
  uint32_t adc_tick=m->adc_tick;
  if (speed>=FOC_HAND_PEAK_RAD_S || now-m->encoder_tick>1U ||
      HAL_GetTick()-adc_tick>1U) return 1U;

  float direction=copysignf(1.0f,m->velocity);
  if (direction*m->iq_command>=-0.015f) return 1U;
  if (direction*m->iq*m->direction < -0.010f) return 0U;
  /* On abrupt release, back EMF can collapse before the 5 ms speed LPF.
   * Only accept that lag after confirmed braking, with a fresh encoder
   * sample already back inside the normal range. */
  return !(already_braking && now==m->encoder_tick &&
           fabsf(m->sample_velocity)<FOC_OVERSPEED_RAD_S);
}

static void TuneRipple(Ripple *r, float target, float kp)
{
  r->count=0;
  r->target=target;
  float rpm=fabsf(target)*60.0f/FOC_TWO_PI;
  if (rpm<4.0f) return;
  for (unsigned j=0;j<ORDER_COUNT;j++) {
    unsigned order=orders[j];
    float hz=order*rpm/60.0f;
    /* Track rotor harmonics above 34 Hz only around 100 RPM. */
    float ceiling = (rpm >= 80.f && rpm <= 105.f) ? 61.f : (rpm > 105.f && rpm <= 175.f) ? 42.f : 34.f;
    if (hz>ceiling || (order==8 && rpm<35.0f) || (order==7 && rpm>70.0f)) continue;
    if ((order==12 || order==26) && rpm>105.f) continue;
    if (order==2 && (rpm<18.f || (rpm>40.f && rpm<100.f))) continue;
    if (order==16 && rpm<75.f) continue;

    if (rpm<15.f && order!=14 && order!=24 && order!=28) continue;
    /* Lead compensates for increasing lag of rotor and velocity filter.
     * Calculate coefficients once, outside the high-rate current ISR. */
    float phase=fminf(2.45f,hz*(rpm>120.0f?0.086f:0.057f));
    float step=hz*FOC_TWO_PI*0.001f;
    float gain=0.002f*kp*fminf(3.5f,0.85f*hz);
    if (order==12 || order==26 || hz>34.f) phase=0.032f*hz;
    if (order==8 && rpm>=100.f) gain*=2.5f;
    if (rpm>=30.f && rpm<70.f) gain*=0.70f;
    if (rpm<15.f) {
      /* The PI integrator contributes appreciable phase at crawl speed.
       * Concentrate correction on the dominant 14 cycles/revolution. */
      gain*=order==14 ? 4.8f : 1.6f;
      phase-=atan2f(TorqueControl_SpeedKi(),kp*FOC_TWO_PI*hz);
    }
    Resonator *b=&r->bands[r->count++];
    *b=(Resonator){0,0,cosf(step),sinf(step),gain*cosf(phase),gain*sinf(phase)};
  }
}

static float RippleCurrent(Motor *m,float target,float dt)
{
  Ripple *r=&m->ripple;
  if (target!=r->target) TuneRipple(r,target,m->speed_pi.kp);
  if (!r->count || m->speed_command!=target) return 0;
  float error=target-m->velocity;
  float correction=0;
  float bound=fabsf(target)>12.f?.032f:.014f;
  unsigned steps=(unsigned)(dt*1000.f+0.5f);
  for (unsigned j=0;j<r->count;j++) {
    Resonator *b=&r->bands[j];
    /* Advance by elapsed 1 ms ticks even after a delayed foreground pass. */
    for (unsigned n=0;n<steps && n<10;n++) {
      float x=b->c*b->re-b->s*b->im;
      float y=b->s*b->re+b->c*b->im;
      b->re=FOC_Clamp(.9994f*x,-bound,bound);
      b->im=FOC_Clamp(.9994f*y,-bound,bound);
    }
    if (fabsf(error)<3.5f && fabsf(m->iq_command)<.09f) {
      b->re+=b->gain_re*error;
      b->im+=b->gain_im*error;
    }
    correction+=b->re;
  }
  return FOC_Clamp(correction,-.042f,.042f);
}

void TorqueControl_Process(uint32_t now, uint16_t raw1, uint16_t raw2,
                           uint8_t valid_mask, int16_t rpm1, int16_t rpm2)
{
  (void)rpm1; (void)rpm2; /* Display RPM is not used as control feedback. */
  now = HAL_GetTick();
  foreground_tick = now;
  if (state>=TORQUE_CONTROL_FAULT_OVERCURRENT) {
    ObserveRest(now,raw1,raw2,valid_mask);
    return;
  }
  if (!TorqueControl_IsActive()) return;
  uint16_t raw[2] = {raw1, raw2};
  uint32_t process_cycle = DWT->CYCCNT;
  for (uint8_t i = 0; i < 2U; ++i)
  {
    Motor *m = &motors[i];
    uint32_t elapsed = now - m->encoder_tick;
    uint32_t elapsed_cycles = (uint32_t)(process_cycle - m->encoder_cycle);
    if ((valid_mask & (1U << i)) != 0U && elapsed > 0U && elapsed_cycles > 0U)
    {
      int32_t delta = FOC_EncoderDelta(raw[i], m->last_raw);
      /* HAL ticks still guard stale data. Velocity and its LPF use the actual
       * elapsed CPU cycles between accepted samples, including 32-bit wrap. */
      float dt = (float)elapsed_cycles / (float)SystemCoreClock;
      float allowed = 32.0f + 2.0f * FOC_OVERSPEED_RAD_S * (16384.0f / FOC_TWO_PI) * dt;
      /* Initial field application may snap to the nearest magnetic pole. */
      if (state == TORQUE_CONTROL_ALIGNING &&
          (alignment_stage == 0U || alignment_stage >= ALIGN_OWNER_M1)) allowed = 8192.0f;
      if (fabsf((float)delta) <= allowed)
      {
        float velocity = (float)delta * (FOC_TWO_PI / 16384.0f) / dt;
        m->sample_velocity=velocity;
        m->fast_velocity += dt / (0.00065f + dt) * (velocity - m->fast_velocity);
        /* At high speed, raw angle ripple otherwise drives alternating
         * current commands. Blend the estimate as the ramp crosses 100 RPM. */
        float tau=FOC_SPEED_FILTER_S;
        if (mode==TORQUE_CONTROL_MODE_SPEED)
          tau+=0.005f*FOC_Clamp((fabsf(m->speed_command)-FOC_VELOCITY_LIMIT)/5.0f,0,1);
        m->velocity += dt / (tau + dt) * (velocity - m->velocity);
        m->counts += (float)delta;
        m->position = m->counts * (FOC_TWO_PI / 16384.0f);
        m->last_raw = raw[i];
        if (elapsed > foc_encoder_max_gap_ms) foc_encoder_max_gap_ms = elapsed;
        float angle = FOC_Wrap((float)m->direction * raw[i] *
                              ((float)m->poles * FOC_TWO_PI / 16384.0f) - m->zero);
        uint32_t saved = Lock();
        uint32_t interval_us = elapsed_cycles / (SystemCoreClock / 1000000U);
        m->observed_encoder_us = (uint16_t)(interval_us > 32767U ? 32767U : interval_us);
        m->encoder_cycle = process_cycle;
        m->observed_velocity = m->velocity;
        m->angle = angle;
        m->electrical_velocity = m->velocity * (float)(m->direction * m->poles);
        m->angle_cycle = DWT->CYCCNT;
        m->encoder_tick = now;
        Unlock(saved);
      }
    }
    if (now - m->encoder_tick >= FOC_ENCODER_TIMEOUT_MS)
    {
      Disable(TORQUE_CONTROL_FAULT_ENCODER);
      return;
    }
    if (state == TORQUE_CONTROL_RUNNING)
      peak_speed[i]=fmaxf(peak_speed[i],fabsf(m->velocity));
    if (state == TORQUE_CONTROL_RUNNING && SpeedTrip(m,now))
    {
      stop_axis=i+1U;
      Disable(TORQUE_CONTROL_FAULT_OVERSPEED);
      return;
    }
  }
  if (state == TORQUE_CONTROL_ALIGNING)
  {
    if ((valid_mask & 3U) == 3U) Align(now);
    return;
  }
  if (state != TORQUE_CONTROL_RUNNING) return;
  if (mode == TORQUE_CONTROL_MODE_POSITION && now - position_tick >= FOC_POSITION_LOOP_MS)
  {
    position_tick = now;
    uint8_t settled = 1U;
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      float error = target_position - m->position;
      float desired = FOC_Clamp(FOC_POSITION_KP * gain[4] * error,
                                -FOC_VELOCITY_LIMIT, FOC_VELOCITY_LIMIT);
      /* Soften initial acceleration only; never delay proportional deceleration. */
      if (fabsf(desired) > fabsf(m->speed_command) && desired * m->speed_command >= 0.0f)
        m->speed_command = FOC_Slew(desired, m->speed_command, 65.0f, FOC_POSITION_LOOP_MS * 0.001f);
      else
        m->speed_command = desired;
      if (fabsf(error) > FOC_POSITION_TOLERANCE_RAD ||
          fabsf(m->velocity) > FOC_SETTLE_SPEED_RAD_S) settled = 0U;
    }
    if (!settled)
    {
      if (position_settled) state_tick = now; /* new disturbance recovery window */
      settle_pending = position_settled = 0U;
    }
    else if (!settle_pending) { settle_pending = 1U; settle_tick = now; }
    else if (now - settle_tick >= FOC_SETTLE_MS) position_settled = 1U;
  }
  if (now - speed_tick >= FOC_SPEED_LOOP_MS)
  {
    float dt = (float)(now - speed_tick) * 0.001f;
    speed_tick = now;
    float haptic_iq[2] = {0.0f, 0.0f};
    if (mode == TORQUE_CONTROL_MODE_LINK || mode == TORQUE_CONTROL_MODE_KNOB)
    {
      const float pos[2] = {motors[0].position, motors[1].position};
      const float vel[2] = {motors[0].velocity, motors[1].velocity};
      const float fvel[2] = {motors[0].fast_velocity, motors[1].fast_velocity};
      if (mode == TORQUE_CONTROL_MODE_LINK)
      {
        FOC_Haptics_ComputeLink(dt, pos, vel, fvel, haptic_iq);
      }
      else
      {
        const float iq_cmd[2] = {motors[0].iq_command, motors[1].iq_command};
        const float iq_dir[2] = {motors[0].iq * motors[0].direction,
                                 motors[1].iq * motors[1].direction};
        uint8_t travel_stop = 0U;
        if (!FOC_Haptics_ComputeKnob(dt, pos, vel, fvel, iq_cmd, iq_dir,
                                     haptic_iq, &travel_stop))
        {
          stop_axis = travel_stop;
          TorqueControl_Stop();
          return;
        }
      }
    }
    for (uint8_t i = 0; i < 2U; ++i)
    {
      Motor *m = &motors[i];
      float iq;
      if (mode == TORQUE_CONTROL_MODE_KNOB || mode == TORQUE_CONTROL_MODE_LINK)
      {
        iq = haptic_iq[i];
      }
      else if (mode == TORQUE_CONTROL_MODE_DIRECT)
      {
        iq = (float)target_ma * 0.001f;
        if (pulse_test && (now-run_tick < (uint32_t)PULSE_END_MS-pulse_test || now-run_tick >= PULSE_END_MS)) iq = 0.0f;
        if (pulse_test && iq * m->velocity > 0.0f)
          iq *= FOC_Clamp((FOC_OVERSPEED_RAD_S - fabsf(m->velocity)) /
                          FOC_VELOCITY_LIMIT, 0.0f, 1.0f);
      }
      else
      {
        float speed = (mode == TORQUE_CONTROL_MODE_SPEED) ? target_velocity : m->speed_command;
        /* Position P supplies its own deceleration near the target. */
        if (mode == TORQUE_CONTROL_MODE_SPEED)
          m->speed_command = FOC_Slew(speed, m->speed_command, FOC_ACCELERATION_LIMIT, dt);
        m->speed_pi.kp = TorqueControl_AxisSpeedKp(i+1U);
        m->speed_pi.ki = TorqueControl_SpeedKi();
        float feedback=m->velocity;
        if (mode==TORQUE_CONTROL_MODE_SPEED) {
          /* Blend in the short-filtered increment to offset velocity-filter lag.
           * Keep the normal estimate for telemetry and safety checks. */
          float rpm=fabsf(speed)*60.f/FOC_TWO_PI;
          float blend=FOC_Clamp(fminf((rpm-12.f)/8.f,(125.f-rpm)/25.f),0,1);
          feedback+=blend*(m->fast_velocity-feedback);
        }
        iq = FOC_PIUpdate(&m->speed_pi, m->speed_command - feedback,
                          dt, FOC_CURRENT_LIMIT_A);
        if (mode==TORQUE_CONTROL_MODE_SPEED)
          iq=FOC_Clamp(iq+RippleCurrent(m,speed,dt),-FOC_CURRENT_LIMIT_A,FOC_CURRENT_LIMIT_A);
      }
      float iq_slew = (mode == TORQUE_CONTROL_MODE_DIRECT) ?
                      (pulse_test ? fmaxf(5.0f, fabsf((float)target_ma)*
                         (pulse_test == PULSE_BRIEF ? 0.2f : 0.1f)) :
                       FOC_IQ_SLEW_A_PER_S) : FOC_SPEED_IQ_SLEW_A_PER_S;
      /* Reach the live pulse target in at most 40 ms. Bench pulses and
       * local current mode retain their own ramp rates. */
      if (live_current) iq_slew=2.5f;
      if (mode == TORQUE_CONTROL_MODE_LINK || mode == TORQUE_CONTROL_MODE_KNOB) {
        /* Quicker torque reversal at the click, same maximum current. */
        iq_slew = mode==TORQUE_CONTROL_MODE_KNOB ? 40.0f : 55.0f;
        if (mode==TORQUE_CONTROL_MODE_LINK && iq*m->velocity<0.0f &&
            fabsf(m->velocity)>FOC_TWO_PI*0.75f) iq_slew=FOC_Haptics_LinkLeader() ? 16.0f : 24.0f;
      }
      m->iq_command = FOC_Slew(iq, m->iq_command, iq_slew, dt);
      /* Live current has no load-speed equilibrium. Near 100 RPM,
       * regulate the drive ceiling around 110 RPM. A negative cap means
       * inactive. Release it on slow-down or braking, never limit braking. */
      if (mode==TORQUE_CONTROL_MODE_DIRECT && !pulse_test) {
        float speed=fabsf(m->velocity);
        float limit=fabsf((float)target_ma)*0.001f;
        if (live_current) {
          if (iq*m->velocity<=0 || speed<0.5f*FOC_VELOCITY_LIMIT)
            m->drive_cap=-1.0f;
          else if (m->drive_cap<0 && (speed>FOC_VELOCITY_LIMIT ||
                   (speed>0.7f*FOC_VELOCITY_LIMIT && fabsf(m->fast_velocity)>FOC_VELOCITY_LIMIT)))
            m->drive_cap=fminf(limit,0.018f);
          if (m->drive_cap>=0) {
            float error=1.1f*FOC_VELOCITY_LIMIT-speed;
            m->drive_cap=FOC_Clamp(m->drive_cap+0.005f*error*dt,0,limit);
            float cap=FOC_Clamp(m->drive_cap+0.0018f*error,0,limit);
            if (m->iq_command*m->velocity>0)
              m->iq_command=FOC_Clamp(m->iq_command,-cap,cap);
          }
        }
        /* Preserve the instantaneous envelope independently of the governor. */
        if (m->iq_command*m->velocity>0 && speed>FOC_VELOCITY_LIMIT) {
          float cap=limit*FOC_Clamp(3.0f-2.0f*speed/FOC_VELOCITY_LIMIT,0,1);
          m->iq_command=FOC_Clamp(m->iq_command,-cap,cap);
        }
      }
      /* Smooth high-speed taper (120->180 RPM) instead of harsh 60 RPM bang-bang cutoff. */
      if (mode==TORQUE_CONTROL_MODE_LINK && m->iq_command*m->velocity>0) {
        float cap_start=FOC_TWO_PI*2.0f; /* 120 RPM */
        float spd=fabsf(m->velocity);
        if (spd>cap_start)
          m->iq_command*=FOC_Clamp((FOC_TWO_PI*3.0f-spd)/FOC_TWO_PI,0.0f,1.0f);
      }
      uint32_t saved = Lock();
      m->observed_command = m->speed_command;
      m->observed_request = iq * (float)m->direction;
      m->iq_target = m->iq_command * (float)m->direction;
      Unlock(saved);
    }
  }
}

/* ==== 6. 20 kHz Fast FOC Current ISR & Telemetry Getters ==== */

void TorqueControl_CurrentSample(uint8_t index, int16_t ia_ma, int16_t ib_ma)
{
  if (index == 0U || index > 2U) return;
  uint32_t start_cycle = DWT->CYCCNT;
  Motor *m = &motors[index - 1U];
  m->adc_tick = HAL_GetTick();
  foc_current_samples[index - 1U]++;
  float ia = (float)ia_ma * 0.001f, ib = (float)ib_ma * 0.001f;
  m->ia = ia;
  m->ib = ib;
  if (!TorqueControl_IsActive() && !OpenLoopMotor_IsRunning(1U) &&
      !OpenLoopMotor_IsRunning(2U)) return;
  if (fabsf(ia) > FOC_PHASE_TRIP_A || fabsf(ib) > FOC_PHASE_TRIP_A ||
      fabsf(ia + ib) > FOC_PHASE_TRIP_A)
  {
    Disable(TORQUE_CONTROL_FAULT_OVERCURRENT);
    return;
  }
  if (!TorqueControl_IsActive()) return;
  if (state == TORQUE_CONTROL_ALIGNING && alignment_sample_enable)
  {
    m->align_sum_ia_ma += ia_ma;
    m->align_sum_ib_ma += ib_ma;
    m->align_samples++;
  }
  float angle = (state == TORQUE_CONTROL_ALIGNING) ? alignment_angle : m->angle;
  if (state == TORQUE_CONTROL_RUNNING)
  {
    float age = (float)(uint32_t)(DWT->CYCCNT - m->angle_cycle) / (float)SystemCoreClock;
    angle += m->electrical_velocity * age;
  }
  float sine, cosine;
  FOC_SinCos(angle, &sine, &cosine);
  FOC_DQ measured = FOC_ClarkePark(ia, ib, sine, cosine);
  float filter = m->current_dt / (FOC_CURRENT_FILTER_S + m->current_dt);
  m->id += filter * (measured.d - m->id);
  m->iq += filter * (measured.q - m->iq);
  FOC_DQ voltage;
  if (state == TORQUE_CONTROL_ALIGNING)
  {
    uint8_t apply = route_active ? (uint8_t)(route_applied && index == route_pwm) :
      (uint8_t)(alignment_stage != 3U &&
      (alignment_stage != ALIGN_OWNER_M1 || index == 1U) &&
      (alignment_stage != ALIGN_OWNER_M2 || index == 2U));
    voltage = (FOC_DQ){apply ? FOC_ALIGN_VOLTAGE : 0.0f, 0.0f};
  }
  else
  {
    voltage.d = FOC_PIUpdate(&m->d_pi, -m->id, m->current_dt, FOC_VOLTAGE_LIMIT);
    voltage.q = FOC_PIUpdate(&m->q_pi, m->iq_target - m->iq, m->current_dt, FOC_VOLTAGE_LIMIT);
    /* Smooth the 1 kHz speed updates before adding signed back EMF.
     * Apply the existing vector clamp and anti-windup to the combined command. */
    float emf = m->electrical_velocity * (FOC_PM_FLUX_WB / bus_voltage_v);
    m->emf_duty += m->current_dt / (0.0005f + m->current_dt) * (emf - m->emf_duty);
    voltage.q += m->emf_duty;
    FOC_DQ limited = voltage;
    FOC_LimitVector(&limited, FOC_VOLTAGE_LIMIT);
    if (limited.d != voltage.d || limited.q != voltage.q)
    {
      m->d_pi.integral = FOC_Clamp(m->d_pi.integral + (limited.d - voltage.d),
                                   -FOC_VOLTAGE_LIMIT, FOC_VOLTAGE_LIMIT);
      m->q_pi.integral = FOC_Clamp(m->q_pi.integral + (limited.q - voltage.q),
                                   -FOC_VOLTAGE_LIMIT, FOC_VOLTAGE_LIMIT);
      m->d_pi.previous_error = 0.0f;
      m->q_pi.previous_error = 0.0f;
    }
    voltage = limited;
  }
  WriteDuty(m, FOC_Modulate(voltage, sine, cosine));
  if (state == TORQUE_CONTROL_RUNNING)
  {
    FOC_TraceFrame frame = {.cycle = DWT->CYCCNT, .ia = ia, .ib = ib,
      .id = m->id, .iq = m->iq, .iq_target = m->iq_target,
      .vd = voltage.d, .vq = voltage.q, .angle = angle};
    if (mode == TORQUE_CONTROL_MODE_DIRECT)
    {
      for (uint8_t p=0U; p<3U; ++p) frame.payload.pwm.compare[p] = m->command_compare[p];
    }
    else
    {
      frame.payload.outer.velocity_mrad_s = (int16_t)FOC_Clamp(m->observed_velocity*1000.0f,-32767.0f,32767.0f);
      frame.payload.outer.command_mrad_s = (int16_t)FOC_Clamp(m->observed_command*1000.0f,-32767.0f,32767.0f);
      frame.payload.outer.request_ma = (int16_t)(m->observed_request*1000.0f);
      frame.payload.outer.encoder_us_flags = (uint16_t)(FOC_TRACE_OUTER_FLAG | m->observed_encoder_us);
    }
    uint32_t now = HAL_GetTick();
    /* Sample until the pulse deadline, independent of UI stop latency.
     * Disable() still records the actual stop/fault state. */
    if (!pulse_test || now-run_tick < PULSE_END_MS) FOC_TracePush(index, &frame);
    if (now - run_tick >= FOC_TRACKING_BLANK_MS &&
        (fabsf(m->id) > FOC_TRACKING_ERROR_A || fabsf(m->iq_target - m->iq) > FOC_TRACKING_ERROR_A))
    {
      if (!m->tracking_pending) { m->tracking_pending = 1U; m->tracking_tick = now; }
      else if (now - m->tracking_tick >= FOC_TRACKING_CONFIRM_MS)
        Disable(TORQUE_CONTROL_FAULT_CURRENT_TRACKING);
    }
    else m->tracking_pending = 0U;
  }
  uint32_t cycles = DWT->CYCCNT - start_cycle;
  if (cycles > foc_current_max_cycles) foc_current_max_cycles = cycles;
}

void TorqueControl_Tick1ms(void)
{
  uint32_t saved = Lock();
  uint32_t now = HAL_GetTick();
  uint8_t closed = TorqueControl_IsActive();
  if (closed || OpenLoopMotor_IsRunning(1U) || OpenLoopMotor_IsRunning(2U))
  {
    if (!acquisition_ready || now - motors[0].adc_tick >= FOC_ADC_TIMEOUT_MS ||
        now - motors[1].adc_tick >= FOC_ADC_TIMEOUT_MS) Disable(TORQUE_CONTROL_FAULT_ADC);
    else if (closed && (now - motors[0].encoder_tick >= FOC_ENCODER_TIMEOUT_MS ||
                       now - motors[1].encoder_tick >= FOC_ENCODER_TIMEOUT_MS))
      Disable(TORQUE_CONTROL_FAULT_ENCODER);
    else if (now - foreground_tick >= FOC_FOREGROUND_TIMEOUT_MS)
      Disable(TORQUE_CONTROL_FAULT_SCHEDULER);
  }
  Unlock(saved);
}

float TorqueControl_ExpectedSampleHz(void) { return 1.0f / motors[0].current_dt; }
void TorqueControl_CheckAdcDeadline(uint32_t cycles)
{
  if (cycles > foc_adc_irq_max_cycles) foc_adc_irq_max_cycles = cycles;
  /* Combined ADC1+ADC2 handler must leave time for the other interrupts. */
  if (TorqueControl_IsActive() &&
      cycles > (uint32_t)(0.8f * motors[0].current_dt * (float)SystemCoreClock))
    Disable(TORQUE_CONTROL_FAULT_SCHEDULER);
}

void TorqueControl_SetTarget(int16_t ma)
{
  target_ma = (int16_t)FOC_Clamp((float)ma, -FOC_CURRENT_LIMIT_A * 1000.0f,
                                FOC_CURRENT_LIMIT_A * 1000.0f);
}
void TorqueControl_AdjustTarget(int16_t delta)
{
  int32_t candidate = (int32_t)target_ma + delta;
  TorqueControl_SetTarget((int16_t)FOC_Clamp((float)candidate, -32767.0f, 32767.0f));
}
int16_t TorqueControl_GetTarget(void) { return target_ma; }
void TorqueControl_GetAlignDiagnostic(TorqueControl_AlignDiagnostic_t *out)
{
  if (out == NULL) return;
  /* This record is produced and consumed in foreground, never by the ISR. */
  *out = alignment_diagnostic;
}
void TorqueControl_GetOwnerDiagnostic(TorqueControl_OwnerDiagnostic_t *out)
{
  if (out != NULL) *out = owner_diagnostic;
}
uint8_t TorqueControl_GetRouteMask(void) { return route_mask; }
void TorqueControl_GetSpeedDiagnostic(TorqueControl_SpeedDiagnostic_t *out)
{
  if (out == NULL) return;
  float target, velocity[2], command[2], request[2], applied[2], integral[2];
  uint32_t saved = Lock();
  target = target_velocity;
  for (uint8_t i=0U; i<2U; ++i)
  {
    Motor *m = &motors[i];
    velocity[i] = m->observed_velocity;
    command[i] = m->observed_command;
    request[i] = m->observed_request;
    applied[i] = m->iq_target;
    integral[i] = m->speed_pi.integral * (float)m->direction;
    out->encoder_update_us[i] = m->observed_encoder_us;
  }
  Unlock(saved);
  out->requested_rpm_milli = (int32_t)lroundf(target*(60000.0f/FOC_TWO_PI));
  for (uint8_t i=0U; i<2U; ++i)
  {
    out->velocity_rpm_milli[i] = (int32_t)lroundf(velocity[i]*(60000.0f/FOC_TWO_PI));
    out->command_rpm_milli[i] = (int32_t)lroundf(command[i]*(60000.0f/FOC_TWO_PI));
    out->request_ma[i] = (int16_t)lroundf(request[i]*1000.0f);
    out->target_ma[i] = (int16_t)lroundf(applied[i]*1000.0f);
    out->integral_ma[i] = (int16_t)lroundf(integral[i]*1000.0f);
  }
}
uint8_t TorqueControl_GetRouteRecord(uint8_t row, TorqueControl_RouteRecord_t *out)
{
  if (row >= FOC_ROUTE_CASES || out == NULL || !(route_mask & (1U << row))) return 0U;
  *out = route_records[row];
  return 1U;
}
int16_t TorqueControl_GetEffectiveTarget(uint8_t i)
{
  return (i > 0U && i <= 2U) ? (int16_t)(motors[i-1U].iq_target *
                                        (float)motors[i-1U].direction * 1000.0f) : 0;
}
int16_t TorqueControl_GetIq(uint8_t i)
{
  return (i > 0U && i <= 2U) ? (int16_t)(motors[i-1U].iq * 1000.0f) : 0;
}
int16_t TorqueControl_GetId(uint8_t i)
{
  return (i > 0U && i <= 2U) ? (int16_t)(motors[i-1U].id * 1000.0f) : 0;
}
float TorqueControl_GetPosition(uint8_t i) { return (i > 0U && i <= 2U) ? motors[i-1U].position : 0.0f; }
float TorqueControl_GetVelocity(uint8_t i) { return (i > 0U && i <= 2U) ? motors[i-1U].velocity : 0.0f; }
uint8_t TorqueControl_PositionSettled(void) { return position_settled; }
TorqueControl_State_t TorqueControl_GetState(void) { return state; }
TorqueControl_Mode_t TorqueControl_GetMode(void)
{
  return (OpenLoopMotor_IsRunning(1U) || OpenLoopMotor_IsRunning(2U))
          ? TORQUE_CONTROL_MODE_OPENLOOP : mode;
}
uint8_t TorqueControl_IsActive(void)
{
  return (uint8_t)(state == TORQUE_CONTROL_ALIGNING || state == TORQUE_CONTROL_RUNNING);
}
