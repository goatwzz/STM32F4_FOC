#include "foc_hal_mock.h"
#include "foc_math.h"
#include "foc_config.h"
#include "foc_current_sense.h"
#include "fixtures/current_mapping_capture.h"
#include "foc_trace.h"
#include "motor_pwm.h"
#include "motor_enable.h"
#include "torque_control.h"
#include "open_loop_motor.h"
#include "motor_ui.h"
#include "foc_trial.h"
#include "st7789.h"
#include <string.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

MockCoreDebug mock_core;
MockDWT mock_dwt;
MockRCC mock_rcc = {0x8000U};
GPIO_TypeDef mock_gpio;
uint32_t mock_tick, mock_primask, SystemCoreClock = 168000000U;
void (*mock_pending_irq)(void);
static MockTimRegisters tim1_registers, tim8_registers;
static MockTimRegisters tim3_registers;
TIM_HandleTypeDef htim3 = {.arr = 1000U, .Instance = &tim3_registers};
static uint16_t spi_max_size, spi_last_size;
static uint8_t spi_last[512], spi_fail;
static uint32_t spi_calls;
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, uint8_t *data, uint16_t size, uint32_t timeout)
{
  (void)spi;
  assert(timeout == 1U && size <= sizeof(spi_last));
  if (size > spi_max_size) spi_max_size = size;
  spi_last_size = size;
  memcpy(spi_last, data, size);
  spi_calls++;
  return spi_fail ? HAL_ERROR : HAL_OK;
}
unsigned mock_pwm_fail_at;
int mock_update_after_channel = -1;
TIM_HandleTypeDef htim1 = {.arr = 4199U, .Instance = &tim1_registers}, htim8 = {.arr = 4199U, .Instance = &tim8_registers};
#define TEST_ALIGN_SENSE_END (FOC_OWNER_TOTAL_MS + FOC_ALIGN_HOLD_MS + FOC_ALIGN_SWEEP_MS + FOC_ALIGN_SETTLE_MS)
#define TEST_ALIGN_MS (TEST_ALIGN_SENSE_END + FOC_ALIGN_RELEASE_MS)
#define TEST_ALIGN_COUNTS (16384U * FOC_ALIGN_TURNS / 7U)
#define TEST_ALIGNED_RAW1 ((8000U + 16384U - TEST_ALIGN_COUNTS) & 0x3fffU)
#define TEST_ALIGNED_RAW2 ((8000U + TEST_ALIGN_COUNTS) & 0x3fffU)
static unsigned tests;
static int sample_polarity = 1;
static int sample_pattern[2]; /* 1=no response, 2=B polarity wrong */
static uint8_t sample_endpoint_glitch;
static float encoder2_sweep_scale = 1.0f;
static uint8_t sample_owner_swap;
static uint8_t sample_enable_swap, sample_power_off;
#define CHECK(v) do { assert(v); ++tests; } while (0)
static void near(float actual, float expected, float tolerance)
{
  CHECK(fabsf(actual - expected) < tolerance);
}
static void reset(void)
{
  TorqueControl_Stop();
  mock_tick = 0U;
  OpenLoopMotor_Init();
  TorqueControl_Init();
  TorqueControl_SetAcquisitionReady(1U);
  sample_polarity = 1;
  sample_pattern[0] = sample_pattern[1] = 0;
  sample_endpoint_glitch = 0U;
  encoder2_sweep_scale = 1.0f;
  sample_owner_swap = 0U;
  sample_enable_swap = sample_power_off = 0U;
}
static void sample(void)
{
  TIM_HandleTypeDef *timers[2] = {&htim1, &htim8};
  for (unsigned i = 0; i < 2; ++i)
  {
    int16_t ia = 0, ib = 0;
    unsigned source = sample_owner_swap ? 1U-i : i;
    /* Independent fixture from measured hardware: PWM1 requires PC4,
     * PWM2 requires PD15. Do not derive the plant wiring from configuration. */
    unsigned enable = sample_enable_swap ? source : 1U-source;
    if (!sample_power_off && TorqueControl_GetState() == TORQUE_CONTROL_ALIGNING &&
        (mock_gpio.pins & (1U << enable)))
    {
      float a = (float)timers[source]->ccr[0] / 4200.0f;
      float b = (float)timers[source]->ccr[1] / 4200.0f;
      float c = (float)timers[source]->ccr[2] / 4200.0f;
      float alpha = (2.0f * a - b - c) / 3.0f;
      float beta = (b - c) * 0.57735026919f;
      float norm = hypotf(alpha, beta);
      if (norm > 0.001f)
      {
        ia = (int16_t)(100.0f * alpha / norm);
        ib = (int16_t)(100.0f * (-0.5f * alpha + 0.86602540378f * beta) / norm);
      }
    }
    if (mock_tick >= FOC_OWNER_TOTAL_MS && sample_pattern[i] == 1) ia = ib = 0;
    if (sample_pattern[i] == 2) ib = (int16_t)-ib;
    if (sample_endpoint_glitch == i + 1U && mock_tick == TEST_ALIGN_SENSE_END)
      ia = ib = 200; /* Below overcurrent threshold, but large cross-axis endpoint noise. */
    TorqueControl_CurrentSample((uint8_t)(i + 1U),
                                (int16_t)(ia * sample_polarity), (int16_t)(ib * sample_polarity));
  }
}
static void tick(uint16_t raw1, uint16_t raw2, uint8_t valid)
{
  ++mock_tick;
  mock_dwt.CYCCNT += 168000U;
  sample();
  TorqueControl_Process(mock_tick, raw1, raw2, valid, 0, 0);
  TorqueControl_Tick1ms();
}
/* Prescribed encoder movement tests real startup state machine, including
 * opposite physical encoder directions. This is not a motor dynamics model. */
static void align(uint8_t moving)
{
  for (unsigned ms = 1; ms <= TEST_ALIGN_MS + 2U; ++ms)
  {
    float fraction = FOC_Clamp(((float)ms - FOC_OWNER_TOTAL_MS - FOC_ALIGN_HOLD_MS) /
                               FOC_ALIGN_SWEEP_MS, 0.0f, 1.0f);
    uint16_t delta = moving ? (uint16_t)(fraction * ((float)FOC_ALIGN_TURNS * 16384.0f / 7.0f)) : 0U;
    uint16_t delta2 = (uint16_t)((float)delta * encoder2_sweep_scale);
    tick((uint16_t)((8000U - delta) & 0x3fffU), (uint16_t)((8000U + delta2) & 0x3fffU), 3U);
  }
}
static void test_math(void)
{
  CHECK(FOC_EncoderDelta(2U, 16382U) == 4);
  CHECK(FOC_EncoderDelta(16382U, 2U) == -4);
  near(FOC_Wrap(-0.25f), FOC_TWO_PI - 0.25f, 1e-5f);
  for (int i = 0; i < 720; ++i)
  {
    float theta = i * FOC_PI / 180.0f;
    float sine = sinf(theta), cosine = cosf(theta);
    float alpha = 0.12f * cosine - 0.08f * sine;
    float beta = 0.12f * sine + 0.08f * cosine;
    FOC_DQ dq = FOC_ClarkePark(alpha, -0.5f * alpha + 0.86602540378f * beta, sine, cosine);
    near(dq.d, 0.12f, 1e-5f);
    near(dq.q, 0.08f, 1e-5f);
    FOC_Duty duty = FOC_Modulate((FOC_DQ){0.12f, 0.08f}, sine, cosine);
    CHECK(duty.a >= 0.02f && duty.a <= 0.98f && duty.b >= 0.02f && duty.b <= 0.98f &&
          duty.c >= 0.02f && duty.c <= 0.98f);
    /* Common-mode injection must preserve commanded line voltages. */
    near(duty.a - duty.b, 1.5f * alpha - 0.86602540378f * beta, 1e-5f);
  }
  FOC_DQ saturated = {3.0f, 4.0f};
  FOC_LimitVector(&saturated, 0.075f);
  near(hypotf(saturated.d, saturated.q), 0.075f, 1e-6f);
  FOC_PIController pi = {0.2f, 10.0f, 0, 0};
  for (int i = 0; i < 10000; ++i) FOC_PIUpdate(&pi, 100.0f, 0.001f, 1.0f);
  CHECK(fabsf(pi.integral) < 1e-5f);
  near(FOC_PIUpdate(&pi, -1.0f, 0.001f, 1.0f), -0.205f, 1e-5f);
  near(FOC_PIUpdate(&pi, -0.5f, 0.001f, 1.0f), -0.1125f, 1e-5f);
  near(FOC_Slew(2.0f, 0.0f, 10.0f, 0.005f), 0.05f, 1e-5f);
}
static void test_measured_current_mapping(void)
{
  double agreement = 0.0;
  unsigned count = 0;
  for (unsigned i = 0; i < sizeof(current_mapping_capture) / sizeof(current_mapping_capture[0]); ++i)
  {
    const int16_t *ch = current_mapping_capture[i];
    float a1 = ch[FOC_CurrentAdcIndex(0U)], b1 = ch[FOC_CurrentAdcIndex(1U)];
    float a2 = ch[FOC_CurrentAdcIndex(2U)], b2 = ch[FOC_CurrentAdcIndex(3U)];
    float beta1 = (a1 + 2.0f * b1) * 0.57735026919f;
    float beta2 = (a2 + 2.0f * b2) * 0.57735026919f;
    float norm1 = hypotf(a1, beta1), norm2 = hypotf(a2, beta2);
    if (norm1 < 20.0f || norm2 < 20.0f) continue;
    /* Both motors receive the same stator-field command; after phase mapping,
     * measured current vectors should agree throughout the captured sweep. */
    agreement += (a1 * a2 + beta1 * beta2) / (norm1 * norm2);
    ++count;
  }
  CHECK(count >= 15U);
  CHECK(agreement / count > 0.98);
  const int16_t fixed_alpha[4] = {-31, 66, 64, -37};
  /* The historical trace's ADC1 group belongs to PWM motor 2. */
  FOC_DQ corrected = FOC_ClarkePark(fixed_alpha[FOC_CurrentAdcIndex(2)],
                                    fixed_alpha[FOC_CurrentAdcIndex(3)], 0.0f, 1.0f);
  near(corrected.d, 66.0f, 0.01f);
  near(corrected.q, 2.309401f, 0.01f);
}
static void test_motor_ownership(void)
{
  /* Physical wiring fixture: ADC1=(M2 B,A), ADC2=(M1 A,B), after polarity.
   * Distinct currents are necessary: equal excitation hides crossed groups. */
  const int16_t physical[4] = {-40,80,120,-60};
  CHECK(FOC_CurrentMotorFromAdcGroup(0U) == 2U);
  CHECK(FOC_CurrentMotorFromAdcGroup(1U) == 1U);
  CHECK(physical[FOC_CurrentAdcIndex(0U)] == 120);
  CHECK(physical[FOC_CurrentAdcIndex(1U)] == -60);
  CHECK(physical[FOC_CurrentAdcIndex(2U)] == 80);
  CHECK(physical[FOC_CurrentAdcIndex(3U)] == -40);
  reset();
  CHECK(TorqueControl_Start(8000,8000));
  CHECK((mock_gpio.pins & 3U) == 2U);
  for (unsigned i=0; i<FOC_OWNER_HOLD_MS; ++i) tick(8000,8000,3U);
  CHECK((mock_gpio.pins & 3U) == 1U);
  for (unsigned i=0; i<FOC_OWNER_HOLD_MS; ++i) tick(8000,8000,3U);
  TorqueControl_OwnerDiagnostic_t d;
  TorqueControl_GetOwnerDiagnostic(&d);
  CHECK(d.checked_mask == 3U && d.failed_pwm == 0U);
  CHECK(d.norm_ma[0][0] > 90 && d.norm_ma[0][1] < 5);
  CHECK(d.norm_ma[1][1] > 90 && d.norm_ma[1][0] < 5);
  CHECK((mock_gpio.pins & 3U) == 3U);
  CHECK(TorqueControl_GetRouteMask() == 0U); /* Correct routing needs no fallback. */
  reset();
  sample_owner_swap = 1U;
  CHECK(TorqueControl_Start(8000,8000));
  align(1U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_MOTOR_MAP);
  TorqueControl_GetOwnerDiagnostic(&d);
  CHECK(d.failed_pwm == 1U && d.checked_mask == 1U);
  CHECK(d.norm_ma[0][0] < 5 && d.norm_ma[0][1] > 90);
  CHECK((mock_gpio.pins & 3U) == 0U);
}
static void test_measured_enable_route(void)
{
  CHECK(MotorEnable_PhysicalPin(0U) == M1_ENABLE_Pin);
  CHECK(MotorEnable_PhysicalPin(1U) == M2_ENABLE_Pin);
  CHECK(MotorEnable_PinForMotor(1U) == M2_ENABLE_Pin);
  CHECK(MotorEnable_PinForMotor(2U) == M1_ENABLE_Pin);
  reset();
  OpenLoopMotor_SetTargetRpm(20);
  OpenLoopMotor_Start(1U);
  CHECK((mock_gpio.pins & 3U) == 2U); /* TIM1 -> physical PC4. */
  OpenLoopMotor_StopAll();
  CHECK((mock_gpio.pins & 3U) == 0U);
  OpenLoopMotor_Start(2U);
  CHECK((mock_gpio.pins & 3U) == 1U); /* TIM8 -> physical PD15. */
  OpenLoopMotor_StopAll();
  CHECK((mock_gpio.pins & 3U) == 0U);
}
static void test_pwm_preload_group(void)
{
  htim1.Instance->CR1 = 0U;
  MotorPWM_WriteCompare(&htim1,1000,2000,3000);
  Mock_TimerUpdate(&htim1);
  mock_update_after_channel = 0; /* hardware UEV in the middle of three CPU stores */
  MotorPWM_WriteCompare(&htim1,1100,2100,3100);
  CHECK(htim1.active[0] == 1000 && htim1.active[1] == 2000 && htim1.active[2] == 3000);
  Mock_TimerUpdate(&htim1);
  CHECK(htim1.active[0] == 1100 && htim1.active[1] == 2100 && htim1.active[2] == 3100);
  htim1.Instance->CR1 = TIM_CR1_UDIS;
  MotorPWM_WriteCompare(&htim1,1200,2200,3200);
  CHECK(htim1.Instance->CR1 == TIM_CR1_UDIS);
  htim1.Instance->CR1 = 0;
  mock_update_after_channel = -1;
}
static void test_wiring_matrix(void)
{
  reset();
  sample_enable_swap = 1U; /* Simulate a mismatch against the now-correct software route. */
  CHECK(TorqueControl_Start(8000,8000));
  align(1U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_MOTOR_MAP);
  CHECK((mock_gpio.pins & 3U) == 0U);
  CHECK(TorqueControl_GetRouteMask() == 63U);
  const int16_t expected[6][2] = {{0,100},{0,0},{0,100},{0,0},{100,0},{100,0}};
  for (uint8_t row=0U; row<6U; ++row)
  {
    TorqueControl_RouteRecord_t r;
    CHECK(TorqueControl_GetRouteRecord(row,&r));
    CHECK(r.pwm == row/3U+1U);
    CHECK(r.enable_mask == row%3U+1U && r.enable_readback == r.enable_mask);
    near(r.norm_ma[0],expected[row][0],2.0f);
    near(r.norm_ma[1],expected[row][1],2.0f);
    CHECK(r.samples[0] >= 40U && r.samples[1] >= 40U);
    CHECK(r.compare[0] > r.compare[1] && r.compare[1] == r.compare[2]);
  }
  TorqueControl_Stop();
  CHECK(TorqueControl_GetRouteMask() == 63U); /* Evidence survives acknowledgement. */
  reset();
  sample_power_off = 1U;
  CHECK(TorqueControl_Start(8000,8000));
  align(1U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_MOTOR_MAP);
  CHECK(TorqueControl_GetRouteMask() == 63U);
  for (uint8_t row=0U; row<6U; ++row)
  {
    TorqueControl_RouteRecord_t r;
    CHECK(TorqueControl_GetRouteRecord(row,&r));
    CHECK(r.norm_ma[0] == 0 && r.norm_ma[1] == 0);
  }
  reset();
  sample_enable_swap = 1U;
  CHECK(TorqueControl_Start(8000,8000));
  for (unsigned i=0U; i<FOC_OWNER_HOLD_MS+FOC_ROUTE_BLANK_MS+5U; ++i) tick(8000,8000,3U);
  TorqueControl_CurrentSample(1U,1600,0);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERCURRENT);
  CHECK((mock_gpio.pins & 3U) == 0U); /* Diagnostic never suspends overcurrent protection. */
}
static void test_trace_ring(void)
{
  FOC_TraceArm();
  FOC_TraceFrame frame = {0};
  for (unsigned i = 0; i < FOC_TRACE_CAPACITY + 10U; ++i)
  {
    frame.cycle = i;
    frame.id = (float)i;
    FOC_TracePush(1U,&frame);
  }
  CHECK(!FOC_TraceRead(1,0,&frame));
  FOC_TraceFreeze();
  FOC_TraceInfo info = FOC_TraceGetInfo();
  CHECK(info.frozen && info.count[0] == FOC_TRACE_CAPACITY && info.count[1] == 0);
  CHECK(FOC_TraceRead(1,0,&frame) && frame.cycle == 10U);
  CHECK(FOC_TraceRead(1,FOC_TRACE_CAPACITY-1,&frame) && frame.cycle == FOC_TRACE_CAPACITY+9U);
  CHECK(!FOC_TraceRead(1,FOC_TRACE_CAPACITY,&frame));
  CHECK(!FOC_TraceRead(2,0,&frame));
  /* Motor streams have independent divisors; freezing keeps only actual samples. */
  FOC_TraceArmDecimated(4U);
  for (unsigned i=0U; i<10U; ++i)
  {
    frame.cycle = i;
    FOC_TracePush(1U,&frame);
    if (i < 6U) FOC_TracePush(2U,&frame);
  }
  FOC_TraceFreeze();
  info = FOC_TraceGetInfo();
  CHECK(info.count[0] == 2U && info.count[1] == 1U);
  CHECK(FOC_TraceRead(1U,0U,&frame) && frame.cycle == 3U);
  CHECK(FOC_TraceRead(1U,1U,&frame) && frame.cycle == 7U);
  CHECK(FOC_TraceRead(2U,0U,&frame) && frame.cycle == 3U);
  FOC_TracePush(1U,&frame);
  CHECK(FOC_TraceGetInfo().count[0] == 2U);
}
static void test_speed_observation(void)
{
  reset();
  CHECK(TorqueControl_StartSpeed(8000U,8000U,35));
  align(1U);
  /* Healthy stationary encoders distinguish requested speed, actual control
   * feedback and the electrical signs of both PI/limited Iq commands. */
  for (unsigned i=0U; i<2000U; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  TorqueControl_SpeedDiagnostic_t d;
  TorqueControl_GetSpeedDiagnostic(&d);
  CHECK(d.requested_rpm_milli == 35000);
  for (unsigned i=0U; i<2U; ++i)
  {
    CHECK(d.command_rpm_milli[i] == 35000);
    CHECK(abs(d.velocity_rpm_milli[i]) <= 1);
    CHECK(d.encoder_update_us[i] == 1000U);
    CHECK(abs(d.request_ma[i]) <= 100 && abs(d.target_ma[i]) <= 100);
  }
  CHECK(d.request_ma[0] < -50 && d.request_ma[1] > 50);
  CHECK(d.target_ma[0] < -50 && d.target_ma[1] > 50);
  TorqueControl_Stop();
  FOC_TraceInfo info = FOC_TraceGetInfo();
  CHECK(info.frozen && info.count[0] >= 50U && info.count[1] >= 50U);
  for (unsigned i=0U; i<2U; ++i)
  {
    FOC_TraceFrame f;
    CHECK(FOC_TraceRead((uint8_t)(i+1U),(uint16_t)(info.count[i]-1U),&f));
    CHECK((f.payload.outer.encoder_us_flags & FOC_TRACE_OUTER_FLAG) != 0U);
    CHECK((f.payload.outer.encoder_us_flags & ~FOC_TRACE_OUTER_FLAG) == 1000U);
    CHECK(f.payload.outer.velocity_mrad_s == 0 && f.payload.outer.command_mrad_s == 3665);
    CHECK((i == 0U && f.payload.outer.request_ma < -50) ||
          (i == 1U && f.payload.outer.request_ma > 50));
  }
}
static void test_current_plant(void)
{
  /* Fixed rotor RL plant, both dq axes use exactly the production math/PI. */
  FOC_PIController pi = {FOC_CURRENT_KP, FOC_CURRENT_KI, 0, 0};
  float current = 0, dt = 2.0f * 4199.0f / 168000000.0f;
  for (int i = 0; i < 4000; ++i)
  {
    float ref = (i < 2000) ? 0.1f : -0.1f;
    float u = FOC_PIUpdate(&pi, ref - current, dt, FOC_VOLTAGE_LIMIT);
    current += dt * (12.0f * u - FOC_MOTOR_PHASE_R_OHM * current) / FOC_MOTOR_PHASE_L_H;
    CHECK(isfinite(current) && fabsf(current) < 0.2f);
    if (i == 1999) near(current, 0.1f, 1e-4f);
  }
  near(current, -0.1f, 1e-4f);
}
static void test_velocity_actual_timebase(void)
{
  reset();
  mock_dwt.CYCCNT = UINT32_MAX-100000U;
  CHECK(TorqueControl_StartSpeed(8000U,8000U,35));
  align(1U); /* wraps DWT while exercising actual startup/encoder processing */
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  uint16_t raw1 = TEST_ALIGNED_RAW1, raw2 = TEST_ALIGNED_RAW2;
  for (unsigned reverse=0U; reverse<2U; ++reverse)
  {
    for (unsigned i=0U; i<200U; ++i)
    {
      /* Constant true velocity with processing alternating 0.6 / 1.4 ms,
       * while each HAL tick advances 1 ms. A millisecond divisor invents a
       * speed ripple here; the actual-cycle divisor must not. */
      uint32_t us = (i & 1U) ? 1400U : 600U;
      int delta = (i & 1U) ? 14 : 6;
      if (reverse) delta = -delta;
      raw1 = (uint16_t)((raw1+delta)&0x3fffU);
      raw2 = (uint16_t)((raw2+delta)&0x3fffU);
      ++mock_tick;
      mock_dwt.CYCCNT += us*168U;
      sample();
      TorqueControl_Process(mock_tick,raw1,raw2,3U,999,999);
      TorqueControl_Tick1ms();
      if (i >= 180U)
      {
        float expected = (reverse ? -1.0f : 1.0f)*10.0f*(FOC_TWO_PI/16384.0f)/.001f;
        near(TorqueControl_GetVelocity(1U),expected,.0001f);
        near(TorqueControl_GetVelocity(2U),expected,.0001f);
      }
    }
    CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  }
  reset();
  CHECK(TorqueControl_StartSpeed(8000U,8000U,0));
  align(1U);
  for (unsigned i=0U; i<FOC_ENCODER_TIMEOUT_MS+1U; ++i)
  {
    ++mock_tick;
    sample(); /* DWT stopped: zero elapsed cycles must not divide or refresh data. */
    TorqueControl_Process(mock_tick,TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3U,0,0);
    TorqueControl_Tick1ms();
  }
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ENCODER);
  CHECK((mock_gpio.pins & 3U) == 0U);
}
static void test_outer_and_direct_current_rates(void)
{
  reset();
  TorqueControl_SetTarget(100);
  CHECK(TorqueControl_Start(8000U,8000U));
  align(1U);
  TorqueControl_SpeedDiagnostic_t previous, current;
  TorqueControl_GetSpeedDiagnostic(&previous);
  for (unsigned step=0U; step<4U; ++step)
  {
    for (unsigned ms=0U; ms<5U; ++ms) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3U);
    TorqueControl_GetSpeedDiagnostic(&current);
    for (unsigned m=0U; m<2U; ++m)
    {
      CHECK(abs(current.target_ma[m]-previous.target_ma[m]) <= 1);
      CHECK(abs(current.target_ma[m]) < 10); /* retain the 0.20 A/s direct ramp */
    }
    previous = current;
  }
  reset();
  CHECK(TorqueControl_StartSpeed(8000U,8000U,0));
  align(1U);
  TorqueControl_GetSpeedDiagnostic(&previous);
  uint8_t used_outer_authority = 0U;
  for (unsigned step=0U; step<4U; ++step)
  {
    for (unsigned ms=0U; ms<5U; ++ms)
    {
      unsigned delta = 20U*(step*5U+ms+1U);
      tick((uint16_t)((TEST_ALIGNED_RAW1+delta)&0x3fffU),
           (uint16_t)((TEST_ALIGNED_RAW2+delta)&0x3fffU),3U);
    }
    TorqueControl_GetSpeedDiagnostic(&current);
    for (unsigned m=0U; m<2U; ++m)
    {
      int delta = abs(current.target_ma[m]-previous.target_ma[m]);
      /* The bounded PI output must reach the current loop in this update.
       * A separate slow ramp would delay correction even with healthy Iq. */
      CHECK(abs(current.target_ma[m]-current.request_ma[m]) <= 1);
      CHECK(abs(current.target_ma[m]) <= 100);
      if (delta > 1) used_outer_authority = 1U;
    }
    previous = current;
  }
  CHECK(used_outer_authority);
  CHECK(current.target_ma[0] > 10 && current.target_ma[1] < -10);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* Worst legal sign reversal: the reference ramp cannot clip any pair of
   * +/-current_limit requests, including position-mode deceleration. */
  for (unsigned sign=0U; sign<2U; ++sign)
  {
    float target = sign ? -FOC_CURRENT_LIMIT_A : FOC_CURRENT_LIMIT_A;
    near(FOC_Slew(target,-target,FOC_SPEED_IQ_SLEW_A_PER_S,
                  (float)FOC_SPEED_LOOP_MS*.001f),target,.000001f);
  }
}
static void test_state_machine(void)
{
  reset();
  TorqueControl_SetAcquisitionReady(0U);
  CHECK(!TorqueControl_StartSpeed(8000, 8000, 30));
  OpenLoopMotor_Start(1);
  CHECK(!OpenLoopMotor_IsRunning(1));
  TorqueControl_SetAcquisitionReady(1U);
  CHECK(TorqueControl_StartSpeed(8000, 8000, 30));
  OpenLoopMotor_Start(1);
  CHECK(!OpenLoopMotor_IsRunning(1));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  CHECK(foc_encoder_direction[0] == -1 && foc_encoder_direction[1] == 1);
  CHECK((mock_gpio.pins & 3U) == 3U);
  /* Raw-positive velocity request gives opposite electrical Iq on motor 1. */
  for (int i = 0; i < 100; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  CHECK(TorqueControl_GetEffectiveTarget(1) > 0 && TorqueControl_GetEffectiveTarget(2) > 0);
  CHECK(TorqueControl_GetEffectiveTarget(1) <= 100);
  TorqueControl_CurrentSample(1, 800, 800); /* reconstructed Ic = -1.6 A */
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERCURRENT);
  CHECK((mock_gpio.pins & 3U) == 0U);
  CHECK(!TorqueControl_Start(8000, 8000)); /* fault latch */
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  align(0);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ALIGNMENT);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  for (int i = 0; i < (int)FOC_ENCODER_TIMEOUT_MS + 2; ++i) tick(8000, 8000, 0U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ENCODER);
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  mock_tick += 3U;
  TorqueControl_Tick1ms();
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ADC);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  OpenLoopMotor_Start(1);
  CHECK(OpenLoopMotor_IsRunning(1));
  CHECK(TorqueControl_GetMode() == TORQUE_CONTROL_MODE_OPENLOOP);
  CHECK(!TorqueControl_Start(8000, 8000));
  TorqueControl_CurrentSample(1, 1600, 0);
  CHECK(!OpenLoopMotor_IsRunning(1));
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  CHECK(TorqueControl_StartSpeed(8000, 8000, 0)); /* zero-speed hold allowed */
  align(1);
  for (int i = 0; i < 11; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3U);
  TorqueControl_SetAcquisitionReady(0);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ADC);
  reset();
  sample_polarity = -1;
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_CURRENT_SENSE);
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  TorqueControl_CheckAdcDeadline(8400U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_SCHEDULER);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  OpenLoopMotor_Start(1);
  for (int i = 0; i < (int)FOC_FOREGROUND_TIMEOUT_MS + 1; ++i)
  {
    ++mock_tick;
    sample();
    TorqueControl_Tick1ms(); /* no foreground heartbeat */
  }
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_SCHEDULER);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  OpenLoopMotor_SetTargetRpm(-35);
  OpenLoopMotor_AdjustSpeed(-5);
  CHECK(OpenLoopMotor_GetTargetRpm() == -40);
  OpenLoopMotor_SetTargetRpm(-10);
  OpenLoopMotor_AdjustSpeed(5);
  CHECK(OpenLoopMotor_GetTargetRpm() == 0);
  reset();
  mock_tick = UINT32_MAX - 100U;
  sample();
  CHECK(TorqueControl_StartSpeed(8000, 8000, 0));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  reset();
  near(TorqueControl_ExpectedSampleHz(), 20004.763f, 0.01f);
  mock_tick = 4;
  CHECK(!TorqueControl_Start(8000, 8000));
  OpenLoopMotor_Start(1);
  CHECK(!OpenLoopMotor_IsRunning(1));
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  for (int i = 0; i < 5002; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  TorqueControl_Stop();
  CHECK(!TorqueControl_IsActive());
  reset();
  CHECK(TorqueControl_StartSpeed(8000, 8000, 30));
  align(1);
  for (int i = 1; i <= 100; ++i)
    tick((uint16_t)((TEST_ALIGNED_RAW1 + 150 * i) & 0x3fff), (uint16_t)((TEST_ALIGNED_RAW2 + 150 * i) & 0x3fff), 3);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERSPEED);
  CHECK(TorqueControl_StopAxis()==1);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  CHECK(TorqueControl_StartSpeed(8000, 8000, 30));
  align(1);
  for (int i = 0; i < (int)FOC_ENCODER_TIMEOUT_MS + 2; ++i) tick(((TEST_ALIGNED_RAW1 + 7000U) & 0x3fffU), TEST_ALIGNED_RAW2, 3);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ENCODER);
  reset();
  CHECK(TorqueControl_Start(8000, 8000));
  for (int i = 0; i < 4; ++i)
  {
    ++mock_tick;
    TorqueControl_CurrentSample(1, 0, 0); /* only ADC2 stops */
    TorqueControl_Process(mock_tick, 8000, 8000, 3, 0, 0);
    TorqueControl_Tick1ms();
  }
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ADC);
  reset();
  OpenLoopMotor_SetTargetRpm(20);
  OpenLoopMotor_Start(1);
  for (int i = 0; i < 10001; ++i)
  {
    ++mock_tick;
    sample();
    TorqueControl_Process(mock_tick, 8000, 8000, 3, 0, 0);
    OpenLoopMotor_Tick1ms();
    TorqueControl_Tick1ms();
  }
  CHECK(OpenLoopMotor_IsRunning(1));
  OpenLoopMotor_StopAll();
  CHECK((mock_gpio.pins & 3U) == 0U);
}
static void test_alignment_diagnostics(void)
{
  TorqueControl_AlignDiagnostic_t d;
  reset();
  sample_endpoint_glitch = 1U;
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(d.failed_motor == 0U);
  CHECK(d.reason[0] == TORQUE_ALIGN_SENSE_OK && d.reason[1] == TORQUE_ALIGN_SENSE_OK);
  CHECK(d.samples[0] >= FOC_ALIGN_MIN_SAMPLES && d.samples[1] >= FOC_ALIGN_MIN_SAMPLES);
  CHECK(d.id_ma[0] > 90 && abs(d.iq_ma[0]) < 10);
  reset();
  sample_pattern[1] = 2;
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_CURRENT_SENSE);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(d.failed_motor == 2U);
  CHECK(d.reason[0] == TORQUE_ALIGN_SENSE_OK);
  CHECK(d.reason[1] == TORQUE_ALIGN_SENSE_PHASE);
  CHECK(d.ia_ma[0] > 90 && d.ib_ma[0] < -40); /* M1 evidence not zeroed before M2 check */
  CHECK(d.ia_ma[1] > 90 && d.ib_ma[1] > 40);
  CHECK((mock_gpio.pins & 3U) == 0U);
  TorqueControl_Stop();
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(d.failed_motor == 2U && d.reason[1] == TORQUE_ALIGN_SENSE_PHASE);
  reset();
  sample_pattern[0] = 1;
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(d.failed_motor == 1U && d.reason[0] == TORQUE_ALIGN_SENSE_LOW);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_CURRENT_SENSE);
  reset();
  sample_polarity = -1;
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(d.failed_motor == 1U && d.reason[0] == TORQUE_ALIGN_SENSE_POLARITY);
  CHECK(d.reason[1] == TORQUE_ALIGN_SENSE_POLARITY);
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  encoder2_sweep_scale = 0.5f; /* reproduces the half-travel pattern in the capture */
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ALIGNMENT);
  CHECK(d.travel_failed_motor == 2U);
  CHECK(d.failed_motor == 0U); /* current validity does not bypass travel validation */
  near((float)d.effective_poles_milli[1], 14000.0f, 10.0f);
  CHECK(d.expected_counts[1] == (int16_t)lroundf(16384.0f * FOC_ALIGN_TURNS / 7.0f));
  CHECK((mock_gpio.pins & 3U) == 0U);
  reset();
  encoder2_sweep_scale = 5.0f / 6.0f; /* miss half an electrical turn during a 3-turn scan */
  CHECK(TorqueControl_Start(8000, 8000));
  align(1);
  TorqueControl_GetAlignDiagnostic(&d);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_ALIGNMENT);
  CHECK(d.travel_failed_motor == 2U);
}
static void test_tracking_fault_capture(void)
{
  reset();
  CHECK(TorqueControl_Start(8000,8000));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* Force a persistent -250 mA d measurement with a healthy encoder. The
   * software must command positive Ud, then stop and retain that evidence. */
  for (unsigned ms = 0; ms < 150U && TorqueControl_IsActive(); ++ms)
  {
    ++mock_tick;
    for (unsigned j = 0; j < 20U; ++j)
    {
      mock_dwt.CYCCNT += 8398U;
      TorqueControl_CurrentSample(1U,-300,150);
      TorqueControl_CurrentSample(2U,0,0);
    }
    TorqueControl_Process(mock_tick,TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3U,0,0);
    TorqueControl_Tick1ms();
  }
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_CURRENT_TRACKING);
  CHECK((mock_gpio.pins & 3U) == 0U);
  FOC_TraceInfo info = FOC_TraceGetInfo();
  CHECK(info.frozen && info.count[0] == FOC_TRACE_CAPACITY && info.count[1] == FOC_TRACE_CAPACITY);
  FOC_TraceFrame f;
  CHECK(FOC_TraceRead(1U,(uint16_t)(info.count[0]-1U),&f));
  CHECK(f.id < -.12f && f.vd > .02f);
  CHECK(f.ia < -.2f && f.ib > .1f);
}
static void test_pulse(void)
{
  reset();
  TorqueControl_SetTarget(-50);
  CHECK(TorqueControl_StartPulse(8000,8000,0));
  align(1);
  for (int i=0; i<440; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(1)==0);
  for (int i=0; i<40; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(1)<=-49);
  CHECK(TorqueControl_GetEffectiveTarget(2)<=-49);
  for (int i=0; i<40; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(1)==0);
  TorqueControl_Stop();
  CHECK(TorqueControl_Start(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2));
  for (int i=0; i<50; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(1)<0 && TorqueControl_GetEffectiveTarget(1)>-15);
  TorqueControl_Stop();
  TorqueControl_SetTarget(100);
  CHECK(TorqueControl_StartPulse(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,1));
  for (int i=0; i<480; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(2)==0);
  for (int i=0; i<12; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(1)>=99);
  CHECK(TorqueControl_GetEffectiveTarget(2)>=99);
  for (int i=0; i<16; ++i) tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
  CHECK(TorqueControl_GetEffectiveTarget(2)==0);
  TorqueControl_Stop();
  TorqueControl_SetTarget(25);
}
static void test_position(void)
{
  reset();
  CHECK(TorqueControl_StartPosition(8000, 8000, FOC_TWO_PI));
  align(1);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  for (int i = 1; i <= 4000; ++i)
  {
    int delta = (16384 * i) / 4000;
    tick((uint16_t)((TEST_ALIGNED_RAW1 + delta) & 0x3fff), (uint16_t)((TEST_ALIGNED_RAW2 + delta) & 0x3fff), 3);
  }
  for (int i = 0; i < 1000; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  near(TorqueControl_GetPosition(1), FOC_TWO_PI, 0.002f);
  near(TorqueControl_GetPosition(2), FOC_TWO_PI, 0.002f);
  CHECK(TorqueControl_PositionSettled());
  CHECK(TorqueControl_IsActive()); /* holds after settling */
  for (int i = 0; i < 31000; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  for (int i = 0; i < 20; ++i) tick(((TEST_ALIGNED_RAW1 + 100U) & 0x3fffU), ((TEST_ALIGNED_RAW2 + 100U) & 0x3fffU), 3);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  for (int i = 0; i < 1000; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  CHECK(TorqueControl_PositionSettled());
  TorqueControl_SetPosition(-FOC_TWO_PI);
  CHECK(!TorqueControl_PositionSettled());
  /* A frozen rotor does not count as reaching the new target. */
  for (int i = 0; i < 30002; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  CHECK(!TorqueControl_PositionSettled());
  TorqueControl_Stop();
}
typedef struct { float theta, speed, id, iq; int direction; } Plant;
static Plant plant[2];
static uint64_t plant_step;
static uint8_t prescribed[2];
static float hand_speed[2];
static float plant_static_a, plant_kinetic_a, plant_friction_speed;
static uint16_t plant_raw(unsigned i)
{
  return (uint16_t)(FOC_Wrap(plant[i].theta) * (16384.0f / FOC_TWO_PI));
}
static void plant_reset(void)
{
  reset();
  plant[0] = (Plant){.theta = 1.0f, .direction = -1};
  plant[1] = (Plant){.theta = -1.0f, .direction = 1};
  plant_step = 0;
  plant_static_a = plant_kinetic_a = plant_friction_speed = 0.0f;
}
static void plant_simulate(float seconds, int expect_stop)
{
  const float dt = 2.0f * 4199.0f / 168000000.0f;
  const float flux = 0.0035f, inertia = 3.7e-6f, viscous = 2.0e-5f;
  TIM_HandleTypeDef *timers[2] = {&htim1, &htim8};
  unsigned steps = (unsigned)(seconds / dt);
  for (unsigned step = 0; step < steps; ++step)
  {
    int16_t phase_a[2], phase_b[2];
    uint32_t old_tick = mock_tick;
    ++plant_step;
    mock_tick = (uint32_t)((double)plant_step * dt * 1000.0);
    mock_dwt.CYCCNT += 8398U;
    for (unsigned i = 0; i < 2; ++i)
    {
      Plant *p = &plant[i];
      TIM_HandleTypeDef *timer = timers[i];
      float a = (float)timer->ccr[0] / 4200.0f;
      float b = (float)timer->ccr[1] / 4200.0f;
      float c = (float)timer->ccr[2] / 4200.0f;
      float alpha = 12.0f * (2.0f * a - b - c) / 3.0f;
      float beta = 12.0f * (b - c) * 0.57735026919f;
      /* Fixed measured EN wiring, independent of the implementation map. */
      if (!(mock_gpio.pins & (1U << (1U-i)))) alpha = beta = 0;
      /* Substeps integrate a representative salient-free PMSM plant.
       * Uses user R/L/flux; inertia/friction remain model assumptions. */
      for (unsigned sub = 0; sub < 10; ++sub)
      {
        float angle = p->theta * (float)(p->direction * 7);
        float sn = sinf(angle), cs = cosf(angle);
        float vd = alpha * cs + beta * sn;
        float vq = -alpha * sn + beta * cs;
        float we = p->speed * (float)(p->direction * 7);
        float did = (vd - FOC_MOTOR_PHASE_R_OHM * p->id + we * FOC_MOTOR_PHASE_L_H * p->iq) / FOC_MOTOR_PHASE_L_H;
        float diq = (vq - FOC_MOTOR_PHASE_R_OHM * p->iq - we * (FOC_MOTOR_PHASE_L_H * p->id + flux)) / FOC_MOTOR_PHASE_L_H;
        p->id += did * dt * 0.1f;
        p->iq += diq * dt * 0.1f;
        float torque = (float)p->direction * 1.5f * 7.0f * flux * p->iq;
        float previous_speed = p->speed;
        if (plant_static_a > 0.0f)
        {
          /* An assumed low-speed friction envelope, not an identified motor.
           * Exercise the real PWM/current/encoder/controller path, including
           * alignment under static load, rather than only a standalone PI. */
          float torque_per_a = 1.5f * 7.0f * flux;
          float static_torque = torque_per_a * plant_static_a;
          float ratio = p->speed / plant_friction_speed;
          float friction = torque_per_a * (plant_kinetic_a +
            (plant_static_a-plant_kinetic_a) * expf(-ratio*ratio));
          if (fabsf(p->speed) < 1e-4f && fabsf(torque) <= static_torque) p->speed = 0.0f;
          else
          {
            float sign = copysignf(1.0f, fabsf(p->speed) >= 1e-4f ? p->speed : torque);
            p->speed += (torque - sign*friction - viscous*p->speed) / inertia * dt * 0.1f;
            if (previous_speed*p->speed < 0.0f && fabsf(torque) <= static_torque) p->speed = 0.0f;
          }
        }
        else p->speed += (torque - viscous * p->speed) / inertia * dt * 0.1f;
        if (prescribed[i]) p->speed = hand_speed[i];
        p->theta += p->speed * dt * 0.1f;
      }
      float angle = p->theta * (float)(p->direction * 7);
      float ialpha = p->id * cosf(angle) - p->iq * sinf(angle);
      float ibeta = p->id * sinf(angle) + p->iq * cosf(angle);
      phase_a[i] = (int16_t)lroundf(ialpha * 1000.0f);
      phase_b[i] = (int16_t)lroundf((-0.5f * ialpha + 0.86602540378f * ibeta) * 1000.0f);
    }
    /* Fixture expresses physical ADC wiring, independently of the router. */
    const int16_t physical[4] = {phase_b[1],phase_a[1],phase_a[0],phase_b[0]};
    for (uint8_t group=0; group<2U; ++group)
    {
      uint8_t motor = FOC_CurrentMotorFromAdcGroup(group);
      uint8_t slot = (uint8_t)(2U*(motor-1U));
      TorqueControl_CurrentSample(motor,physical[FOC_CurrentAdcIndex(slot)],
        physical[FOC_CurrentAdcIndex((uint8_t)(slot+1U))]);
    }
    if (old_tick != mock_tick)
    {
      TorqueControl_Process(mock_tick, plant_raw(0), plant_raw(1), 3, 0, 0);
      TorqueControl_Tick1ms();
    }
    if (!TorqueControl_IsActive())
    {
      if (expect_stop) return;
      printf("Plant stopped: state=%d t=%.3f theta=%f,%f speed=%f,%f\n",
        TorqueControl_GetState(), mock_tick * 0.001f, plant[0].theta, plant[1].theta,
        plant[0].speed, plant[1].speed);
      CHECK(TorqueControl_IsActive());
    }
  }
}
static void plant_run(float seconds) { plant_simulate(seconds,0); }
/* Hand drives through the 200 RPM boundary, then releases. Exercise the
 * actual encoder filter, PWM/current simulation and both motor polarities. */
static void test_hand_peaks(void)
{
  const int rates[]={420,500,595,620};
  for (unsigned n=0;n<sizeof(rates)/sizeof(rates[0]);n++) {
    int trip=rates[n]>600;
    for (int mode_id=0;mode_id<2;mode_id++) {
      plant_reset();
      prescribed[0]=prescribed[1]=0;
      CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
      plant_run(TEST_ALIGN_MS*.001f+1.0f);
      TorqueControl_Stop();
      for (unsigned axis=0;axis<(trip?1U:2U);axis++) {
        for (int sign=-1;sign<=1;sign+=2) {
          CHECK(mode_id ? TorqueControl_StartLink(plant_raw(0),plant_raw(1),0,100)
                        : TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
          CHECK(!TorqueControl_PeakMs(axis));
          prescribed[0]=prescribed[1]=1;
          hand_speed[1-axis]=0;
          hand_speed[axis]=sign*350.0f*FOC_TWO_PI/60;
          plant_run(.035f);
          hand_speed[axis]=sign*rates[n]*FOC_TWO_PI/60;
          plant_simulate(.050f,trip);
          unsigned peak=TorqueControl_PeakRpm(axis);
          unsigned duration=TorqueControl_PeakMs(axis);
          printf("Hand test %d mode %d M%u sign %d peak %u duration %u ms state %d\n",
                 rates[n],mode_id,axis+1,sign,peak,duration,TorqueControl_GetState());
          if (trip) {
            CHECK(TorqueControl_GetState()==TORQUE_CONTROL_FAULT_OVERSPEED);
            CHECK(TorqueControl_StopAxis()==axis+1 && !(mock_gpio.pins&3U));
            CHECK(peak>=600);
            break;
          }
          CHECK(peak+1U>=(unsigned)rates[n] && peak<=600 && duration>35);
          CHECK(sign*TorqueControl_GetEffectiveTarget(axis+1)<0);
          hand_speed[axis]=0;
          plant_run(.05f);
          CHECK(TorqueControl_GetState()==TORQUE_CONTROL_RUNNING);
          prescribed[axis]=0;
          plant_run(1.2f);
          float target=mode_id?0.0f:sign*FOC_TWO_PI/6;
          near(TorqueControl_GetPosition(axis+1),target,.05f);
          TorqueControl_Stop();
        }
      }
      prescribed[0]=prescribed[1]=0;
    }
  }
}

static void test_coupled_plant(void)
{
  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
  plant_run(TEST_ALIGN_MS*.001f+1.0f);
  TorqueControl_Stop();
  for (unsigned i=0;i<2;++i) {
    CHECK(TorqueControl_StartLink(plant_raw(0),plant_raw(1),0,75));
    prescribed[i]=1;
    hand_speed[i]=1.0f;
    plant_run(1.0f);
    near(TorqueControl_GetPosition(2-i),1.0f,.06f);
    CHECK(abs(TorqueControl_GetEffectiveTarget(1+i))<15);
    prescribed[1-i]=1;
    hand_speed[1-i]=0;
    plant_run(.15f);
    CHECK(TorqueControl_GetEffectiveTarget(1+i)<=-70);
    CHECK(TorqueControl_GetEffectiveTarget(2-i)>=70);
    plant_run(.35f);
    CHECK(TorqueControl_GetEffectiveTarget(1+i)<=-74);
    CHECK(TorqueControl_GetEffectiveTarget(2-i)>=74);
    hand_speed[i]=0;
    prescribed[1-i]=0;
    plant_run(.6f);
    CHECK(fabsf(plant[1-i].speed)<.15f);
    CHECK(abs(TorqueControl_GetEffectiveTarget(1+i))<5);
    prescribed[i]=0;
    TorqueControl_Stop();
  }
}
static void test_blocked_return(void)
{
  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
  plant_run(TEST_ALIGN_MS*.001f+1.0f);
  TorqueControl_Stop();
  for (unsigned hand=0;hand<2;hand++) for (int mirror=-1;mirror<=1;mirror+=2) {
    unsigned held=1-hand;
    int sign=hand ? -1 : 1;
    CHECK(TorqueControl_StartLink(plant_raw(0),plant_raw(1),0,mirror*100));
    prescribed[0]=prescribed[1]=1;
    hand_speed[hand]=1.0f;
    hand_speed[held]=(float)mirror;
    plant_run(.7f);
    hand_speed[held]=0;
    hand_speed[hand]=sign*2.0f;
    plant_run(1.283f);
    hand_speed[hand]=0;
    plant_run(.25f);
    CHECK(sign*TorqueControl_GetEffectiveTarget(hand+1)<=-99);
    CHECK(mirror*sign*TorqueControl_GetEffectiveTarget(held+1)>=99);
    prescribed[hand]=0;
    plant_run(1.3f);
    float error=TorqueControl_GetPosition(hand+1)-mirror*TorqueControl_GetPosition(held+1);
    printf("Blocked M%u mirror %d: return error %.3f deg, speed %.3f rad/s\n",
           held+1,mirror,error*180.0f/FOC_PI,plant[hand].speed);
    CHECK(fabsf(error)<.035f);
    CHECK(fabsf(plant[hand].speed)<.15f);
    near(TorqueControl_GetPosition(hand+1),.7f,.04f);
    prescribed[held]=0;
    TorqueControl_Stop();
  }
}
static void test_knob_plant(void)
{
  plant_reset();
  CHECK(!TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
  plant_run(TEST_ALIGN_MS*.001f+1.0f);
  TorqueControl_Stop();
  CHECK(TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
  CHECK(TorqueControl_Gear()==2);
  for (unsigned i=0;i<2;i++) {
    int sign=i?-1:1;
    prescribed[i]=1;
    hand_speed[i]=sign;
    plant_run(.16f);
    int resistance=-sign*TorqueControl_GetEffectiveTarget(i+1);
    CHECK(resistance>78 && resistance<=180);
    plant_run(.20f);
    CHECK(TorqueControl_Gear()==2);
    CHECK(sign*TorqueControl_GetEffectiveTarget(i+1)<-80);
    plant_run(.55f);
    CHECK(TorqueControl_Gear()==2+sign);
    prescribed[i]=0;
    plant_run(.7f);
    for (unsigned j=1;j<=2;j++)
      near(TorqueControl_GetPosition(j),sign*FOC_TWO_PI/6.0f,.04f);
    prescribed[i]=1;
    hand_speed[i]=sign;
    plant_run(.24f);
    CHECK(sign*TorqueControl_GetEffectiveTarget(i+1)<=-95);
    CHECK(TorqueControl_Gear()==2+sign);
    prescribed[i]=0;
    plant_run(.7f);
    near(TorqueControl_GetPosition(i+1),sign*FOC_TWO_PI/6.0f,.04f);
    TorqueControl_SetGear(0);
    TorqueControl_SetGear(4);
    CHECK(TorqueControl_Gear()==2+sign);
    TorqueControl_SetGear(2);
    plant_run(.7f);
    for (unsigned j=1;j<=2;j++) near(TorqueControl_GetPosition(j),0,.04f);
  }
  for (unsigned i=0;i<2;i++) {
    int sign=i?-1:1;
    prescribed[i]=1;
    hand_speed[i]=sign*2.0f;
    plant_run(.35f);
    CHECK(TorqueControl_Gear()==2+sign);
    hand_speed[i]=-sign*2.0f;
    plant_run(.15f);
    CHECK(TorqueControl_Gear()==2);
    hand_speed[i]=sign*2.0f;
    plant_run(.90f);
    CHECK(TorqueControl_Gear()==2+sign);
    CHECK(sign*TorqueControl_GetPosition(i+1)>1.2f);
    CHECK(sign*TorqueControl_GetEffectiveTarget(i+1)<-95);
    prescribed[i]=0;
    plant_run(.9f);
    near(TorqueControl_GetPosition(i+1),sign*FOC_TWO_PI/6.0f,.05f);
    TorqueControl_SetGear(2);
    plant_run(.8f);
  }
  prescribed[0]=1;
  hand_speed[0]=2;
  plant_run(1.00f);
  CHECK(TorqueControl_Gear()==3);
  CHECK(TorqueControl_GetEffectiveTarget(1)<-95);
  prescribed[0]=0;
  plant_run(1.0f);
  near(TorqueControl_GetPosition(1),FOC_TWO_PI/6.0f,.06f);
  TorqueControl_Stop();
  for (unsigned i=0;i<2;i++) for (int sign=-1;sign<=1;sign+=2) {
    CHECK(TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
    prescribed[i]=1;
    hand_speed[i]=sign*2.0f;
    plant_run(3.5f);
    CHECK(TorqueControl_Gear()==2+sign);
    CHECK(sign*TorqueControl_GetPosition(i+1)>FOC_PI*(390.0f/180.0f));
    prescribed[i]=0;
    plant_run(1.8f);
    near(TorqueControl_GetPosition(i+1),sign*FOC_TWO_PI/6.0f,.05f);
    TorqueControl_SetGear(2);
    plant_run(.9f);
    near(TorqueControl_GetPosition(i+1),0,.05f);
    TorqueControl_Stop();
  }
}
static void test_knob_effects(void)
{
  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
  plant_run(TEST_ALIGN_MS*.001f+1);
  TorqueControl_Stop();
  CHECK(TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
  uint16_t home1=plant_raw(0),home2=plant_raw(1);
  TorqueControl_KnobSelect(KNOB_TEETH);
  prescribed[0]=1;
  hand_speed[0]=1;
  plant_run(.55f);
  hand_speed[0]=0;
  plant_run(.35f);
  near(TorqueControl_GetPosition(2),FOC_PI/6,.045f);
  hand_speed[0]=-1;
  plant_run(.55f);
  near(TorqueControl_GetPosition(2),FOC_PI/6,.045f);
  hand_speed[0]=1;
  plant_run(.29f);
  hand_speed[0]=0;
  plant_run(.35f);
  near(TorqueControl_GetPosition(2),FOC_PI/4,.045f);
  prescribed[0]=0;
  TorqueControl_AbsoluteHome(home1,home2);
  plant_run(1.f);
  near(TorqueControl_GetPosition(1),0,.04f);
  near(TorqueControl_GetPosition(2),0,.04f);
  TorqueControl_KnobSelect(KNOB_TEETH);
  prescribed[0]=prescribed[1]=1;
  hand_speed[0]=hand_speed[1]=-1;
  plant_run(.32f);
  CHECK(TorqueControl_GetEffectiveTarget(2)>90);
  CHECK(abs(TorqueControl_GetEffectiveTarget(1))<55);
  TorqueControl_KnobSelect(KNOB_FREE);
  plant_run(.3f);
  CHECK(TorqueControl_GetEffectiveTarget(1)==0 && TorqueControl_GetEffectiveTarget(2)==0);
  TorqueControl_KnobSelect(KNOB_SPRING);
  plant_run(.5f);
  int spring=TorqueControl_GetEffectiveTarget(1);
  CHECK(spring>=80 && spring<=100);
  hand_speed[0]=hand_speed[1]=0;
  plant_run(.05f);
  float center=TorqueControl_KnobOrigin(0), rebound=0;
  prescribed[0]=prescribed[1]=0;
  for (unsigned n=0;n<100;n++) {
    plant_run(.005f);
    rebound=fmaxf(rebound,TorqueControl_GetPosition(1)-center);
  }
  printf("Spring first release peak %.2f deg\n",rebound*180.f/FOC_PI);
  CHECK(rebound>.025f);
  prescribed[0]=prescribed[1]=1;
  hand_speed[0]=hand_speed[1]=-1;
  TorqueControl_KnobSelect(KNOB_DAMPED);
  plant_run(.15f);
  TorqueControl_KnobSelect(KNOB_DAMPED_MAX);
  plant_run(.02f);
  CHECK(TorqueControl_GetEffectiveTarget(1)>35);
  /* Release at 100% damping: must settle smoothly with zero limit-cycle buzz. */
  prescribed[0]=prescribed[1]=0;
  plant_run(.8f);
  CHECK(fabsf(plant[0].speed)<0.5f && fabsf(plant[1].speed)<0.5f);
  prescribed[0]=prescribed[1]=1;
  TorqueControl_KnobSelect(KNOB_GLIDE);
  hand_speed[0]=4;
  hand_speed[1]=-4;
  plant_run(.3f);
  prescribed[0]=prescribed[1]=0;
  plant_run(1.0f);
  printf("Coast after release: %.2f %.2f rad/s\n",plant[0].speed,plant[1].speed);
  CHECK(plant[0].speed>1 && plant[1].speed<-1);
  /* Hold both shafts briefly. After release the old speed must not restart. */
  prescribed[0]=prescribed[1]=1;
  hand_speed[0]=hand_speed[1]=0;
  plant_run(.15f);
  CHECK(TorqueControl_GetEffectiveTarget(1)==0 && TorqueControl_GetEffectiveTarget(2)==0);
  prescribed[0]=prescribed[1]=0;
  plant_run(.3f);
  CHECK(fabsf(plant[0].speed)<.2f && fabsf(plant[1].speed)<.2f);
  /* A moving free dial must be captured before the 12 ms push delay. */
  TorqueControl_KnobSelect(KNOB_FREE);
  prescribed[0]=prescribed[1]=1;
  hand_speed[0]=4;
  hand_speed[1]=-4;
  plant_run(.12f);
  TorqueControl_KnobSelect(KNOB_GLIDE);
  hand_speed[0]=hand_speed[1]=0;
  plant_run(.008f);
  CHECK(TorqueControl_GetEffectiveTarget(1)>15);
  CHECK(TorqueControl_GetEffectiveTarget(2)<-15);
  plant_run(.1f);
  CHECK(TorqueControl_GetEffectiveTarget(1)==0 && TorqueControl_GetEffectiveTarget(2)==0);
  prescribed[0]=prescribed[1]=0;
  TorqueControl_KnobSelect(KNOB_HOME);
  plant_run(1.5f);
  for (int i=1;i<=2;i++) near(remainderf(TorqueControl_GetPosition(i),FOC_TWO_PI),0,.04f);
  CHECK(TorqueControl_GetState()==TORQUE_CONTROL_RUNNING);
  TorqueControl_Stop();
}
static void test_demo_range(void)
{
  for (int sign=-1;sign<=1;sign+=2) {
    plant_reset();
    CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),sign*200));
    plant_run(TEST_ALIGN_MS*.001f+3.5f);
    for (unsigned i=0;i<2;i++) {
      near(plant[i].speed,sign*200*FOC_TWO_PI/60,.4f);
      CHECK(TorqueControl_PeakRpm(i)<235);
    }
    TorqueControl_Stop();
    plant_reset();
    TorqueControl_SetTarget(sign*100);
    CHECK(TorqueControl_StartLiveCurrent(plant_raw(0),plant_raw(1)));
    plant_run(TEST_ALIGN_MS*.001f+.5f);
    for (unsigned i=0;i<2;i++) CHECK(TorqueControl_PeakRpm(i)<200);
    TorqueControl_Stop();
    TorqueControl_SetTarget(25);
  }
}
static void test_cascade_plant(void)
{
  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0), plant_raw(1), 35));
  plant_run((float)TEST_ALIGN_MS * 0.001f + 3.0f);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  near(plant[0].speed, 35.0f * FOC_TWO_PI / 60.0f, 0.35f);
  near(plant[1].speed, 35.0f * FOC_TWO_PI / 60.0f, 0.35f);
  TorqueControl_SetSpeedRpm(-35);
  plant_run(3.0f);
  near(plant[0].speed, -35.0f * FOC_TWO_PI / 60.0f, 0.35f);
  near(plant[1].speed, -35.0f * FOC_TWO_PI / 60.0f, 0.35f);
  TorqueControl_SetSpeedRpm(0);
  plant_run(3.0f);
  near(plant[0].speed, 0.0f, 0.25f);
  near(plant[1].speed, 0.0f, 0.25f);
  plant_reset();
  CHECK(TorqueControl_StartPosition(plant_raw(0), plant_raw(1), FOC_TWO_PI));
  plant_run(9.0f);
  CHECK(TorqueControl_PositionSettled());
  near(TorqueControl_GetPosition(1), FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  near(TorqueControl_GetPosition(2), FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  TorqueControl_SetPosition(-FOC_TWO_PI);
  plant_run(9.0f);
  CHECK(TorqueControl_PositionSettled());
  near(TorqueControl_GetPosition(1), -FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  near(TorqueControl_GetPosition(2), -FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  TorqueControl_Stop();
  /* Reposition disabled rotors without changing their encoder/magnet offsets.
   * Exercise cached zero through the real PWM -> PMSM -> current/encoder path. */
  plant[0].theta += .37f;
  plant[1].theta -= .53f;
  for (unsigned i = 0U; i < 2U; ++i)
  {
    plant[i].speed = plant[i].id = plant[i].iq = 0.0f;
    TorqueControl_CurrentSample((uint8_t)(i+1U), 0, 0);
  }
  CHECK(TorqueControl_StartSpeed(plant_raw(0), plant_raw(1), 35));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  CHECK(TorqueControl_LastStartReusedCalibration());
  plant_run(3.0f);
  near(plant[0].speed, 35.0f * FOC_TWO_PI / 60.0f, .35f);
  near(plant[1].speed, 35.0f * FOC_TWO_PI / 60.0f, .35f);
  TorqueControl_Stop();
  /* Switch to relative position while the simulated rotor is still coasting. */
  CHECK(TorqueControl_StartPosition(plant_raw(0), plant_raw(1), FOC_TWO_PI));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  plant_run(4.0f);
  CHECK(TorqueControl_PositionSettled());
  near(TorqueControl_GetPosition(1U), FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  near(TorqueControl_GetPosition(2U), FOC_TWO_PI, FOC_POSITION_TOLERANCE_RAD);
  CHECK(TorqueControl_CalibrationGeneration() == 1U);
  puts("PASS: representative two-motor PMSM simulation: align, +35/-35/0 RPM, +360/-360 degrees");
}
static void test_low_speed_friction_plant(void)
{
  plant_reset();
  plant_static_a = .04f;
  plant_kinetic_a = .01f;
  plant_friction_speed = 4.0f;
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),35));
  plant_run((float)TEST_ALIGN_MS*.001f+6.0f);
  float sum[2] = {0.0f,0.0f}, squared_error[2] = {0.0f,0.0f};
  for (unsigned n=0U; n<200U; ++n)
  {
    plant_run(.01f);
    for (unsigned m=0U; m<2U; ++m)
    {
      float rpm = plant[m].speed*(60.0f/FOC_TWO_PI);
      sum[m] += rpm;
      squared_error[m] += (rpm-35.0f)*(rpm-35.0f);
    }
  }
  for (unsigned m=0U; m<2U; ++m)
  {
    float mean = sum[m]/200.0f, rms = sqrtf(squared_error[m]/200.0f);
    printf("Friction plant M%u mean=%f RPM error_rms=%f RPM\n",m+1U,mean,rms);
    near(mean,35.0f,1.0f);
    CHECK(rms < 3.0f);
  }
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  TorqueControl_Stop();
  CHECK((mock_gpio.pins & 3U) == 0U);
}
static void inject_overcurrent_irq(void) { TorqueControl_CurrentSample(1U, 1600, 0); }
/* Inject at the lock following the two encoder publications. */
static void after_encoder2(void) { mock_pending_irq = inject_overcurrent_irq; }
static void after_encoder1(void) { mock_pending_irq = after_encoder2; }
static void test_bridge_startup(void)
{
  for (unsigned slot=1; slot<=6; ++slot)
  {
    mock_pwm_fail_at = slot;
    reset();
    CHECK(!mock_pwm_fail_at && !TorqueControl_AcquisitionReady());
    CHECK(!TorqueControl_Start(8000,8000));
    OpenLoopMotor_Start(1U);
    OpenLoopMotor_Start(2U);
    CHECK(!MotorUI_IsRunning() && !(mock_gpio.pins & 3U));
  }
  const unsigned ends[] = {FOC_OWNER_HOLD_MS, FOC_OWNER_TOTAL_MS,
                            FOC_OWNER_HOLD_MS + FOC_ROUTE_BLANK_MS};
  for (unsigned k=0; k<3; ++k)
  {
    reset();
    sample_power_off = k == 2;
    CHECK(TorqueControl_Start(8000,8000));
    for (unsigned i=1; i<ends[k]; ++i) tick(8000,8000,3);
    mock_pending_irq = after_encoder1;
    tick(8000,8000,3);
    CHECK(!mock_pending_irq && !mock_primask);
    CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERCURRENT);
    CHECK(!(mock_gpio.pins & 3U));
  }
  reset();
}
static void test_session_calibration(void)
{
  reset();
  CHECK(!TorqueControl_HasCalibration());
  CHECK(TorqueControl_StartSpeed(8000, 8000, 0));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_ALIGNING);
  CHECK(!TorqueControl_ForgetCalibration());
  /* Cancelled sweeps must never become a usable calibration. */
  TorqueControl_Stop();
  CHECK(!TorqueControl_HasCalibration());
  CHECK(TorqueControl_StartSpeed(8000, 8000, 0));
  align(1U);
  CHECK(TorqueControl_HasCalibration());
  CHECK(TorqueControl_CalibrationGeneration() == 1U);
  CHECK(!TorqueControl_LastStartReusedCalibration());
  TorqueControl_Stop();
  CHECK(TorqueControl_HasCalibration());
  /* Hand rotation while disabled is legal: use fresh absolute angle on start,
   * keep electrical zero and direction, reset relative mechanical position. */
  uint16_t moved1 = (TEST_ALIGNED_RAW1 + 257U) & 0x3fffU;
  uint16_t moved2 = (TEST_ALIGNED_RAW2 + 391U) & 0x3fffU;
  sample();
  CHECK(TorqueControl_Start(moved1, moved2));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  CHECK(TorqueControl_LastStartReusedCalibration());
  CHECK(TorqueControl_CalibrationGeneration() == 1U);
  CHECK(foc_encoder_direction[0] == -1 && foc_encoder_direction[1] == 1);
  near(TorqueControl_GetPosition(1U), 0.0f, .00001f);
  near(TorqueControl_GetVelocity(1U), 0.0f, .00001f);
  CHECK((mock_gpio.pins & 3U) == 3U);
  sample();
  TorqueControl_Stop();
  FOC_TraceFrame frame;
  CHECK(FOC_TraceRead(1U, 0U, &frame));
  near(frame.angle, FOC_Wrap(-257.0f * 7.0f * FOC_TWO_PI / 16384.0f), .0001f);
  CHECK(FOC_TraceRead(2U, 0U, &frame));
  near(frame.angle, FOC_Wrap(391.0f * 7.0f * FOC_TWO_PI / 16384.0f), .0001f);
  CHECK(TorqueControl_StartPosition(moved1, moved2, FOC_TWO_PI));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  TorqueControl_Stop();
  CHECK(TorqueControl_StartSpeed(moved1, moved2, 0));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* ADC preemption at Stop entry must latch the fault, not overwrite it with
   * IDLE based on a stale state checked before the interrupt lock. */
  mock_pending_irq = inject_overcurrent_irq;
  TorqueControl_Stop();
  CHECK(mock_pending_irq == NULL && mock_primask == 0U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERCURRENT);
  CHECK(!TorqueControl_HasCalibration());
  CHECK((mock_gpio.pins & 3U) == 0U);
  CHECK(FOC_TraceGetInfo().stop_state == TORQUE_CONTROL_FAULT_OVERCURRENT);
  TorqueControl_Stop();
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_OVERCURRENT);
  CHECK(!TorqueControl_Start(moved1, moved2));
  CHECK(TorqueControl_ClearFault());
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_IDLE);
  CHECK((mock_gpio.pins & 3U) == 0U);
  CHECK(FOC_TraceGetInfo().stop_state == TORQUE_CONTROL_FAULT_OVERCURRENT);
  CHECK(!TorqueControl_ClearFault());
  CHECK(TorqueControl_StartSpeed(8000, 8000, 0));
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_ALIGNING);
  TorqueControl_Stop();
  reset();
  CHECK(!TorqueControl_HasCalibration() && TorqueControl_CalibrationGeneration() == 0U);
}

static void test_ui_transitions(void)
{
  MotorUI ui;
  reset();
  MotorUI_Init(&ui);
  CHECK(ui.page == MOTOR_UI_SPEED && MotorUI_GetStatus(&ui) == MOTOR_UI_READY);
  CHECK(!MotorUI_WantsStart(&ui));
  MotorUI_Key(&ui, 8000, 8000, 0U);
  CHECK(ui.edit == MOTOR_UI_EDIT_SPEED && MotorUI_WantsStart(&ui));
  int16_t original = OpenLoopMotor_GetTargetRpm();
  MotorUI_Rotate(&ui, 1);
  CHECK(OpenLoopMotor_GetTargetRpm() == original - 5);
  MotorUI_Key(&ui, 8000, 8000, 2U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_BLOCKED);
  CHECK(ui.edit == MOTOR_UI_EDIT_SPEED && !MotorUI_IsRunning());
  MotorUI_Tick(&ui);
  CHECK(!MotorUI_IsRunning()); /* Readiness never starts a motor. */
  MotorUI_Key(&ui, 8000, 8000, 0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_CALIBRATING);
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_SPEED && ui.edit == MOTOR_UI_EDIT_NONE);
  align(1U);
  MotorUI_Tick(&ui);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_RUNNING);
  CHECK(!TorqueControl_ForgetCalibration());
  MotorUI_Key(&ui, TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_STOPPED);
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_POSITION && MotorUI_GetStatus(&ui) == MOTOR_UI_READY);
  MotorUI_Key(&ui, TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_RUNNING);
  CHECK(TorqueControl_LastStartReusedCalibration());
  TorqueControl_SetPosition(0.0f);
  for (unsigned i = 0U; i < 600U; ++i) tick(TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 3U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_HOLD);
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_STOPPED);
  MotorUI_Rotate(&ui, 1); MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_TORQUE);
  TorqueControl_SetTarget(25);
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(ui.edit == MOTOR_UI_EDIT_CURRENT);
  original = TorqueControl_GetTarget();
  MotorUI_Rotate(&ui, -1);
  CHECK(TorqueControl_GetTarget() == original + 25);
  MotorUI_Key(&ui, TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_RUNNING);
  TorqueControl_CurrentSample(1U, 1600, 0);
  MotorUI_Tick(&ui);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_FAULT);
  /* Paging cannot clear a fault; one press acknowledges, another edits. */
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_OPENLOOP && MotorUI_GetStatus(&ui) == MOTOR_UI_FAULT);
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(!MotorUI_IsRunning() && ui.edit == MOTOR_UI_EDIT_NONE);
  CHECK(!TorqueControl_HasCalibration());
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(ui.edit == MOTOR_UI_EDIT_SPEED);
  MotorUI_Key(&ui, TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 0U);
  CHECK(OpenLoopMotor_IsRunning(1U) && OpenLoopMotor_IsRunning(2U));
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_OPENLOOP);
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(!MotorUI_IsRunning());
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_CALIBRATE && MotorUI_GetStatus(&ui) == MOTOR_UI_NEEDS_CAL);
  reset(); /* Give the prescribed alignment fixture a fresh clock. */
  MotorUI_Key(&ui, 8000, 8000, 0U);
  CHECK(ui.calibration_only);
  align(1U);
  MotorUI_Tick(&ui);
  CHECK(!MotorUI_IsRunning());
  CHECK(TorqueControl_HasCalibration() && MotorUI_GetStatus(&ui) == MOTOR_UI_CAL_READY);
  /* The CALIBRATE page forces a new full sweep even with a valid cache. */
  MotorUI_Key(&ui, TEST_ALIGNED_RAW1, TEST_ALIGNED_RAW2, 0U);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_ALIGNING);
  CHECK(!TorqueControl_HasCalibration());
  MotorUI_Key(&ui, 0U, 0U, 0U);
  CHECK(!MotorUI_IsRunning() && !TorqueControl_HasCalibration());
  MotorUI_Init(&ui);
  TorqueControl_SetAcquisitionReady(0U);
  CHECK(MotorUI_GetStatus(&ui) == MOTOR_UI_WAIT_ADC);
  MotorUI_Key(&ui, 8000, 8000, 0U);
  MotorUI_Key(&ui, 8000, 8000, 1U);
  CHECK(ui.blocked == 1U);
  TorqueControl_SetAcquisitionReady(1U);
  MotorUI_Tick(&ui);
  CHECK(!ui.blocked && !MotorUI_IsRunning() && ui.edit == MOTOR_UI_EDIT_SPEED);
  /* Rejected core start retains editing so a retry does not toggle modes. */
  mock_tick += 5U;
  MotorUI_Key(&ui, 8000, 8000, 0U);
  CHECK(ui.blocked == 4U && ui.edit == MOTOR_UI_EDIT_SPEED);
  MotorUI_Cancel(&ui);
  CHECK(ui.edit == MOTOR_UI_EDIT_NONE && !ui.blocked && !MotorUI_IsRunning());
  MotorUI_Rotate(&ui, 1);
  CHECK(ui.page == MOTOR_UI_POSITION);
  reset();
}

static void button_wait(unsigned ms, GPIO_PinState pin)
{
  HAL_GPIO_WritePin(KEY3_GPIO_Port, KEY3_Pin, pin);
  for (unsigned i = 0U; i < ms; ++i)
  {
    tick(8000, 8000, 3U);
    OpenLoopMotor_Process();
  }
}
static uint8_t trial_ready(uint16_t *a, uint16_t *b)
{
  *a = TEST_ALIGNED_RAW1;
  *b = TEST_ALIGNED_RAW2;
  return 1;
}
static void trial_command(MotorUI *ui,uint8_t op,uint16_t id,int16_t ma,uint8_t seconds)
{
  uint16_t raw=(uint16_t)ma;
  uint8_t bytes[15]={165,90,op,id>>8,id,raw>>8,raw,seconds,100,100,100,100,100};
  unsigned crc=0;
  for (int j=0;j<13;j++) {
    crc^=(unsigned)bytes[j]<<8;
    for (int bit=0;bit<8;bit++) crc=((crc<<1)^((crc&32768)?0x1021:0))&65535;
  }
  bytes[13]=crc>>8;
  bytes[14]=crc;
  for (int j=0;j<15;j++) Trial_Byte(bytes[j]);
  Trial_Process(ui,0,trial_ready);
}
static void test_current_durations(void)
{
  MotorUI ui;
  MotorUI_Init(&ui);
  reset();
  CHECK(TorqueControl_Start(8000,8000));
  align(1);
  TorqueControl_Stop();
  int previous=TorqueControl_GetTarget();
  const unsigned lengths[]={500,1000,3000,5000,10000,30000,60000,100000,0};
  for (unsigned k=0;k<sizeof(lengths)/sizeof(*lengths);k++) {
    unsigned id=400+k;
    sample();
    trial_command(&ui,k?'j':'i',id,5,k?lengths[k]/1000:5);
    Trial_Process(&ui,0,trial_ready);
    CHECK(Trial_LiveOp()=='i' && Trial_Target()==5);
    trial_command(&ui,'U',id+1,30,0);
    trial_command(&ui,'U',id,101,0);
    CHECK(Trial_Target()==5);
    trial_command(&ui,'U',id,-10,0);
    CHECK(TorqueControl_GetTarget()==-10 && Trial_Target()==-10);
    unsigned end=lengths[k]?lengths[k]:101000;
    for (unsigned ms=1;ms<=end;ms++) {
      tick(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,3);
      if (ms==300) trial_command(&ui,'U',id,0,0);
      else if (ms%200==0) trial_command(&ui,'H',id,0,0);
      else Trial_Process(&ui,0,trial_ready);
      if (ms<end && Trial_Status()!=1) CHECK(0);
    }
    if (!lengths[k]) {
      CHECK(Trial_Status()==1 && Trial_Target()==0);
      mock_tick+=500;
      Trial_Process(&ui,0,trial_ready);
      CHECK(Trial_Status()==3 && !strcmp(Trial_StopReason(),"heartbeat"));
    } else CHECK(Trial_Status()==2);
    CHECK(TorqueControl_GetTarget()==previous && !(mock_gpio.pins&3U));
  }
}
static void test_link(void)
{
  static const uint8_t packets[][15] = {
    {165,90,104,0,31,0,40,30,100,100,100,100,100,96,61},
    {165,90,104,0,32,255,216,30,100,100,100,100,100,183,188},
    {165,90,108,0,33,0,40,30,100,100,100,100,100,182,15},
    {165,90,114,0,34,0,40,30,100,100,100,100,100,157,12},
    {165,90,104,0,35,0,101,30,100,100,100,100,100,22,201},
    {165,90,104,0,36,0,40,30,100,100,100,100,100,144,132}
  };
  MotorUI ui;
  MotorUI_Init(&ui);
  reset();
  CHECK(!TorqueControl_StartLink(8000,8000,0,40));
  CHECK(TorqueControl_Start(8000,8000));
  align(1);
  TorqueControl_Stop();
  for (unsigned k=0;k<6;++k) {
    for (unsigned n=0;n<15;++n) Trial_Byte(packets[k][n]);
    Trial_Process(&ui,0,trial_ready);
    if (k==4) { CHECK(Trial_Status()==4 && !MotorUI_IsRunning()); continue; }
    CHECK(Trial_LiveOp()==packets[k][2]);
    for (int j=0;j<100;++j) {
      int delta=j<70 ? 10*j : 700;
      tick(TEST_ALIGNED_RAW1+((k==3||k==5)?0:delta),
           TEST_ALIGNED_RAW2+((k==3||k==5)?delta:0),3);
    }
    int a=TorqueControl_GetEffectiveTarget(1), b=TorqueControl_GetEffectiveTarget(2);
    /* Hand/moving side gets 3.2x obstacle wall (128 mA); blocked side caps gently at link_limit (40 mA). */
    int exp_a = k==2 ? 0 : (k==3||k==5) ? 40 : -128;
    int exp_b = k==3 ? 0 : k==1 ? -40 : k==5 ? -128 : 40;
    CHECK(a==exp_a);
    CHECK(b==exp_b);
    if (k==5) mock_tick+=501;
    Trial_Process(&ui,k!=5,trial_ready);
    CHECK(!MotorUI_IsRunning() && Trial_Status()==3 && !Trial_LiveOp());
    CHECK(strcmp(Trial_StopReason(),k==5?"heartbeat":"local")==0);
    CHECK(!(mock_gpio.pins & 3U));
  }
}
static void test_knob_stop_reports(void)
{
  static const uint8_t frames[][15]={
    {165,90,103,0,37,0,2,30,100,100,100,100,100,109,44},
    {165,90,103,0,38,0,2,30,100,100,100,100,100,64,104}
  };
  for (int fast=0;fast<2;fast++) {
    MotorUI ui;
    MotorUI_Init(&ui);
    reset();
    CHECK(TorqueControl_Start(8000,8000));
    align(1);
    TorqueControl_Stop();
    for (int n=0;n<15;n++) Trial_Byte(frames[fast][n]);
    Trial_Process(&ui,0,trial_ready);
    CHECK(Trial_LiveOp()=='g');
    for (int j=1;j<=600 && Trial_Status()==1;j++) {
      tick(TEST_ALIGNED_RAW1+(fast?0:j*20),TEST_ALIGNED_RAW2+(fast?j*164:0),3);
      Trial_Process(&ui,0,trial_ready);
    }
    CHECK(Trial_Status()==3 && !MotorUI_IsRunning());
    CHECK(Trial_StopAxis()==fast+1);
    if (fast) {
      CHECK(TorqueControl_PeakRpm(1)>=400);
      /* No measured braking current: trip on the first crossing. */
      CHECK(TorqueControl_PeakMs(1)==0);
    }
    CHECK(!strcmp(Trial_StopReason(),fast?"overspeed":"travel"));
    CHECK(TorqueControl_HasCalibration()==!fast);
    CHECK(!(mock_gpio.pins&3U));
    if (!fast) continue;
    const uint8_t early[]={165,90,82,0,39,0,0,5,100,100,100,100,100,100,199};
    const uint8_t recover[]={165,90,82,0,40,0,0,5,100,100,100,100,100,252,147};
    for (int n=0;n<15;n++) Trial_Byte(early[n]);
    Trial_Process(&ui,0,trial_ready);
    CHECK(Trial_Status()==4 && !TorqueControl_RecoveryReady());
    CHECK(TorqueControl_GetState()==TORQUE_CONTROL_FAULT_OVERSPEED);
    for (int n=0;n<600;n++) tick(8000,8000+n,3);
    CHECK(!TorqueControl_RecoveryReady());
    for (int n=0;n<510;n++) tick(16383,n%2?1:16382,3);
    CHECK(TorqueControl_RecoveryReady());
    tick(8000,8000,1);
    CHECK(!TorqueControl_RecoveryReady());
    for (int n=0;n<510;n++) tick(8000,8000,3);
    CHECK(TorqueControl_RecoveryReady());
    CHECK(!(mock_gpio.pins&3U));
    for (int n=0;n<15;n++) Trial_Byte(recover[n]);
    Trial_Process(&ui,0,trial_ready);
    CHECK(Trial_LiveOp()=='z' && Trial_Id()==40 && Trial_Target()==0);
    CHECK(TorqueControl_GetState()==TORQUE_CONTROL_ALIGNING);
    CHECK(!TorqueControl_HasCalibration() && !TorqueControl_RecoveryReady());
    Trial_Process(&ui,1,trial_ready);
    CHECK(!MotorUI_IsRunning() && !(mock_gpio.pins&3U));
  }
}
static void test_link_braking(void)
{
  reset();
  CHECK(TorqueControl_Start(8000,8000));
  align(1);
  TorqueControl_Stop();
  for (int sign=-1;sign<=1;sign+=2) {
    /* Bilateral mode: no artificial brake at 150 RPM, strong brake at 240 RPM. */
    CHECK(TorqueControl_StartLink(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,0,100));
    for (int j=1;j<=80;j++)
      tick((TEST_ALIGNED_RAW1+sign*j*65)&16383,(TEST_ALIGNED_RAW2+sign*j*65)&16383,3);
    CHECK(TorqueControl_GetState()==TORQUE_CONTROL_RUNNING);
    CHECK(TorqueControl_PeakRpm(0)>=236 && TorqueControl_PeakRpm(0)<=242);
    for (int i=1;i<=2;i++) CHECK(sign*TorqueControl_GetEffectiveTarget(i)<-75);
    TorqueControl_Stop();
    for (unsigned leader=1;leader<=2;leader++) {
      CHECK(!TorqueControl_StartLink(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,leader,sign*101));
      CHECK(TorqueControl_StartLink(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,leader,100));
      for (int j=1;j<=100;j++) {
        int step=sign*(j<=20 ? 10*j : 200+41*(j-20));
        tick((TEST_ALIGNED_RAW1+step)&16383,(TEST_ALIGNED_RAW2+step)&16383,3);
        if (j==20) CHECK(TorqueControl_GetEffectiveTarget(leader)==0);
      }
      CHECK(sign*TorqueControl_GetEffectiveTarget(leader)<=-99);
      TorqueControl_Stop();
    }
    CHECK(TorqueControl_StartLink(TEST_ALIGNED_RAW1,TEST_ALIGNED_RAW2,0,100));
    for (int j=1;j<=80;j++)
      tick((TEST_ALIGNED_RAW1+sign*j*56)&16383,(TEST_ALIGNED_RAW2+sign*j*56)&16383,3);
    for (int i=1;i<=2;i++) CHECK(sign*TorqueControl_GetEffectiveTarget(i)<-20);
    TorqueControl_Stop();
  }
}
static void test_uart_trial(void)
{
  /* Fixed vectors from tools/foc_trial.py, including an over-limit request. */
  uint8_t frames[][15] = {
    {165,90,73,0,1,0,25,5,100,100,100,100,100,10,77},
    {165,90,72,0,1,0,0,0,100,100,100,100,100,141,178},
    {165,90,86,0,2,255,221,10,100,100,90,100,100,193,60},
    {165,90,72,0,2,0,0,0,100,100,100,100,100,160,246},
    {165,90,80,0,3,0,90,10,100,100,100,100,100,35,189},
    {165,90,83,0,3,0,0,0,100,100,100,100,100,196,156},
    {165,90,73,0,4,0,101,10,100,100,100,100,100,110,136},
    {165,90,86,0,5,0,35,10,100,100,100,100,100,39,108},
    {165,90,66,0,6,0,100,5,100,100,100,100,100,15,249},
    {165,90,66,0,7,0,100,6,100,100,100,100,100,42,58},
    {165,90,80,0,8,251,200,50,100,100,100,100,100,98,139},
    {165,90,86,0,9,0,100,60,100,100,100,100,100,244,185},
    {165,90,86,0,10,255,155,60,100,100,100,100,100,232,195},
    {165,90,67,0,11,255,156,5,100,100,100,100,100,161,249}
  };
  MotorUI ui;
  MotorUI_Init(&ui);
  reset();
  CHECK(TorqueControl_Start(8000,8000));
  align(1);
  TorqueControl_Stop();
  int16_t prior = TorqueControl_GetTarget();
  for (unsigned n=0; n<15; ++n) Trial_Byte(frames[0][n] ^ (n==5));
  Trial_Process(&ui,0,trial_ready);
  CHECK(!MotorUI_IsRunning());
  for (unsigned k=0; k<sizeof(frames)/sizeof(frames[0]); ++k) {
    for (unsigned n=0; n<15; ++n) Trial_Byte(frames[k][n]);
    Trial_Process(&ui,0,trial_ready);
    if (k==0) {
      CHECK(Trial_Status()==1 && TorqueControl_GetTarget()==25);
      Trial_Process(&ui,0,trial_ready);
      mock_tick += 200;
    } else if (k==1) {
      mock_tick += 300;
      Trial_Process(&ui,0,trial_ready);
      CHECK(Trial_Status()==2 && !MotorUI_IsRunning() && TorqueControl_GetTarget()==prior);
    } else if (k==2) {
      CHECK(Trial_Status()==1 && TorqueControl_GetMode()==TORQUE_CONTROL_MODE_SPEED);
      near(TorqueControl_SpeedKp(),FOC_SPEED_KP*.9f,1e-6f);
      TorqueControl_SetSpeedRpm(-5);
      near(TorqueControl_SpeedKp(),FOC_SPEED_KP_CREEP*.9f,1e-6f);
      near(TorqueControl_AxisSpeedKp(2),FOC_SPEED_KP_CREEP_M2*.9f,1e-6f);
      TorqueControl_SetSpeedRpm(10);
      near(TorqueControl_SpeedKp(),FOC_SPEED_KP_LOW*.9f,1e-6f);
      near(TorqueControl_AxisSpeedKp(2),FOC_SPEED_KP_LOW*.9f,1e-6f);
      TorqueControl_SetSpeedRpm(-35);
    } else if (k==3) {
      mock_tick += 500;
      Trial_Process(&ui,0,trial_ready);
      CHECK(Trial_Status()==3 && !MotorUI_IsRunning());
      near(TorqueControl_SpeedKp(),FOC_SPEED_KP,1e-6f);
    } else if (k==4) {
      CHECK(Trial_Status()==1 && TorqueControl_GetMode()==TORQUE_CONTROL_MODE_POSITION);
      near(TorqueControl_SpeedKp(),FOC_POSITION_SPEED_KP,1e-6f);
    } else if (k==5) CHECK(Trial_Status()==3 && !MotorUI_IsRunning());
    else if (k==6 || k==9 || k==12) CHECK(Trial_Status()==4 && !MotorUI_IsRunning());
    else {
      CHECK(Trial_Status()==1);
      Trial_Process(&ui,1,trial_ready);
      CHECK(Trial_Status()==3 && !(mock_gpio.pins & 3U));
    }
    sample();
  }
  reset();
}
static void test_button_events(void)
{
  reset();
  HAL_GPIO_WritePin(KEY3_GPIO_Port, KEY3_Pin, GPIO_PIN_SET);
  OpenLoopMotor_Init();
  button_wait(10U, GPIO_PIN_RESET); /* Bounce must not act. */
  button_wait(10U, GPIO_PIN_SET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(60U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(40U, GPIO_PIN_SET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_SHORT);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(800U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_CANCEL);
  button_wait(800U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(40U, GPIO_PIN_SET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  OpenLoopMotor_SetTargetRpm(35);
  OpenLoopMotor_Start(1U);
  CHECK(OpenLoopMotor_IsRunning(1U));
  button_wait(40U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_STOP);
  OpenLoopMotor_StopAll();
  button_wait(800U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(40U, GPIO_PIN_SET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  /* Power-up with KEY3 already held never manufactures a start on release. */
  HAL_GPIO_WritePin(KEY3_GPIO_Port, KEY3_Pin, GPIO_PIN_RESET);
  OpenLoopMotor_Init();
  button_wait(800U, GPIO_PIN_RESET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  button_wait(40U, GPIO_PIN_SET);
  CHECK(OpenLoopMotor_TakeButtonPress() == MOTOR_BUTTON_NONE);
  reset();
}

static void test_lcd_bounded_flush(void)
{
  SPI_HandleTypeDef spi = {0};
  static uint16_t frame[240U*135U];
  CHECK(ST7789_QueueFrame(frame) == HAL_ERROR); /* Not initialized. */
  CHECK(ST7789_Init(&spi) == HAL_OK);
  frame[0] = 0xF800U; frame[1] = 0x07E0U; frame[2] = 0x001FU;
  frame[240U*135U-1U] = 0xABCDU;
  spi_max_size = 0U;
  CHECK(ST7789_QueueFrame(NULL) == HAL_ERROR);
  CHECK(ST7789_QueueFrame(frame) == HAL_OK);
  CHECK(ST7789_FrameBusy());
  CHECK(ST7789_QueueFrame(frame) == HAL_ERROR);
  uint32_t calls = spi_calls;
  ST7789_FillScreen(0xFFFFU);
  ST7789_DrawPixel(0U, 0U, 0U);
  ST7789_SetRotation(0U);
  CHECK(spi_calls == calls); /* No interleaved command stream while flushing. */
  ST7789_Process(); /* Window setup only, no frame bytes. */
  CHECK(ST7789_FrameBusy() && spi_max_size <= 4U);
  ST7789_Process();
  CHECK(spi_last_size == 64U);
  CHECK(spi_last[0] == 0xF8 && spi_last[1] == 0x00 && spi_last[2] == 0x07 &&
        spi_last[3] == 0xE0 && spi_last[4] == 0x00 && spi_last[5] == 0x1F);
  unsigned bursts = 1U;
  while (ST7789_FrameBusy() && bursts < 1100U)
  {
    calls = spi_calls;
    ST7789_Process();
    CHECK(spi_calls == calls + 1U);
    bursts++;
  }
  CHECK(bursts == 1013U && spi_max_size == 64U);
  CHECK(!ST7789_FrameBusy() && spi_last_size == 32U);
  CHECK(spi_last[30] == 0xAB && spi_last[31] == 0xCD);
  calls = spi_calls;
  ST7789_Process();
  CHECK(spi_calls == calls);
  CHECK(ST7789_QueueFrame(frame) == HAL_OK);
  spi_fail = 1U;
  ST7789_Process();
  CHECK(!ST7789_FrameBusy()); /* Window error aborts the queue. */
  spi_fail = 0U;
  CHECK(ST7789_QueueFrame(frame) == HAL_OK);
  ST7789_Process();
  spi_fail = 1U;
  ST7789_Process();
  CHECK(!ST7789_FrameBusy()); /* Pixel error aborts; next frame can retry. */
  spi_fail = 0U;
}

static void test_sincos_and_bus_thermal(void)
{
  for (int k = -1000; k <= 1000; ++k)
  {
    float a = (float)k * 0.0314159265f;
    float s, c;
    FOC_SinCos(a, &s, &c);
    near(s, sinf(a), 2e-4f);
    near(c, cosf(a), 2e-4f);
  }
  plant_reset();
  TorqueControl_UpdateBusAndTemp(12100U, 255, 268);
  CHECK(TorqueControl_GetBusMv() == 12100U);
  CHECK(TorqueControl_GetNtcDeciC(0U) == 255);
  CHECK(TorqueControl_GetNtcDeciC(1U) == 268);
  CHECK(TorqueControl_StartSpeed(plant_raw(0), plant_raw(1), 20));
  plant_run(TEST_ALIGN_MS * 0.001f + 0.1f);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* Brief over-temperature spike below confirm window must not trip. */
  TorqueControl_UpdateBusAndTemp(12100U, FOC_NTC_TRIP_DECI_C + 5, 268);
  mock_tick += FOC_THERMAL_CONFIRM_MS / 2U;
  TorqueControl_UpdateBusAndTemp(12100U, 400, 268);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* Sustained over-temperature trips safely. */
  TorqueControl_UpdateBusAndTemp(12100U, 300, FOC_NTC_TRIP_DECI_C);
  mock_tick += FOC_THERMAL_CONFIRM_MS;
  TorqueControl_UpdateBusAndTemp(12100U, 300, FOC_NTC_TRIP_DECI_C);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_THERMAL);
  TorqueControl_Stop();

  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0), plant_raw(1), 20));
  plant_run(TEST_ALIGN_MS * 0.001f + 0.1f);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_RUNNING);
  /* Sustained under-voltage trips safely. */
  TorqueControl_UpdateBusAndTemp(5500U, 260, 260);
  mock_tick += FOC_BUS_V_CONFIRM_MS;
  TorqueControl_UpdateBusAndTemp(5500U, 260, 260);
  CHECK(TorqueControl_GetState() == TORQUE_CONTROL_FAULT_BUS_VOLTAGE);
  TorqueControl_Stop();
  TorqueControl_UpdateBusAndTemp(12000U, FOC_NTC_INVALID_DECI_C, FOC_NTC_INVALID_DECI_C);
}

int main(void)
{
  OpenLoopMotor_Init();
  TorqueControl_Init();
  test_math();
  test_pwm_preload_group();
  test_trace_ring();
  test_speed_observation();
  test_velocity_actual_timebase();
  test_outer_and_direct_current_rates();
  test_measured_current_mapping();
  test_motor_ownership();
  test_measured_enable_route();
  test_wiring_matrix();
  test_current_plant();
  test_state_machine();
  test_alignment_diagnostics();
  test_tracking_fault_capture();
  test_position();
  test_pulse();
  test_demo_range();
  test_cascade_plant();
  test_low_speed_friction_plant();
  test_bridge_startup();
  test_session_calibration();
  test_ui_transitions();
  test_uart_trial();
  test_link();
  test_hand_peaks();
  test_coupled_plant();
  test_blocked_return();
  test_knob_plant();
  test_knob_effects();
  test_knob_stop_reports();
  test_link_braking();
  test_button_events();
  test_lcd_bounded_flush();
  test_current_durations();
  test_sincos_and_bus_thermal();
  printf("PASS: %u assertions (math, RL plant, actual control state machine, faults, multi-turn position)\n", tests);
  return 0;
}
