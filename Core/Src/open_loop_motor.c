#include "open_loop_motor.h"
#include "foc_config.h"
#include "torque_control.h"
#include "motor_pwm.h"
#include "motor_enable.h"
#include <math.h>

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

#define MOTOR_COUNT                    2U
#define MOTOR_BUTTON_DEBOUNCE_MS       30U
#define MOTOR_BUTTON_HOLD_MS          700U
#define MOTOR_SOFT_START_MS            1000U
#define MOTOR_PHASE_120                1431655765UL
#define MOTOR_TARGET_MODULATION_Q15    FOC_OPENLOOP_DUTY_Q15
#define MOTOR_TWO_PI                   6.28318530718f
#define MOTOR_SINE_TABLE_SIZE          256U
#define MOTOR_DEFAULT_RPM              35
#define MOTOR_MIN_RPM                  10
#define MOTOR_MAX_RPM                  100
#define MOTOR_START_RPM                5
#define MOTOR_PHASE_INC_PER_RPM        ((uint32_t)((4294967296ULL + 30000ULL) / 60000ULL))
#define MOTOR_ACCEL_RPM_PER_SECOND     30U
#define MOTOR_PHASE_ACCEL_PER_MS       ((MOTOR_PHASE_INC_PER_RPM * \
                                         MOTOR_ACCEL_RPM_PER_SECOND) / 1000U)
#define MOTOR1_DIRECTION_SIGN          FOC_OPENLOOP_M1_SIGN
#define MOTOR2_DIRECTION_SIGN          FOC_OPENLOOP_M2_SIGN

typedef struct
{
  TIM_HandleTypeDef *timer;
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin;
  volatile uint32_t phase_accumulator;
  volatile uint32_t phase_increment;
  volatile uint16_t modulation_q15;
  volatile uint32_t run_time_ms;
  int8_t direction;
  uint8_t poles;
  volatile uint8_t running;
} OpenLoopMotor_t;

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState idle_state;
  GPIO_PinState sample_state;
  GPIO_PinState stable_state;
  uint32_t change_time;
  uint32_t press_time;
  uint8_t pressed, handled;
} MotorButton_t;

static OpenLoopMotor_t motors[MOTOR_COUNT];
static uint8_t pwm_ready;
uint8_t OpenLoopMotor_PwmReady(void) { return pwm_ready; }
static MotorButton_t key3_button;
static int16_t sine_table[MOTOR_SINE_TABLE_SIZE];
static volatile int16_t target_mechanical_rpm[MOTOR_COUNT] = {
  MOTOR_DEFAULT_RPM, MOTOR_DEFAULT_RPM
};
static uint8_t key3_press_pending;

static void OpenLoopMotor_SetDuty(OpenLoopMotor_t *motor, uint32_t phase,
                                  uint16_t modulation_q15)
{
  const uint32_t period = __HAL_TIM_GET_AUTORELOAD(motor->timer);
  const int32_t center = (int32_t)(period / 2U);
  int16_t sine_u = sine_table[(uint8_t)(phase >> 24)];
  int16_t sine_v = sine_table[(uint8_t)((phase - MOTOR_PHASE_120) >> 24)];
  int16_t sine_w = sine_table[(uint8_t)((phase + MOTOR_PHASE_120) >> 24)];
  int32_t duty_u = center + (int32_t)(((int64_t)period * modulation_q15 * sine_u) >> 30);
  int32_t duty_v = center + (int32_t)(((int64_t)period * modulation_q15 * sine_v) >> 30);
  int32_t duty_w = center + (int32_t)(((int64_t)period * modulation_q15 * sine_w) >> 30);

  MotorPWM_WriteCompare(motor->timer, (uint32_t)duty_u, (uint32_t)duty_v, (uint32_t)duty_w);
}

static uint8_t OpenLoopMotor_StartPwm(TIM_HandleTypeDef *timer)
{
  if (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_1) != HAL_OK) return 0U;
  if (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_2) != HAL_OK) return 0U;
  if (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_3) != HAL_OK) return 0U;
  return 1U;
}

static uint8_t OpenLoopMotor_ButtonPressed(MotorButton_t *button, uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);

  if (sample != button->sample_state)
  {
    button->sample_state = sample;
    button->change_time = now;
  }
  if ((sample != button->stable_state) &&
      ((uint32_t)(now - button->change_time) >= MOTOR_BUTTON_DEBOUNCE_MS))
  {
    button->stable_state = sample;
    if (sample != button->idle_state)
    {
      button->pressed = 1U;
      button->handled = 0U;
      button->press_time = now;
      if (TorqueControl_IsActive() || OpenLoopMotor_IsRunning(1U) || OpenLoopMotor_IsRunning(2U))
      {
        button->handled = 1U;
        return MOTOR_BUTTON_STOP; /* Preserve stop intent if an ISR faults before UI consumes it. */
      }
    }
    else
    {
      uint8_t released = (uint8_t)(button->pressed && !button->handled);
      button->pressed = 0U;
      button->handled = 1U;
      if (released) return MOTOR_BUTTON_SHORT;
    }
  }
  if (sample != button->idle_state && button->pressed && !button->handled &&
      now - button->press_time >= MOTOR_BUTTON_HOLD_MS)
  {
    button->handled = 1U;
    return MOTOR_BUTTON_CANCEL;
  }
  return MOTOR_BUTTON_NONE;
}

void OpenLoopMotor_Init(void)
{
  uint32_t now = HAL_GetTick();

  for (uint16_t i = 0U; i < MOTOR_SINE_TABLE_SIZE; i++)
  {
    sine_table[i] = (int16_t)(sinf(MOTOR_TWO_PI * (float)i /
                                  (float)MOTOR_SINE_TABLE_SIZE) * 32767.0f);
  }

  motors[0].timer = &htim1;
  motors[0].enable_port = MotorEnable_PortForMotor(1U);
  motors[0].enable_pin = MotorEnable_PinForMotor(1U);
  motors[0].direction = MOTOR1_DIRECTION_SIGN;
  motors[0].poles = FOC_M1_POLE_PAIRS;
  motors[1].timer = &htim8;
  motors[1].enable_port = MotorEnable_PortForMotor(2U);
  motors[1].enable_pin = MotorEnable_PinForMotor(2U);
  motors[1].direction = MOTOR2_DIRECTION_SIGN;
  motors[1].poles = FOC_M2_POLE_PAIRS;

  key3_button.port = KEY3_GPIO_Port;
  key3_button.pin = KEY3_Pin;
  key3_button.idle_state = GPIO_PIN_SET; /* board pull-up, active low */
  key3_button.sample_state = HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin);
  key3_button.stable_state = key3_button.sample_state;
  key3_button.change_time = now;
  key3_button.pressed = 0U;
  key3_button.handled = 1U;
  key3_press_pending = 0U;
  /* EN low first. The PWM pins are then started at equal 50% duty, which
     produces zero average line-to-line voltage before a motor is enabled. */
  OpenLoopMotor_StopAll();
  pwm_ready = 0U;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    OpenLoopMotor_SetDuty(&motors[i], 0U, 0U);
    if (OpenLoopMotor_StartPwm(motors[i].timer) == 0U)
    {
      OpenLoopMotor_StopAll();
      return;
    }
  }

  pwm_ready = 1U;
}

void OpenLoopMotor_Start(uint8_t motor_index)
{
  OpenLoopMotor_t *motor;
  if ((motor_index == 0U) || (motor_index > MOTOR_COUNT)) return;

  motor = &motors[motor_index - 1U];
  if (target_mechanical_rpm[motor_index - 1U] == 0) return;
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  if (TorqueControl_CanOpenLoop() == 0U)
  {
    __set_PRIMASK(saved);
    return;
  }
  motor->phase_accumulator = 0U;
  motor->phase_increment = MOTOR_START_RPM * MOTOR_PHASE_INC_PER_RPM * motor->poles;
  motor->direction = ((target_mechanical_rpm[motor_index - 1U] < 0) ? -1 : 1) *
                     ((motor_index == 1U) ? MOTOR1_DIRECTION_SIGN
                                          : MOTOR2_DIRECTION_SIGN);
  motor->modulation_q15 = 0U;
  motor->run_time_ms = 0U;
  OpenLoopMotor_SetDuty(motor, 0U, 0U);
  motor->running = 1U;
  HAL_GPIO_WritePin(motor->enable_port, motor->enable_pin, GPIO_PIN_SET);
  __set_PRIMASK(saved);
}

void OpenLoopMotor_Stop(uint8_t motor_index)
{
  OpenLoopMotor_t *motor;
  if ((motor_index == 0U) || (motor_index > MOTOR_COUNT)) return;

  motor = &motors[motor_index - 1U];
  HAL_GPIO_WritePin(motor->enable_port, motor->enable_pin, GPIO_PIN_RESET);
  motor->running = 0U;
  motor->modulation_q15 = 0U;
  OpenLoopMotor_SetDuty(motor, 0U, 0U);
}

void OpenLoopMotor_StopAll(void)
{
  HAL_GPIO_WritePin(M1_ENABLE_GPIO_Port, M1_ENABLE_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_ENABLE_GPIO_Port, M2_ENABLE_Pin, GPIO_PIN_RESET);
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    motors[i].running = 0U;
    motors[i].modulation_q15 = 0U;
  }
}

uint8_t OpenLoopMotor_IsRunning(uint8_t motor_index)
{
  if ((motor_index == 0U) || (motor_index > MOTOR_COUNT)) return 0U;
  return motors[motor_index - 1U].running;
}

void OpenLoopMotor_AdjustSpeed(int16_t delta_rpm)
{
  int32_t rpm = (int32_t)target_mechanical_rpm[0] + delta_rpm;
  if ((target_mechanical_rpm[0] > 0) && (rpm < MOTOR_MIN_RPM)) rpm = 0;
  else if ((target_mechanical_rpm[0] < 0) && (rpm > -MOTOR_MIN_RPM)) rpm = 0;
  else if ((target_mechanical_rpm[0] == 0) && (rpm > 0)) rpm = MOTOR_MIN_RPM;
  else if ((target_mechanical_rpm[0] == 0) && (rpm < 0)) rpm = -MOTOR_MIN_RPM;
  OpenLoopMotor_SetTargetRpm((int16_t)rpm);
}

void OpenLoopMotor_SetTargetRpm(int16_t target_rpm)
{
  OpenLoopMotor_SetMotorTargetRpm(1U, target_rpm);
  OpenLoopMotor_SetMotorTargetRpm(2U, target_rpm);
}

void OpenLoopMotor_SetMotorTargetRpm(uint8_t motor_index, int16_t target_rpm)
{
  if ((motor_index == 0U) || (motor_index > MOTOR_COUNT)) return;
  if (target_rpm > (int16_t)MOTOR_MAX_RPM) target_rpm = MOTOR_MAX_RPM;
  if (target_rpm < -(int16_t)MOTOR_MAX_RPM)
    target_rpm = -(int16_t)MOTOR_MAX_RPM;
  if ((target_rpm > 0) && (target_rpm < (int16_t)MOTOR_MIN_RPM))
    target_rpm = MOTOR_MIN_RPM;
  if ((target_rpm < 0) && (target_rpm > -(int16_t)MOTOR_MIN_RPM))
    target_rpm = -(int16_t)MOTOR_MIN_RPM;
  target_mechanical_rpm[motor_index - 1U] = target_rpm;
}

int16_t OpenLoopMotor_GetTargetRpm(void)
{
  return target_mechanical_rpm[0];
}

uint8_t OpenLoopMotor_TakeButtonPress(void)
{
  uint8_t pressed = key3_press_pending;
  key3_press_pending = 0U;
  return pressed;
}

void OpenLoopMotor_Process(void)
{
  uint32_t now = HAL_GetTick();

  uint8_t event = OpenLoopMotor_ButtonPressed(&key3_button, now);
  if (event != MOTOR_BUTTON_NONE) key3_press_pending = event;

}

void OpenLoopMotor_Tick1ms(void)
{
  /* Called from SysTick so LCD/SPI blocking transfers cannot interrupt the
     electrical-angle ramp. Keep this routine short and integer-only. */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    OpenLoopMotor_t *motor = &motors[i];
    if (motor->running == 0U) continue;

    /* Only the startup ramp needs elapsed time. Saturation prevents it from
     * restarting after uint32_t wraps during continuous operation. */
    if (motor->run_time_ms < MOTOR_SOFT_START_MS) motor->run_time_ms++;

    if (motor->run_time_ms < MOTOR_SOFT_START_MS)
      motor->modulation_q15 = (uint16_t)(((uint32_t)MOTOR_TARGET_MODULATION_Q15 *
                                          motor->run_time_ms) /
                                         MOTOR_SOFT_START_MS);
    else
      motor->modulation_q15 = MOTOR_TARGET_MODULATION_Q15;

    {
      int32_t signed_target_rpm = target_mechanical_rpm[i];
      uint32_t target_rpm = (signed_target_rpm < 0)
                            ? (uint32_t)(-signed_target_rpm)
                            : (uint32_t)signed_target_rpm;
      uint32_t target_increment = target_rpm * MOTOR_PHASE_INC_PER_RPM * motor->poles;
      motor->direction = ((signed_target_rpm < 0) ? -1 : 1) *
                         ((i == 0U) ? MOTOR1_DIRECTION_SIGN
                                    : MOTOR2_DIRECTION_SIGN);
      if (motor->phase_increment < target_increment)
      {
        uint32_t difference = target_increment - motor->phase_increment;
        uint32_t step = MOTOR_PHASE_ACCEL_PER_MS * motor->poles;
        motor->phase_increment += (difference > step) ? step : difference;
      }
      else if (motor->phase_increment > target_increment)
      {
        uint32_t difference = motor->phase_increment - target_increment;
        uint32_t step = MOTOR_PHASE_ACCEL_PER_MS * motor->poles;
        motor->phase_increment -= (difference > step) ? step : difference;
      }
    }

    if (motor->direction > 0)
      motor->phase_accumulator += motor->phase_increment;
    else
      motor->phase_accumulator -= motor->phase_increment;

    OpenLoopMotor_SetDuty(motor, motor->phase_accumulator,
                          motor->modulation_q15);
  }
}
