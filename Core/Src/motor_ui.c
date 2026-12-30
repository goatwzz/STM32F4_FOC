#include "motor_ui.h"
#include "torque_control.h"
#include "open_loop_motor.h"
#include "foc_config.h"

void MotorUI_Init(MotorUI *ui)
{
  *ui = (MotorUI){.page = MOTOR_UI_SPEED};
}
uint8_t MotorUI_IsRunning(void)
{
  return (uint8_t)(TorqueControl_IsActive() || OpenLoopMotor_IsRunning(1U) ||
                   OpenLoopMotor_IsRunning(2U));
}
uint8_t MotorUI_WantsStart(const MotorUI *ui)
{
  if (MotorUI_IsRunning() || TorqueControl_GetState() >= TORQUE_CONTROL_FAULT_OVERCURRENT) return 0U;
  return (uint8_t)(ui->page == MOTOR_UI_POSITION || ui->page == MOTOR_UI_CALIBRATE ||
                  ui->edit != MOTOR_UI_EDIT_NONE);
}
void MotorUI_Key(MotorUI *ui, uint16_t raw1, uint16_t raw2, uint8_t blocked)
{
  if (MotorUI_IsRunning())
  {
    OpenLoopMotor_StopAll();
    TorqueControl_Stop();
    ui->edit = MOTOR_UI_EDIT_NONE;
    ui->calibration_only = ui->blocked = 0U;
    ui->stopped = 1U;
    return;
  }
  if (TorqueControl_GetState() >= TORQUE_CONTROL_FAULT_OVERCURRENT)
  {
    (void)TorqueControl_ClearFault();
    ui->edit = MOTOR_UI_EDIT_NONE;
    ui->blocked = ui->calibration_only = 0U;
    ui->stopped = 1U;
    return;
  }
  if (!MotorUI_WantsStart(ui))
  {
    if (ui->page == MOTOR_UI_TORQUE) ui->edit = MOTOR_UI_EDIT_CURRENT;
    else if (ui->page == MOTOR_UI_SPEED || ui->page == MOTOR_UI_OPENLOOP) ui->edit = MOTOR_UI_EDIT_SPEED;
    ui->blocked = ui->stopped = 0U;
    return;
  }
  ui->blocked = blocked;
  if (blocked) return; /* Ready later still needs another deliberate press. */
  uint8_t started = 0U;
  if (ui->page == MOTOR_UI_POSITION)
    started = TorqueControl_StartPosition(raw1, raw2, FOC_POSITION_TRAVEL_RAD);
  else if (ui->page == MOTOR_UI_TORQUE)
    started = TorqueControl_Start(raw1, raw2);
  else if (ui->page == MOTOR_UI_SPEED)
    started = TorqueControl_StartSpeed(raw1, raw2, OpenLoopMotor_GetTargetRpm());
  else if (ui->page == MOTOR_UI_CALIBRATE)
  {
    if (TorqueControl_ForgetCalibration()) started = TorqueControl_StartSpeed(raw1, raw2, 0);
    ui->calibration_only = started;
  }
  else if (ui->page == MOTOR_UI_OPENLOOP)
  {
    OpenLoopMotor_Start(1U);
    OpenLoopMotor_Start(2U);
    started = (uint8_t)(OpenLoopMotor_IsRunning(1U) && OpenLoopMotor_IsRunning(2U));
    if (!started) OpenLoopMotor_StopAll(); /* Never leave a partial start enabled. */
  }
  if (started)
  {
    ui->edit = MOTOR_UI_EDIT_NONE;
    ui->stopped = 0U;
  }
  else ui->blocked = 4U;
}
void MotorUI_Rotate(MotorUI *ui, int8_t step)
{
  if (!step || MotorUI_IsRunning()) return; /* Input is consumed, never deferred. */
  if (ui->edit == MOTOR_UI_EDIT_CURRENT) TorqueControl_AdjustTarget(step > 0 ? -25 : 25);
  else if (ui->edit == MOTOR_UI_EDIT_SPEED) OpenLoopMotor_AdjustSpeed(step > 0 ? -5 : 5);
  else
  {
    ui->page = step > 0 ? (uint8_t)((ui->page + 1U) % MOTOR_UI_PAGE_COUNT) :
               (ui->page ? (uint8_t)(ui->page - 1U) : MOTOR_UI_PAGE_COUNT - 1U);
    ui->blocked = ui->stopped = ui->calibration_only = 0U;
  }
}
void MotorUI_Cancel(MotorUI *ui)
{
  OpenLoopMotor_StopAll();
  TorqueControl_Stop(); /* Preserves a latched control fault. */
  ui->edit = MOTOR_UI_EDIT_NONE;
  ui->blocked = ui->calibration_only = 0U;
  ui->stopped = 1U;
}
void MotorUI_Tick(MotorUI *ui)
{
  TorqueControl_State_t state = TorqueControl_GetState();
  if (state >= TORQUE_CONTROL_FAULT_OVERCURRENT)
  {
    ui->edit = MOTOR_UI_EDIT_NONE;
    ui->calibration_only = ui->blocked = 0U;
  }
  else if (ui->calibration_only && state == TORQUE_CONTROL_RUNNING)
  {
    TorqueControl_Stop();
    ui->calibration_only = 0U;
  }
  if (ui->blocked == 1U && TorqueControl_AcquisitionReady()) ui->blocked = 0U;
}
MotorUI_Status MotorUI_GetStatus(const MotorUI *ui)
{
  TorqueControl_State_t state = TorqueControl_GetState();
  if (state >= TORQUE_CONTROL_FAULT_OVERCURRENT) return MOTOR_UI_FAULT;
  if (state == TORQUE_CONTROL_ALIGNING) return MOTOR_UI_CALIBRATING;
  if (MotorUI_IsRunning())
    return state == TORQUE_CONTROL_RUNNING && TorqueControl_GetMode() == TORQUE_CONTROL_MODE_POSITION &&
      TorqueControl_PositionSettled() ? MOTOR_UI_HOLD : MOTOR_UI_RUNNING;
  if (ui->blocked) return MOTOR_UI_BLOCKED;
  if (ui->edit != MOTOR_UI_EDIT_NONE) return MOTOR_UI_EDITING;
  if (!TorqueControl_AcquisitionReady()) return MOTOR_UI_WAIT_ADC;
  if (ui->page == MOTOR_UI_CALIBRATE)
    return TorqueControl_HasCalibration() ? MOTOR_UI_CAL_READY : MOTOR_UI_NEEDS_CAL;
  return ui->stopped ? MOTOR_UI_STOPPED : MOTOR_UI_READY;
}
