#ifndef MOTOR_UI_H
#define MOTOR_UI_H
#include <stdint.h>
enum { MOTOR_UI_FLASH, MOTOR_UI_ADC, MOTOR_UI_SPEED, MOTOR_UI_POSITION,
       MOTOR_UI_CURRENT, MOTOR_UI_TORQUE, MOTOR_UI_OPENLOOP, MOTOR_UI_CALIBRATE,
       MOTOR_UI_PAGE_COUNT };
typedef enum { MOTOR_UI_EDIT_NONE, MOTOR_UI_EDIT_SPEED, MOTOR_UI_EDIT_CURRENT } MotorUI_Edit;
typedef enum { MOTOR_UI_READY, MOTOR_UI_STOPPED, MOTOR_UI_WAIT_ADC,
  MOTOR_UI_BLOCKED, MOTOR_UI_EDITING, MOTOR_UI_CALIBRATING, MOTOR_UI_RUNNING,
  MOTOR_UI_HOLD, MOTOR_UI_FAULT, MOTOR_UI_CAL_READY, MOTOR_UI_NEEDS_CAL } MotorUI_Status;
typedef struct {
  uint8_t page, blocked, stopped, calibration_only;
  MotorUI_Edit edit;
} MotorUI;
void MotorUI_Init(MotorUI *ui);
uint8_t MotorUI_IsRunning(void);
uint8_t MotorUI_WantsStart(const MotorUI *ui);
/* blocked: 0=ready, 1=ADC, 2/3=encoder, 4=start rejected. */
void MotorUI_Key(MotorUI *ui, uint16_t raw1, uint16_t raw2, uint8_t blocked);
void MotorUI_Rotate(MotorUI *ui, int8_t step);
void MotorUI_Cancel(MotorUI *ui);
void MotorUI_Tick(MotorUI *ui);
MotorUI_Status MotorUI_GetStatus(const MotorUI *ui);
#endif
