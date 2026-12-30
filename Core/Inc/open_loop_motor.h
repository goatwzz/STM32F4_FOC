#ifndef OPEN_LOOP_MOTOR_H
#define OPEN_LOOP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Safe, low-voltage open-loop test for the two L6234 three-phase bridges.
 * Positive and negative target RPM select opposite phase-sequence directions. */
void OpenLoopMotor_Init(void);
uint8_t OpenLoopMotor_PwmReady(void);
void OpenLoopMotor_Process(void);
void OpenLoopMotor_Tick1ms(void);
void OpenLoopMotor_Start(uint8_t motor_index);
void OpenLoopMotor_Stop(uint8_t motor_index);
void OpenLoopMotor_StopAll(void);
uint8_t OpenLoopMotor_IsRunning(uint8_t motor_index);
void OpenLoopMotor_AdjustSpeed(int16_t delta_rpm);
void OpenLoopMotor_SetTargetRpm(int16_t target_rpm);
void OpenLoopMotor_SetMotorTargetRpm(uint8_t motor_index, int16_t target_rpm);
int16_t OpenLoopMotor_GetTargetRpm(void);
uint8_t OpenLoopMotor_TakeButtonPress(void);
enum { MOTOR_BUTTON_NONE = 0U, MOTOR_BUTTON_SHORT = 1U,
       MOTOR_BUTTON_CANCEL = 2U, MOTOR_BUTTON_STOP = 3U };
/* Idle: short action on release, hold 700 ms cancels editing. While running:
 * action on debounced press, with no second event on hold/release. */

#ifdef __cplusplus
}
#endif

#endif /* OPEN_LOOP_MOTOR_H */
