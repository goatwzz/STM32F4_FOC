#ifndef FOC_TRIAL_H
#define FOC_TRIAL_H
#include <stdint.h>
#include "motor_ui.h"

/* ISR feeds bytes only. All control decisions run in the foreground. */
uint8_t Trial_DisplayMode(int16_t *detail);
void Trial_Byte(uint8_t byte);
void Trial_Process(MotorUI *ui, uint8_t local_event, uint8_t (*ready)(uint16_t *, uint16_t *));
int16_t Trial_Target(void);
uint16_t Trial_Id(void);
uint8_t Trial_Status(void);
const char *Trial_StopReason(void);
uint8_t Trial_StopAxis(void);
uint8_t Trial_LiveOp(void);
#endif
