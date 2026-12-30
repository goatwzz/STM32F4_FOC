#ifndef BUZZER_H
#define BUZZER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void Buzzer_Init(void);
void Buzzer_Play(uint8_t count, uint16_t on_ms, uint16_t gap_ms);
void Buzzer_Stop(void);
void Buzzer_Process(void);
uint8_t Buzzer_IsBusy(void);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_H */
