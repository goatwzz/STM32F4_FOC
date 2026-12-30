#include "buzzer.h"

typedef enum
{
  BUZZER_IDLE = 0,
  BUZZER_SOUND,
  BUZZER_GAP
} Buzzer_State_t;

static Buzzer_State_t buzzer_state;
static uint8_t buzzer_remaining;
static uint16_t buzzer_on_ms;
static uint16_t buzzer_gap_ms;
static uint32_t buzzer_timestamp;

static void Buzzer_On(void)
{
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

static void Buzzer_Off(void)
{
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

void Buzzer_Init(void)
{
  buzzer_state = BUZZER_IDLE;
  buzzer_remaining = 0U;
  Buzzer_Off();
}

void Buzzer_Play(uint8_t count, uint16_t on_ms, uint16_t gap_ms)
{
  if ((count == 0U) || (on_ms == 0U))
  {
    Buzzer_Stop();
    return;
  }
  buzzer_remaining = count;
  buzzer_on_ms = on_ms;
  buzzer_gap_ms = gap_ms;
  buzzer_timestamp = HAL_GetTick();
  buzzer_state = BUZZER_SOUND;
  Buzzer_On();
}

void Buzzer_Stop(void)
{
  buzzer_state = BUZZER_IDLE;
  buzzer_remaining = 0U;
  Buzzer_Off();
}

void Buzzer_Process(void)
{
  uint32_t now = HAL_GetTick();
  if (buzzer_state == BUZZER_SOUND)
  {
    if ((uint32_t)(now - buzzer_timestamp) >= buzzer_on_ms)
    {
      Buzzer_Off();
      if (buzzer_remaining > 0U) buzzer_remaining--;
      if (buzzer_remaining == 0U)
      {
        buzzer_state = BUZZER_IDLE;
      }
      else
      {
        buzzer_state = BUZZER_GAP;
        buzzer_timestamp = now;
      }
    }
  }
  else if ((buzzer_state == BUZZER_GAP) &&
           ((uint32_t)(now - buzzer_timestamp) >= buzzer_gap_ms))
  {
    buzzer_timestamp = now;
    buzzer_state = BUZZER_SOUND;
    Buzzer_On();
  }
}

uint8_t Buzzer_IsBusy(void)
{
  return (buzzer_state != BUZZER_IDLE) ? 1U : 0U;
}
