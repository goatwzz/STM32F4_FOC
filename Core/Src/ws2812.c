#include "ws2812.h"
#include <string.h>

#define WS2812_BITS_PER_LED 24U
#define WS2812_RESET_SLOTS  80U
#define WS2812_DUTY_0       33U
#define WS2812_DUTY_1       67U
#define WS2812_DMA_TIMEOUT_MS 5U
#define WS2812_BUFFER_SIZE ((WS2812_LED_COUNT * WS2812_BITS_PER_LED) + WS2812_RESET_SLOTS)

typedef struct
{
  uint8_t red;
  uint8_t green;
  uint8_t blue;
} WS2812_Color_t;

static TIM_HandleTypeDef *ws_timer;
static uint32_t ws_channel;
static WS2812_Color_t ws_pixels[WS2812_LED_COUNT];
static uint16_t ws_pwm[WS2812_BUFFER_SIZE];
static volatile uint8_t ws_busy;
static uint32_t ws_start_tick;

static void WS2812_PutByte(uint16_t *destination, uint8_t value);

void WS2812_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
  ws_timer = htim;
  ws_channel = channel;
  ws_busy = 0U;
  WS2812_Clear();
  (void)WS2812_Show();
}

void WS2812_SetPixel(uint16_t index, uint8_t red, uint8_t green, uint8_t blue)
{
  if (index >= WS2812_LED_COUNT) return;
  ws_pixels[index].red = red;
  ws_pixels[index].green = green;
  ws_pixels[index].blue = blue;
}

void WS2812_Clear(void)
{
  memset(ws_pixels, 0, sizeof(ws_pixels));
}

HAL_StatusTypeDef WS2812_Show(void)
{
  uint16_t position = 0U;
  HAL_StatusTypeDef status;

  if ((ws_timer == NULL) || (ws_busy != 0U)) return HAL_BUSY;
  memset(ws_pwm, 0, sizeof(ws_pwm));
  for (uint16_t i = 0U; i < WS2812_LED_COUNT; i++)
  {
    WS2812_PutByte(&ws_pwm[position], ws_pixels[i].green); position += 8U;
    WS2812_PutByte(&ws_pwm[position], ws_pixels[i].red);   position += 8U;
    WS2812_PutByte(&ws_pwm[position], ws_pixels[i].blue);  position += 8U;
  }

  __HAL_TIM_SET_COUNTER(ws_timer, 0U);
  __HAL_TIM_SET_COMPARE(ws_timer, ws_channel, 0U);
  ws_busy = 1U;
  ws_start_tick = HAL_GetTick();
  status = HAL_TIM_PWM_Start_DMA(ws_timer, ws_channel,
                                 (const uint32_t *)ws_pwm,
                                 WS2812_BUFFER_SIZE);
  if (status != HAL_OK)
  {
    HAL_TIM_PWM_Stop_DMA(ws_timer, ws_channel);
    __HAL_TIM_SET_COMPARE(ws_timer, ws_channel, 0U);
    ws_busy = 0U;
  }
  return status;
}

uint8_t WS2812_IsBusy(void)
{
  if ((ws_busy != 0U) &&
      ((uint32_t)(HAL_GetTick() - ws_start_tick) >= WS2812_DMA_TIMEOUT_MS))
  {
    HAL_TIM_PWM_Stop_DMA(ws_timer, ws_channel);
    __HAL_TIM_SET_COMPARE(ws_timer, ws_channel, 0U);
    ws_busy = 0U;
  }
  return ws_busy;
}

static void WS2812_PutByte(uint16_t *destination, uint8_t value)
{
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    destination[bit] = ((value & (uint8_t)(0x80U >> bit)) != 0U)
                         ? WS2812_DUTY_1 : WS2812_DUTY_0;
  }
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  if ((ws_timer != NULL) && (htim->Instance == ws_timer->Instance))
  {
    HAL_TIM_PWM_Stop_DMA(ws_timer, ws_channel);
    __HAL_TIM_SET_COMPARE(ws_timer, ws_channel, 0U);
    ws_busy = 0U;
  }
}
