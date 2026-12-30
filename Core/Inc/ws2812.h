#ifndef WS2812_H
#define WS2812_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define WS2812_LED_COUNT 2U

void WS2812_Init(TIM_HandleTypeDef *htim, uint32_t channel);
void WS2812_SetPixel(uint16_t index, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Clear(void);
HAL_StatusTypeDef WS2812_Show(void);
uint8_t WS2812_IsBusy(void);

#ifdef __cplusplus
}
#endif

#endif /* WS2812_H */
