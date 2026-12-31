#ifndef ST7789_H
#define ST7789_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define ST7789_COLOR_BLACK   0x0000U
#define ST7789_COLOR_BLUE    0x001FU
#define ST7789_COLOR_RED     0xF800U
#define ST7789_COLOR_GREEN   0x07E0U
#define ST7789_COLOR_CYAN    0x07FFU
#define ST7789_COLOR_MAGENTA 0xF81FU
#define ST7789_COLOR_YELLOW  0xFFE0U
#define ST7789_COLOR_WHITE   0xFFFFU

HAL_StatusTypeDef ST7789_Init(SPI_HandleTypeDef *hspi);
void ST7789_SetRotation(uint8_t rotation);
void ST7789_SetBacklight(uint8_t percent);
void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color);
void ST7789_FillRect(uint16_t x, uint16_t y, uint16_t width,
                     uint16_t height, uint16_t color);
void ST7789_FillScreen(uint16_t color);
/* Caller keeps frame immutable until FrameBusy clears. Process sends at most
 * 32 pixels per call; SPI errors abort the frame instead of blocking control. */
HAL_StatusTypeDef ST7789_QueueFrame(const uint16_t *frame);
/* Source is always the full screen with lcd_width stride. */
HAL_StatusTypeDef ST7789_QueueRegion(const uint16_t *frame, uint16_t x, uint16_t y,
                                     uint16_t width, uint16_t height);
uint8_t ST7789_FrameBusy(void);
uint8_t ST7789_NeedsFullFrame(void);
void ST7789_Process(void);
void ST7789_DrawSlideFrames(const uint16_t *current_frame,
                            const uint16_t *next_frame,
                            uint16_t progress,
                            uint8_t next_from_bottom);
uint16_t ST7789_GetWidth(void);
uint16_t ST7789_GetHeight(void);

#ifdef __cplusplus
}
#endif

#endif /* ST7789_H */
