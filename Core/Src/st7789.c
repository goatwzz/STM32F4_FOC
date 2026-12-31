#include "st7789.h"

#define ST7789_SWRESET  0x01U
#define ST7789_SLPOUT   0x11U
#define ST7789_NORON    0x13U
#define ST7789_INVOFF   0x20U
#define ST7789_INVON    0x21U
#define ST7789_DISPON   0x29U
#define ST7789_CASET    0x2AU
#define ST7789_RASET    0x2BU
#define ST7789_RAMWR    0x2CU
#define ST7789_MADCTL   0x36U
#define ST7789_COLMOD   0x3AU

#define ST7789_MADCTL_MY  0x80U
#define ST7789_MADCTL_MX  0x40U
#define ST7789_MADCTL_MV  0x20U
#define ST7789_MADCTL_BGR 0x08U

#define ST7789_NATIVE_WIDTH  135U
#define ST7789_NATIVE_HEIGHT 240U
/* HAL checks elapsed whole ticks >= timeout, even for a 64-byte burst.
 * Allow a tick boundary plus interrupt latency. Never wait indefinitely. */
#define ST7789_SPI_TIMEOUT_MS 3U

extern TIM_HandleTypeDef htim3;

static SPI_HandleTypeDef *lcd_spi;
static uint16_t lcd_width = ST7789_NATIVE_WIDTH;
static uint16_t lcd_height = ST7789_NATIVE_HEIGHT;
static uint16_t lcd_x_offset = 52U;
static uint16_t lcd_y_offset = 40U;
static const uint16_t *queued_frame;
static uint32_t frame_cursor;
static uint8_t frame_window_pending;
static uint8_t frame_retried, refresh_required;
static uint16_t region_x, region_y, region_width, region_height;
static volatile uint32_t lcd_pixels_sent;
/* SWD diagnostics: completed frames, failed transfers and discarded frames. */
static volatile uint32_t lcd_frames_ok, lcd_transfer_errors, lcd_frames_dropped;

static HAL_StatusTypeDef ST7789_WriteCommand(uint8_t command);
static HAL_StatusTypeDef ST7789_WriteData(const uint8_t *data, uint16_t size);
static HAL_StatusTypeDef ST7789_SetWindow(uint16_t x0, uint16_t y0,
                                          uint16_t x1, uint16_t y1);

HAL_StatusTypeDef ST7789_Init(SPI_HandleTypeDef *hspi)
{
  static const uint8_t porch[] = {0x0CU, 0x0CU, 0x00U, 0x33U, 0x33U};
  static const uint8_t power[] = {0xA4U, 0xA1U};
  static const uint8_t gamma_pos[] = {
    0xD0U, 0x04U, 0x0DU, 0x11U, 0x13U, 0x2BU, 0x3FU,
    0x54U, 0x4CU, 0x18U, 0x0DU, 0x0BU, 0x1FU, 0x23U
  };
  static const uint8_t gamma_neg[] = {
    0xD0U, 0x04U, 0x0CU, 0x11U, 0x13U, 0x2CU, 0x3FU,
    0x44U, 0x51U, 0x2FU, 0x1FU, 0x1FU, 0x20U, 0x23U
  };
  uint8_t data;

  if (hspi == NULL)
  {
    return HAL_ERROR;
  }
  lcd_spi = hspi;
  queued_frame = NULL;

  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_RESET);
  HAL_Delay(20U);
  HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_SET);
  HAL_Delay(120U);

  if (ST7789_WriteCommand(ST7789_SWRESET) != HAL_OK) return HAL_ERROR;
  HAL_Delay(150U);
  if (ST7789_WriteCommand(ST7789_SLPOUT) != HAL_OK) return HAL_ERROR;
  HAL_Delay(120U);

  data = 0x55U;
  if ((ST7789_WriteCommand(ST7789_COLMOD) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;

  if ((ST7789_WriteCommand(0xB2U) != HAL_OK) ||
      (ST7789_WriteData(porch, sizeof(porch)) != HAL_OK)) return HAL_ERROR;
  data = 0x35U;
  if ((ST7789_WriteCommand(0xB7U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x19U;
  if ((ST7789_WriteCommand(0xBBU) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x2CU;
  if ((ST7789_WriteCommand(0xC0U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x01U;
  if ((ST7789_WriteCommand(0xC2U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x12U;
  if ((ST7789_WriteCommand(0xC3U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x20U;
  if ((ST7789_WriteCommand(0xC4U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  data = 0x0FU;
  if ((ST7789_WriteCommand(0xC6U) != HAL_OK) ||
      (ST7789_WriteData(&data, 1U) != HAL_OK)) return HAL_ERROR;
  if ((ST7789_WriteCommand(0xD0U) != HAL_OK) ||
      (ST7789_WriteData(power, sizeof(power)) != HAL_OK)) return HAL_ERROR;
  if ((ST7789_WriteCommand(0xE0U) != HAL_OK) ||
      (ST7789_WriteData(gamma_pos, sizeof(gamma_pos)) != HAL_OK)) return HAL_ERROR;
  if ((ST7789_WriteCommand(0xE1U) != HAL_OK) ||
      (ST7789_WriteData(gamma_neg, sizeof(gamma_neg)) != HAL_OK)) return HAL_ERROR;

  ST7789_SetRotation(3U);
  if (ST7789_WriteCommand(ST7789_INVON) != HAL_OK) return HAL_ERROR;
  if (ST7789_WriteCommand(ST7789_NORON) != HAL_OK) return HAL_ERROR;
  HAL_Delay(10U);
  if (ST7789_WriteCommand(ST7789_DISPON) != HAL_OK) return HAL_ERROR;
  HAL_Delay(120U);

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK)
  {
    return HAL_ERROR;
  }
  ST7789_SetBacklight(80U);
  ST7789_FillScreen(ST7789_COLOR_BLACK);
  return HAL_OK;
}

void ST7789_SetRotation(uint8_t rotation)
{
  if (queued_frame != NULL) return;
  uint8_t madctl;

  switch (rotation & 3U)
  {
    case 0U:
      lcd_width = 135U; lcd_height = 240U;
      lcd_x_offset = 53U; lcd_y_offset = 40U;
      madctl = ST7789_MADCTL_MX | ST7789_MADCTL_MY | ST7789_MADCTL_BGR;
      break;
    case 1U:
      lcd_width = 240U; lcd_height = 135U;
      lcd_x_offset = 40U; lcd_y_offset = 52U;
      madctl = ST7789_MADCTL_MY | ST7789_MADCTL_MV | ST7789_MADCTL_BGR;
      break;
    case 2U:
      lcd_width = 135U; lcd_height = 240U;
      lcd_x_offset = 52U; lcd_y_offset = 40U;
      madctl = ST7789_MADCTL_BGR;
      break;
    default:
      lcd_width = 240U; lcd_height = 135U;
      lcd_x_offset = 40U; lcd_y_offset = 53U;
      madctl = ST7789_MADCTL_MX | ST7789_MADCTL_MV | ST7789_MADCTL_BGR;
      break;
  }

  if (lcd_spi != NULL)
  {
    (void)ST7789_WriteCommand(ST7789_MADCTL);
    (void)ST7789_WriteData(&madctl, 1U);
  }
}

void ST7789_SetBacklight(uint8_t percent)
{
  uint32_t period;
  if (percent > 100U) percent = 100U;
  period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, (period * percent) / 100U);
}

void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
  uint8_t pixel[2];
  if (queued_frame != NULL) return;
  if ((x >= lcd_width) || (y >= lcd_height)) return;
  if (ST7789_SetWindow(x, y, x, y) != HAL_OK) return;
  pixel[0] = (uint8_t)(color >> 8);
  pixel[1] = (uint8_t)color;
  (void)ST7789_WriteData(pixel, sizeof(pixel));
}

void ST7789_FillRect(uint16_t x, uint16_t y, uint16_t width,
                     uint16_t height, uint16_t color)
{
  uint8_t buffer[32];
  uint32_t pixels;
  uint16_t chunk;

  if (queued_frame != NULL) return;

  if ((width == 0U) || (height == 0U) || (x >= lcd_width) || (y >= lcd_height)) return;
  if ((uint32_t)x + width > lcd_width) width = (uint16_t)(lcd_width - x);
  if ((uint32_t)y + height > lcd_height) height = (uint16_t)(lcd_height - y);
  if (ST7789_SetWindow(x, y, (uint16_t)(x + width - 1U),
                       (uint16_t)(y + height - 1U)) != HAL_OK) return;

  for (uint16_t i = 0U; i < sizeof(buffer); i += 2U)
  {
    buffer[i] = (uint8_t)(color >> 8);
    buffer[i + 1U] = (uint8_t)color;
  }

  pixels = (uint32_t)width * height;
  while (pixels > 0U)
  {
    chunk = (pixels > (sizeof(buffer) / 2U)) ? (uint16_t)sizeof(buffer)
                                             : (uint16_t)(pixels * 2U);
    if (ST7789_WriteData(buffer, chunk) != HAL_OK) break;
    pixels -= chunk / 2U;
  }
}

void ST7789_FillScreen(uint16_t color)
{
  ST7789_FillRect(0U, 0U, lcd_width, lcd_height, color);
}

static HAL_StatusTypeDef ST7789_WritePixels(const uint16_t *pixels,
                                             uint32_t count)
{
  uint8_t buffer[512];

  while (count > 0U)
  {
    uint16_t chunk_pixels = (count > 256U) ? 256U : (uint16_t)count;
    for (uint16_t i = 0U; i < chunk_pixels; i++)
    {
      uint16_t color = pixels[i];
      buffer[i * 2U] = (uint8_t)(color >> 8);
      buffer[i * 2U + 1U] = (uint8_t)color;
    }
    if (ST7789_WriteData(buffer, (uint16_t)(chunk_pixels * 2U)) != HAL_OK)
      return HAL_ERROR;
    pixels += chunk_pixels;
    count -= chunk_pixels;
  }
  return HAL_OK;
}

void ST7789_DrawSlideFrames(const uint16_t *current_frame,
                            const uint16_t *next_frame,
                            uint16_t progress,
                            uint8_t next_from_bottom)
{
  uint32_t first_count;
  uint32_t second_count;
  const uint16_t *first;
  const uint16_t *second;

  if (queued_frame != NULL) return;

  if ((current_frame == NULL) || (next_frame == NULL)) return;
  if (progress > lcd_height) progress = lcd_height;

  if (next_from_bottom != 0U)
  {
    first = current_frame + (uint32_t)progress * lcd_width;
    first_count = (uint32_t)(lcd_height - progress) * lcd_width;
    second = next_frame;
    second_count = (uint32_t)progress * lcd_width;
  }
  else
  {
    first = next_frame + (uint32_t)(lcd_height - progress) * lcd_width;
    first_count = (uint32_t)progress * lcd_width;
    second = current_frame;
    second_count = (uint32_t)(lcd_height - progress) * lcd_width;
  }

  if (ST7789_SetWindow(0U, 0U, (uint16_t)(lcd_width - 1U),
                       (uint16_t)(lcd_height - 1U)) != HAL_OK) return;
  if ((first_count > 0U) && (ST7789_WritePixels(first, first_count) != HAL_OK))
    return;
  if (second_count > 0U) (void)ST7789_WritePixels(second, second_count);
}

uint16_t ST7789_GetWidth(void) { return lcd_width; }
uint16_t ST7789_GetHeight(void) { return lcd_height; }

HAL_StatusTypeDef ST7789_QueueFrame(const uint16_t *frame)
{
  return ST7789_QueueRegion(frame,0,0,lcd_width,lcd_height);
}
uint8_t ST7789_NeedsFullFrame(void) { return refresh_required; }

HAL_StatusTypeDef ST7789_QueueRegion(const uint16_t *frame, uint16_t x, uint16_t y,
                                     uint16_t width, uint16_t height)
{
  if (!lcd_spi || !frame || queued_frame || !width || !height ||
      (uint32_t)x+width>lcd_width || (uint32_t)y+height>lcd_height) return HAL_ERROR;
  region_x=x; region_y=y; region_width=width; region_height=height;
  frame_retried = 0U;
  queued_frame = frame;
  frame_cursor = 0U;
  frame_window_pending = 1U;
  return HAL_OK;
}
uint8_t ST7789_FrameBusy(void) { return queued_frame != NULL; }
static void ST7789_FrameError(void)
{
  ++lcd_transfer_errors;
  if (frame_retried) {
    ++lcd_frames_dropped;
    refresh_required=1;
    queued_frame = NULL;
    return;
  }
  /* A partial SPI write leaves the LCD cursor unknown. Reissue CASET,
   * RASET and RAMWR before retrying the same immutable frame once. */
  frame_retried = 1U;
  frame_cursor = 0U;
  frame_window_pending = 1U;
}

void ST7789_Process(void)
{
  if (queued_frame == NULL) return;
  if (frame_window_pending)
  {
    if (ST7789_SetWindow(region_x,region_y,region_x+region_width-1U,region_y+region_height-1U) != HAL_OK)
      ST7789_FrameError();
    else
      frame_window_pending = 0U;
    return;
  }
  uint8_t bytes[64];
  /* A transfer never crosses the end of a source row. */
  uint32_t row=frame_cursor/region_width;
  uint32_t col=frame_cursor-row*region_width;
  uint32_t source=(region_y+row)*lcd_width+region_x+col;
  uint32_t remaining=region_width-col;
  uint16_t count = remaining > 32U ? 32U : (uint16_t)remaining;
  for (uint16_t i = 0U; i < count; ++i)
  {
    uint16_t pixel = queued_frame[source + i];
    bytes[2U*i] = (uint8_t)(pixel >> 8);
    bytes[2U*i+1U] = (uint8_t)pixel;
  }
  if (ST7789_WriteData(bytes, 2U*count) != HAL_OK)
  {
    ST7789_FrameError();
    return;
  }
  frame_cursor += count;
  lcd_pixels_sent+=count;
  if (frame_cursor == (uint32_t)region_width * region_height) {
    if(region_width==lcd_width && region_height==lcd_height) refresh_required=0;
    ++lcd_frames_ok;
    queued_frame = NULL;
  }
}

static HAL_StatusTypeDef ST7789_WriteCommand(uint8_t command)
{
  HAL_StatusTypeDef status;
  if (lcd_spi == NULL) return HAL_ERROR;
  HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_Transmit(lcd_spi, &command, 1U, ST7789_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
  return status;
}

static HAL_StatusTypeDef ST7789_WriteData(const uint8_t *data, uint16_t size)
{
  HAL_StatusTypeDef status;
  if ((lcd_spi == NULL) || (data == NULL) || (size == 0U)) return HAL_ERROR;
  HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_Transmit(lcd_spi, (uint8_t *)data, size, ST7789_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
  return status;
}

static HAL_StatusTypeDef ST7789_SetWindow(uint16_t x0, uint16_t y0,
                                          uint16_t x1, uint16_t y1)
{
  uint8_t data[4];
  x0 = (uint16_t)(x0 + lcd_x_offset); x1 = (uint16_t)(x1 + lcd_x_offset);
  y0 = (uint16_t)(y0 + lcd_y_offset); y1 = (uint16_t)(y1 + lcd_y_offset);

  data[0] = (uint8_t)(x0 >> 8); data[1] = (uint8_t)x0;
  data[2] = (uint8_t)(x1 >> 8); data[3] = (uint8_t)x1;
  if ((ST7789_WriteCommand(ST7789_CASET) != HAL_OK) ||
      (ST7789_WriteData(data, sizeof(data)) != HAL_OK)) return HAL_ERROR;
  data[0] = (uint8_t)(y0 >> 8); data[1] = (uint8_t)y0;
  data[2] = (uint8_t)(y1 >> 8); data[3] = (uint8_t)y1;
  if ((ST7789_WriteCommand(ST7789_RASET) != HAL_OK) ||
      (ST7789_WriteData(data, sizeof(data)) != HAL_OK)) return HAL_ERROR;
  return ST7789_WriteCommand(ST7789_RAMWR);
}
