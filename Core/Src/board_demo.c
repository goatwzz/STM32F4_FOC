#include "lcd_mode.h"
#include "board_demo.h"
#include "buzzer.h"
#include "mt6816.h"
#include "open_loop_motor.h"
#include "st7789.h"
#include "torque_control.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_current_sense.h"
#include "foc_trace.h"
#include "motor_ui.h"
#include "foc_trial.h"
#include "w25q32.h"
#include "ws2812.h"
#include <math.h>
#include <stdio.h>
#include <string.h>


extern SPI_HandleTypeDef hspi3;
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern UART_HandleTypeDef huart3;

#define ADC3_SAMPLE_PERIOD_MS  10U
#define ADC3_VDDA_MV           FOC_ADC_VDDA_MV
#define BAT_DIVIDER_RATIO      11U
#define ENCODER_SAMPLE_PERIOD_MS 1U
#define ENCODER_SPEED_PERIOD_MS  20U
#define SPEED_TELEMETRY_PERIOD_MS 100U
#define CURRENT_SAMPLE_PERIOD_MS   1U
#define CURRENT_ZERO_SAMPLES       512U
#define CURRENT_ZERO_SETTLE_MS     200U
#define CURRENT_SHUNT_MOHM         FOC_SHUNT_MOHM
#define CURRENT_GAIN_V_PER_V       FOC_CURRENT_GAIN
#define CURRENT_ADC_MIN_ZERO       1400U
#define CURRENT_ADC_MAX_ZERO       2700U
#define CURRENT_ADC_MAX_NOISE      50U
#define CURRENT_TRIGGER_TIMEOUT_MS 100U
#define CURRENT_STALE_TIMEOUT_MS    20U
#define LCD_FRAME_WIDTH          240U
#define LCD_FRAME_HEIGHT         135U
#define LCD_FRAME_PIXELS         (LCD_FRAME_WIDTH * LCD_FRAME_HEIGHT)
#define PAGE_FLASH               MOTOR_UI_FLASH
#define PAGE_ADC                 MOTOR_UI_ADC
#define PAGE_ENCODER             MOTOR_UI_SPEED
#define PAGE_POSITION            MOTOR_UI_POSITION
#define PAGE_CURRENT             MOTOR_UI_CURRENT
#define PAGE_TORQUE              MOTOR_UI_TORQUE
#define PAGE_OPENLOOP            MOTOR_UI_OPENLOOP
#define PAGE_CALIBRATE           MOTOR_UI_CALIBRATE
#define RGB_BREATH_PERIOD_MS     25U
#define RGB_BREATH_STEPS         32U

static uint32_t led_timestamp;
static uint8_t rgb_motor_state;
static uint8_t rgb_breath_level;
static uint8_t rgb_breath_up;
static uint32_t rgb_breath_timestamp;
static uint8_t lcd_ready;
static volatile uint16_t adc3_dma_values[3];
static volatile uint8_t adc3_conversion_done;
static volatile uint8_t adc3_conversion_active;
static uint32_t adc3_sample_timestamp;
static uint32_t screen_timestamp, intro_start;
static uint8_t intro_active;
static uint32_t ui_render_max_cycles, ui_flush_max_cycles;
static uint32_t adc3_sum[3];
static uint16_t adc3_average[3];
static uint16_t adc3_sample_count;
static W25Q32_TestResult_t flash_test_result;
static MT6816_Handle_t encoder1;
static MT6816_Handle_t encoder2;
/* Latch the first failed start read before the next 1 ms poll overwrites it.
 * Bits: SPI, parity, missing magnet, overspeed. */
static uint8_t start_read_error[2];
static uint32_t encoder_sample_timestamp;
static uint8_t last_angle_mask;
static uint32_t encoder_speed_timestamp;
static uint16_t encoder_last_raw[2];
static int16_t encoder_speed_rpm[2];
static uint8_t encoder_speed_ready;
static uint32_t speed_telemetry_timestamp;
static uint32_t current_sample_timestamp;
static volatile uint16_t current_raw[4];
static volatile uint16_t current_offset[4];
static uint16_t current_min[4];
static uint16_t current_max[4];
static uint32_t current_zero_sum[4];
static volatile int16_t current_ma[4];
static uint16_t current_zero_count;
static volatile uint8_t current_sampling_ready;
static uint8_t current_rate_valid;
static uint32_t current_rate_tick, current_rate_samples[2];
static volatile uint8_t current_zero_valid;
static volatile uint8_t current_adc_fresh_mask;
static volatile uint8_t current_trigger_seen_mask;
static volatile uint32_t current_adc_last_tick[2];
static volatile uint8_t current_fault_code;
static volatile uint8_t current_software_mode;
static uint32_t current_trigger_timestamp;
static uint32_t current_calibration_timestamp;
static int32_t position_counts[2];
static volatile uint8_t rotary_last_state;
static volatile int8_t rotary_accumulator;
static volatile int8_t rotary_pending_steps;
static volatile uint8_t rotary_initialized;
static uint16_t *render_buffer;
static MotorUI ui;
#define current_page ui.page
#define speed_target_editing (ui.edit == MOTOR_UI_EDIT_SPEED)
#define torque_target_editing (ui.edit == MOTOR_UI_EDIT_CURRENT)
#define start_block_reason ui.blocked
static uint16_t ui_frame[LCD_FRAME_PIXELS]
  __attribute__((section(".ccmram"), aligned(4)));

static void BoardDemo_DrawAdcScreen(void);
static void BoardDemo_DrawFlashScreen(void);
static void BoardDemo_DrawEncoderScreen(void);
static void BoardDemo_DrawPositionScreen(void);
static void BoardDemo_DrawCurrentScreen(void);
static void BoardDemo_DrawTorqueScreen(void);
static void BoardDemo_UpdateTorqueScreen(void);
static const char *BoardDemo_TorqueStateText(TorqueControl_State_t state, uint16_t *color);
static void BoardDemo_UpdateCurrentScreen(void);
static void BoardDemo_UpdatePositionScreen(void);
static void BoardDemo_UpdateEncoderScreen(void);
static void BoardDemo_EncoderProcess(uint32_t now);
static void BoardDemo_UpdateAdcScreen(void);
static void BoardDemo_AdcProcess(uint32_t now);
static void BoardDemo_DrawText(uint16_t x, uint16_t y, const char *text,
                               uint8_t scale, uint16_t color);
static const uint8_t *BoardDemo_GetGlyph(char character);
static void BoardDemo_FillRect(uint16_t x, uint16_t y, uint16_t width,
                               uint16_t height, uint16_t color);
static void BoardDemo_FillScreen(uint16_t color);
static void BoardDemo_DrawPage(uint8_t page);
static int8_t BoardDemo_ReadRotary(void);
static void BoardDemo_UpdateRgb(void);
static void BoardDemo_SendSpeedTelemetry(uint32_t now);
static void BoardDemo_CurrentProcess(uint32_t now);
static int16_t BoardDemo_CurrentRawToMa(uint8_t index, uint16_t raw);

static void BoardDemo_FillRect(uint16_t x, uint16_t y, uint16_t width,
                               uint16_t height, uint16_t color)
{
  if (render_buffer == NULL)
  {
    ST7789_FillRect(x, y, width, height, color);
    return;
  }
  if ((width == 0U) || (height == 0U) ||
      (x >= LCD_FRAME_WIDTH) || (y >= LCD_FRAME_HEIGHT)) return;
  if ((uint32_t)x + width > LCD_FRAME_WIDTH)
    width = (uint16_t)(LCD_FRAME_WIDTH - x);
  if ((uint32_t)y + height > LCD_FRAME_HEIGHT)
    height = (uint16_t)(LCD_FRAME_HEIGHT - y);

  for (uint16_t row = 0U; row < height; row++)
  {
    uint16_t *destination = render_buffer + (uint32_t)(y + row) *
                            LCD_FRAME_WIDTH + x;
    for (uint16_t column = 0U; column < width; column++)
      destination[column] = color;
  }
}

static void BoardDemo_FillScreen(uint16_t color)
{
  if (render_buffer && !color)
  {
    /* Unrolled word stores in aligned CCM. nano memset uses byte stores. */
    typedef uint32_t Word __attribute__((may_alias));
    _Static_assert(LCD_FRAME_PIXELS % 16U == 0U, "frame alignment");
    volatile Word *dst = (volatile Word *)render_buffer;
    for (unsigned i = 0; i < LCD_FRAME_PIXELS/2U; i += 8U)
    {
      dst[i] = dst[i+1] = dst[i+2] = dst[i+3] = 0U;
      dst[i+4] = dst[i+5] = dst[i+6] = dst[i+7] = 0U;
    }
  }
  else BoardDemo_FillRect(0U, 0U, LCD_FRAME_WIDTH, LCD_FRAME_HEIGHT, color);
}





static const uint8_t *BoardDemo_GetGlyph(char character)
{
  static const uint8_t blank[7] = {0U, 0U, 0U, 0U, 0U, 0U, 0U};
  static const uint8_t digits[10][7] = {
    {0x0EU,0x11U,0x13U,0x15U,0x19U,0x11U,0x0EU},
    {0x04U,0x0CU,0x04U,0x04U,0x04U,0x04U,0x0EU},
    {0x0EU,0x11U,0x01U,0x02U,0x04U,0x08U,0x1FU},
    {0x1EU,0x01U,0x01U,0x0EU,0x01U,0x01U,0x1EU},
    {0x02U,0x06U,0x0AU,0x12U,0x1FU,0x02U,0x02U},
    {0x1FU,0x10U,0x10U,0x1EU,0x01U,0x01U,0x1EU},
    {0x0EU,0x10U,0x10U,0x1EU,0x11U,0x11U,0x0EU},
    {0x1FU,0x01U,0x02U,0x04U,0x08U,0x08U,0x08U},
    {0x0EU,0x11U,0x11U,0x0EU,0x11U,0x11U,0x0EU},
    {0x0EU,0x11U,0x11U,0x0FU,0x01U,0x01U,0x0EU}
  };
  static const uint8_t glyph_a[7] = {0x0EU,0x11U,0x11U,0x1FU,0x11U,0x11U,0x11U};
  static const uint8_t glyph_b[7] = {0x1EU,0x11U,0x11U,0x1EU,0x11U,0x11U,0x1EU};
  static const uint8_t glyph_c[7] = {0x0FU,0x10U,0x10U,0x10U,0x10U,0x10U,0x0FU};
  static const uint8_t glyph_d[7] = {0x1EU,0x11U,0x11U,0x11U,0x11U,0x11U,0x1EU};
  static const uint8_t glyph_e[7] = {0x1FU,0x10U,0x10U,0x1EU,0x10U,0x10U,0x1FU};
  static const uint8_t glyph_f[7] = {0x1FU,0x10U,0x10U,0x1EU,0x10U,0x10U,0x10U};
  static const uint8_t glyph_g[7] = {0x0FU,0x10U,0x10U,0x17U,0x11U,0x11U,0x0FU};
  static const uint8_t glyph_h[7] = {0x11U,0x11U,0x11U,0x1FU,0x11U,0x11U,0x11U};
  static const uint8_t glyph_i[7] = {0x1FU,0x04U,0x04U,0x04U,0x04U,0x04U,0x1FU};
  static const uint8_t glyph_j[7] = {0x07U,0x02U,0x02U,0x02U,0x12U,0x12U,0x0CU};
  static const uint8_t glyph_k[7] = {0x11U,0x12U,0x14U,0x18U,0x14U,0x12U,0x11U};
  static const uint8_t glyph_l[7] = {0x10U,0x10U,0x10U,0x10U,0x10U,0x10U,0x1FU};
  static const uint8_t glyph_m[7] = {0x11U,0x1BU,0x15U,0x15U,0x11U,0x11U,0x11U};
  static const uint8_t glyph_n[7] = {0x11U,0x19U,0x15U,0x13U,0x11U,0x11U,0x11U};
  static const uint8_t glyph_o[7] = {0x0EU,0x11U,0x11U,0x11U,0x11U,0x11U,0x0EU};
  static const uint8_t glyph_p[7] = {0x1EU,0x11U,0x11U,0x1EU,0x10U,0x10U,0x10U};
  static const uint8_t glyph_q[7] = {0x0EU,0x11U,0x11U,0x11U,0x15U,0x12U,0x0DU};
  static const uint8_t glyph_r[7] = {0x1EU,0x11U,0x11U,0x1EU,0x14U,0x12U,0x11U};
  static const uint8_t glyph_s[7] = {0x0FU,0x10U,0x10U,0x0EU,0x01U,0x01U,0x1EU};
  static const uint8_t glyph_t[7] = {0x1FU,0x04U,0x04U,0x04U,0x04U,0x04U,0x04U};
  static const uint8_t glyph_u[7] = {0x11U,0x11U,0x11U,0x11U,0x11U,0x11U,0x0EU};
  static const uint8_t glyph_v[7] = {0x11U,0x11U,0x11U,0x11U,0x11U,0x0AU,0x04U};
  static const uint8_t glyph_w[7] = {0x11U,0x11U,0x11U,0x15U,0x15U,0x1BU,0x11U};
  static const uint8_t glyph_x[7] = {0x11U,0x11U,0x0AU,0x04U,0x0AU,0x11U,0x11U};
  static const uint8_t glyph_y[7] = {0x11U,0x11U,0x0AU,0x04U,0x04U,0x04U,0x04U};
  static const uint8_t glyph_z[7] = {0x1FU,0x01U,0x02U,0x04U,0x08U,0x10U,0x1FU};
  static const uint8_t glyph_colon[7] = {0U,0x04U,0x04U,0U,0x04U,0x04U,0U};
  static const uint8_t glyph_dot[7] = {0U,0U,0U,0U,0U,0x06U,0x06U};
  static const uint8_t glyph_minus[7] = {0U,0U,0U,0x1FU,0U,0U,0U};

  if ((character >= '0') && (character <= '9')) return digits[character - '0'];
  switch (character)
  {
    case 'A': return glyph_a;
    case 'B': return glyph_b;
    case 'C': return glyph_c;
    case 'D': return glyph_d;
    case 'E': return glyph_e;
    case 'F': return glyph_f;
    case 'G': return glyph_g;
    case 'H': return glyph_h;
    case 'I': return glyph_i;
    case 'J': return glyph_j;
    case 'K': return glyph_k;
    case 'L': return glyph_l;
    case 'M': return glyph_m;
    case 'N': return glyph_n;
    case 'O': return glyph_o;
    case 'P': return glyph_p;
    case 'Q': return glyph_q;
    case 'R': return glyph_r;
    case 'S': return glyph_s;
    case 'T': return glyph_t;
    case 'U': return glyph_u;
    case 'V': return glyph_v;
    case 'W': return glyph_w;
    case 'X': return glyph_x;
    case 'Y': return glyph_y;
    case 'Z': return glyph_z;
    case ':': return glyph_colon;
    case '.': return glyph_dot;
    case '-': return glyph_minus;
    default: return blank;
  }
}

/* Yield between strings when a framebuffer redraw spans several control ticks. */
static void ServiceEncoderDuringRender(void)
{
  uint32_t now = HAL_GetTick();
  if (TorqueControl_IsActive() && now - encoder_sample_timestamp >= ENCODER_SAMPLE_PERIOD_MS)
    BoardDemo_EncoderProcess(now);
}

static void BoardDemo_DrawText(uint16_t x, uint16_t y, const char *text,
                               uint8_t scale, uint16_t color)
{
  ServiceEncoderDuringRender();
  while ((text != NULL) && (*text != '\0'))
  {
    const uint8_t *glyph = BoardDemo_GetGlyph(*text++);
    for (uint8_t row = 0U; row < 7U; row++)
    {
      for (uint8_t column = 0U; column < 5U; column++)
      {
        if ((glyph[row] & (uint8_t)(1U << (4U - column))) != 0U)
        {
          BoardDemo_FillRect((uint16_t)(x + column * scale),
                             (uint16_t)(y + row * scale), scale, scale, color);
        }
      }
    }
    x = (uint16_t)(x + 6U * scale);
  }
}

static char BoardDemo_HexDigit(uint8_t value)
{
  value &= 0x0FU;
  return (value < 10U) ? (char)('0' + value) : (char)('A' + value - 10U);
}

static void BoardDemo_DrawTestStatus(uint16_t y, uint8_t passed)
{
  BoardDemo_DrawText(132U, y, (passed != 0U) ? "PASS" : "FAIL", 2U,
                     (passed != 0U) ? ST7789_COLOR_GREEN : ST7789_COLOR_RED);
}

static void BoardDemo_DrawFlashScreen(void)
{
  char id_text[7];
  for (uint8_t i = 0U; i < 3U; i++)
  {
    id_text[i * 2U] = BoardDemo_HexDigit((uint8_t)(flash_test_result.jedec_id[i] >> 4));
    id_text[i * 2U + 1U] = BoardDemo_HexDigit(flash_test_result.jedec_id[i]);
  }
  id_text[6] = '\0';

  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 23U, 0x0842U);
  BoardDemo_DrawText(90U, 4U, "FLASH", 2U, ST7789_COLOR_CYAN);
  BoardDemo_DrawText(10U, 29U, "ID:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawText(82U, 29U, id_text, 2U, ST7789_COLOR_YELLOW);
#if FOC_ENABLE_FLASH_WRITE_TEST
  BoardDemo_DrawText(10U, 54U, "ERASE:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawTestStatus(54U, flash_test_result.erase_ok);
  BoardDemo_DrawText(10U, 79U, "WRITE:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawTestStatus(79U, flash_test_result.write_ok);
  BoardDemo_DrawText(10U, 104U, "READ:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawTestStatus(104U, flash_test_result.read_ok);
#else
  BoardDemo_DrawText(10U, 54U, "ID CHECK:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawTestStatus(54U, flash_test_result.id_ok);
  BoardDemo_DrawText(10U, 84U, "WRITE TEST OFF", 2U, ST7789_COLOR_CYAN);
#endif
}

static const char *BoardDemo_EncoderStatus(const MT6816_Handle_t *encoder,
                                            uint16_t *color)
{
  if (encoder->spi_error != 0U)
  {
    *color = ST7789_COLOR_RED;
    return "SPI";
  }
  if (encoder->no_magnet != 0U)
  {
    *color = ST7789_COLOR_RED;
    return "MAG";
  }
  if (encoder->parity_error != 0U)
  {
    *color = ST7789_COLOR_RED;
    return "PAR";
  }
  if (encoder->overspeed != 0U)
  {
    *color = ST7789_COLOR_YELLOW;
    return "SPD";
  }
  *color = ST7789_COLOR_GREEN;
  return "PASS";
}

static void BoardDemo_DrawSpeedValue(uint16_t y,
                                     const MT6816_Handle_t *encoder,
                                     int16_t speed_rpm,
                                     uint16_t value_color)
{
  char speed_text[5] = {' ', ' ', ' ', ' ', '\0'};
  int32_t magnitude = speed_rpm;
  uint16_t status_color;
  const char *status = BoardDemo_EncoderStatus(encoder, &status_color);

  if (magnitude < 0) magnitude = -magnitude;
  if (magnitude > 999) magnitude = 999;
  speed_text[3] = (char)('0' + magnitude % 10);
  if (magnitude >= 10) speed_text[2] = (char)('0' + (magnitude / 10) % 10);
  if (magnitude >= 100) speed_text[1] = (char)('0' + magnitude / 100);
  if (speed_rpm < 0)
    speed_text[(magnitude >= 100) ? 0 : ((magnitude >= 10) ? 1 : 2)] = '-';

  BoardDemo_FillRect(58U, y, 108U, 23U, ST7789_COLOR_BLACK);
  BoardDemo_FillRect(174U, y, 58U, 23U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(58U, y, speed_text, 3U, value_color);
  BoardDemo_DrawText(142U, (uint16_t)(y + 13U), "RPM", 1U, value_color);
  BoardDemo_DrawText(174U, (uint16_t)(y + 4U), status, 2U, status_color);
}

static void BoardDemo_DrawEncoderScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
  BoardDemo_DrawText(54U, 5U, (current_page == PAGE_OPENLOOP) ? "OPEN LOOP" : "MOTOR SPEED", 2U, ST7789_COLOR_CYAN);
  BoardDemo_DrawText(8U, 42U, "M1:", 2U, ST7789_COLOR_YELLOW);
  BoardDemo_DrawText(8U, 88U, "M2:", 2U, ST7789_COLOR_MAGENTA);
  BoardDemo_FillRect(2U, 32U, 4U, 34U, ST7789_COLOR_YELLOW);
  BoardDemo_FillRect(2U, 78U, 4U, 34U, ST7789_COLOR_MAGENTA);
  BoardDemo_UpdateEncoderScreen();
}



static void BoardDemo_UpdateEncoderScreen(void)
{
  BoardDemo_DrawSpeedValue(38U, &encoder1, encoder_speed_rpm[0],
                           ST7789_COLOR_YELLOW);
  BoardDemo_DrawSpeedValue(84U, &encoder2, encoder_speed_rpm[1],
                           ST7789_COLOR_MAGENTA);
}

/* Serial formatting happens only after EN is off; the current ISR only copies
 * bounded binary records to RAM. A complete dump has begin/end markers. */
static uint8_t BoardDemo_SendFrozenTrace(void)
{
  static char message[640];
  static uint32_t generation;
  static uint16_t cursor[2];
  static uint8_t began, finished;
  FOC_TraceInfo info = FOC_TraceGetInfo();
  if (info.generation != generation)
  {
    generation = info.generation;
    cursor[0] = cursor[1] = 0U;
    began = finished = 0U;
  }
  if (!info.frozen || finished || (info.count[0] == 0U && info.count[1] == 0U)) return 0U;
  if (huart3.gState != HAL_UART_STATE_READY) return 1U;
  int used = 0;
  uint16_t next_cursor[2] = {cursor[0],cursor[1]};
  uint8_t next_began = began, next_finished = finished;
  if (!began)
  {
    used = snprintf(message,sizeof(message),"trace_begin:%lu,%u,%u,%u,%lu\n",
      (unsigned long)generation, (unsigned)info.stop_state,
      (unsigned)info.count[0], (unsigned)info.count[1], (unsigned long)SystemCoreClock);
    next_began = 1U;
  }
  for (uint8_t n = 0U; n < 3U; ++n)
  {
    uint8_t i = (next_cursor[0] < info.count[0]) ? 0U : 1U;
    if (next_cursor[i] >= info.count[i]) break;
    FOC_TraceFrame f;
    if (!FOC_TraceRead((uint8_t)(i+1U),next_cursor[i],&f)) break;
    uint8_t outer = (f.payload.outer.encoder_us_flags & FOC_TRACE_OUTER_FLAG) != 0U;
    int size = snprintf(message + used,sizeof(message) - (size_t)used,
      "%s:%lu,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,",
      outer ? "outer_trace" : "trace",
      (unsigned long)generation,(unsigned)(i+1U),(unsigned)next_cursor[i],(unsigned long)f.cycle,
      (long)lroundf(f.ia*1000.0f),(long)lroundf(f.ib*1000.0f),
      (long)lroundf(f.id*1000.0f),(long)lroundf(f.iq*1000.0f),(long)lroundf(f.iq_target*1000.0f),
      (long)lroundf(f.vd*1000000.0f),(long)lroundf(f.vq*1000000.0f),(long)lroundf(f.angle*1000.0f));
    if (size <= 0 || size >= (int)sizeof(message)-used) return 1U;
    used += size;
    if (outer)
      size = snprintf(message+used,sizeof(message)-(size_t)used,"%d,%d,%d,%u\n",
        (int)f.payload.outer.velocity_mrad_s,(int)f.payload.outer.command_mrad_s,
        (int)f.payload.outer.request_ma,
        (unsigned)(f.payload.outer.encoder_us_flags & ~FOC_TRACE_OUTER_FLAG));
    else
      size = snprintf(message+used,sizeof(message)-(size_t)used,"%u,%u,%u\n",
        (unsigned)f.payload.pwm.compare[0],(unsigned)f.payload.pwm.compare[1],
        (unsigned)f.payload.pwm.compare[2]);
    if (size <= 0 || size >= (int)sizeof(message)-used) return 1U;
    used += size;
    next_cursor[i]++;
  }
  if (next_cursor[0] >= info.count[0] && next_cursor[1] >= info.count[1])
  {
    int size = snprintf(message+used,sizeof(message)-(size_t)used,"trace_end:%lu\n",(unsigned long)generation);
    if (size <= 0 || size >= (int)sizeof(message)-used) return 1U;
    used += size;
    next_finished = 1U;
  }
  if (used > 0 && HAL_UART_Transmit_IT(&huart3,(uint8_t *)message,(uint16_t)used) == HAL_OK)
  {
    cursor[0] = next_cursor[0]; cursor[1] = next_cursor[1];
    began = next_began; finished = next_finished;
  }
  return 1U;
}

static void BoardDemo_SendSpeedTelemetry(uint32_t now)
{
  /* Static buffer remains owned by the UART until the IT transfer finishes. */
  static char message[1152];
  uint8_t live = Trial_LiveOp();
  if (live)
  {
    if (now-speed_telemetry_timestamp < 20U || huart3.gState != HAL_UART_STATE_READY) return;
    speed_telemetry_timestamp = now;
    int n = snprintf(message,sizeof(message),
      "live:%u,%c,%lu,%u,%d,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%u,%u\n",
      (unsigned)Trial_Id(),(int)live,(unsigned long)now,(unsigned)TorqueControl_GetState(),
      (int)Trial_Target(),
      (long)lroundf(TorqueControl_GetPosition(1)*1000.f),(long)lroundf(TorqueControl_GetPosition(2)*1000.f),
      (long)lroundf(TorqueControl_GetVelocity(1)*1000.f),(long)lroundf(TorqueControl_GetVelocity(2)*1000.f),
      (int)TorqueControl_GetIq(1)*foc_encoder_direction[0],(int)TorqueControl_GetIq(2)*foc_encoder_direction[1],
      (int)TorqueControl_GetEffectiveTarget(1),(int)TorqueControl_GetEffectiveTarget(2),
      (unsigned)MotorUI_GetStatus(&ui),(unsigned)current_fault_code);
    /* Preserve unwrapped session angles in live/CSV and send the local
     * detent center separately for the dial after a mode change. */
    if (live=='g' && n>0 && n<(int)sizeof(message)) {
      int extra=snprintf(message+n,sizeof(message)-(size_t)n,"origin:%u,%ld,%ld\n",
        (unsigned)Trial_Id(),(long)lroundf(TorqueControl_KnobOrigin(0)*1000.f),
        (long)lroundf(TorqueControl_KnobOrigin(1)*1000.f));
      if (extra>0 && extra<(int)sizeof(message)-n) n+=extra;
    }
    {
      static uint8_t live_ntc_div;
      if (live_ntc_div == 0U && n>0 && n<(int)sizeof(message)) {
        int extra=snprintf(message+n,sizeof(message)-(size_t)n,"ntc:%d,%d,%u\n",
          (int)TorqueControl_GetNtcDeciC(0U), (int)TorqueControl_GetNtcDeciC(1U),
          (unsigned)TorqueControl_GetBusMv());
        if (extra>0 && extra<(int)sizeof(message)-n) n+=extra;
      }
      live_ntc_div = (uint8_t)((live_ntc_div + 1U) % 10U);
    }
    if (n>0 && n<(int)sizeof(message))
      (void)HAL_UART_Transmit_IT(&huart3,(uint8_t*)message,(uint16_t)n);
    return;
  }
  if (BoardDemo_SendFrozenTrace()) return;
  if (now - speed_telemetry_timestamp < SPEED_TELEMETRY_PERIOD_MS ||
      huart3.gState != HAL_UART_STATE_READY) return;
  speed_telemetry_timestamp = now;
  int length = snprintf(message, sizeof(message),
    "foc:%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%u,%lu,%lu,%lu,%lu,%lu,%u,%d,%d,%u,%d,%d,%d,%d\n",
    (unsigned)TorqueControl_GetState(), (unsigned)TorqueControl_GetMode(),
    (int)encoder_speed_rpm[0], (int)encoder_speed_rpm[1],
    (int)TorqueControl_GetId(1U), (int)TorqueControl_GetIq(1U),
    (int)TorqueControl_GetId(2U), (int)TorqueControl_GetIq(2U),
    (int)TorqueControl_GetEffectiveTarget(1U), (int)TorqueControl_GetEffectiveTarget(2U),
    (long)(TorqueControl_GetPosition(1U) * 1000.0f),
    (long)(TorqueControl_GetPosition(2U) * 1000.0f),
    (unsigned)current_fault_code, (unsigned long)foc_current_max_cycles,
    (unsigned long)foc_encoder_max_gap_ms,
    (unsigned long)foc_adc_irq_max_cycles,
    (unsigned long)foc_current_samples[0], (unsigned long)foc_current_samples[1],
    (unsigned)current_rate_valid,
    (int)foc_encoder_direction[0], (int)foc_encoder_direction[1],
    (unsigned)(OpenLoopMotor_IsRunning(1U) | (OpenLoopMotor_IsRunning(2U) << 1)),
    (int)current_ma[0], (int)current_ma[1], (int)current_ma[2], (int)current_ma[3]);
  if (length <= 0 || length >= (int)sizeof(message)) return;
  TorqueControl_AlignDiagnostic_t d;
  TorqueControl_GetAlignDiagnostic(&d);
  int extra = snprintf(message + length, sizeof(message) - (size_t)length,
    "align_diag:%u,%u,%d,%d,%d,%d,%lu,%d,%u,%d,%d,%d,%d,%lu,%d\n"
    "start_diag:%u,%u,%u,%u,%u,%u,%u,%u,%u\nstart_read:%u,%u\n",
    (unsigned)d.failed_motor,
    (unsigned)d.reason[0], (int)d.ia_ma[0], (int)d.ib_ma[0],
    (int)d.id_ma[0], (int)d.iq_ma[0], (unsigned long)d.samples[0], (int)d.travel_counts[0],
    (unsigned)d.reason[1], (int)d.ia_ma[1], (int)d.ib_ma[1],
    (int)d.id_ma[1], (int)d.iq_ma[1], (unsigned long)d.samples[1], (int)d.travel_counts[1],
    (unsigned)start_block_reason, (unsigned)current_fault_code, (unsigned)current_rate_valid,
    (unsigned)encoder1.spi_error, (unsigned)encoder1.parity_error, (unsigned)encoder1.no_magnet,
    (unsigned)encoder2.spi_error, (unsigned)encoder2.parity_error, (unsigned)encoder2.no_magnet,
    (unsigned)start_read_error[0], (unsigned)start_read_error[1]);
  if (extra <= 0 || extra >= (int)sizeof(message) - length) return;
  length += extra;
  extra = snprintf(message + length, sizeof(message) - (size_t)length,
    "align_travel:%u,%u,%d,%d,%ld,%d,%d,%ld\n",
    (unsigned)d.travel_failed_motor, (unsigned)FOC_ALIGN_TURNS,
    (int)d.expected_counts[0], (int)d.travel_counts[0], (long)d.effective_poles_milli[0],
    (int)d.expected_counts[1], (int)d.travel_counts[1], (long)d.effective_poles_milli[1]);
  if (extra <= 0 || extra >= (int)sizeof(message) - length) return;
  length += extra;
  TorqueControl_OwnerDiagnostic_t owner;
  TorqueControl_GetOwnerDiagnostic(&owner);
  extra = snprintf(message + length, sizeof(message) - (size_t)length,
    "owner_diag:%u,%u,%d,%d,%d,%d,%lu,%lu,%lu,%lu\n"
    "fw:foc-trial-20261228\ndemo:1\nknob:1\nknob_fx:1\ncurrent_live:1\nroute_status:%u\n",
    (unsigned)owner.checked_mask, (unsigned)owner.failed_pwm,
    (int)owner.norm_ma[0][0], (int)owner.norm_ma[0][1],
    (int)owner.norm_ma[1][0], (int)owner.norm_ma[1][1],
    (unsigned long)owner.samples[0][0], (unsigned long)owner.samples[0][1],
    (unsigned long)owner.samples[1][0], (unsigned long)owner.samples[1][1],
    (unsigned)TorqueControl_GetRouteMask());
  if (extra <= 0 || extra >= (int)sizeof(message) - length) return;
  length += extra;
  uint8_t mask = TorqueControl_GetRouteMask();
  TorqueControl_Mode_t control_mode = TorqueControl_GetMode();
  if (!mask && (control_mode == TORQUE_CONTROL_MODE_SPEED || control_mode == TORQUE_CONTROL_MODE_POSITION))
  {
    TorqueControl_SpeedDiagnostic_t s;
    TorqueControl_GetSpeedDiagnostic(&s);
    extra = snprintf(message+length,sizeof(message)-(size_t)length,
      "speed_diag:%ld,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%u,%u\n"
      "speed_cfg:%ld,%ld,%ld,%ld,%u\nspeed_kp2:%ld\n",
      (long)s.requested_rpm_milli,(long)s.command_rpm_milli[0],(long)s.command_rpm_milli[1],
      (long)s.velocity_rpm_milli[0],(long)s.velocity_rpm_milli[1],
      (int)s.request_ma[0],(int)s.request_ma[1],(int)s.target_ma[0],(int)s.target_ma[1],
      (int)s.integral_ma[0],(int)s.integral_ma[1],
      (unsigned)s.encoder_update_us[0],(unsigned)s.encoder_update_us[1],
      (long)lroundf(TorqueControl_SpeedKp()*1000000.0f),(long)lroundf(TorqueControl_SpeedKi()*1000000.0f),
      (long)lroundf(FOC_SPEED_IQ_SLEW_A_PER_S*1000.0f),(long)lroundf(FOC_SPEED_FILTER_S*1000000.0f),
      (unsigned)(FOC_SPEED_LOOP_MS*1000U),(long)lroundf(TorqueControl_AxisSpeedKp(2U)*1000000.0f));
    if (extra <= 0 || extra >= (int)sizeof(message)-length) return;
    length += extra;
  }
  if (mask && !TorqueControl_IsActive())
  {
    /* Repeat retained rows, so connecting after the stop still yields the
     * entire matrix. Nothing is formatted or transmitted while exciting it. */
    static uint8_t cursor;
    uint8_t row = cursor;
    for (uint8_t n=0U; n<FOC_ROUTE_CASES; ++n)
    {
      if (mask & (1U << row)) break;
      row = (uint8_t)((row+1U) % FOC_ROUTE_CASES);
    }
    TorqueControl_RouteRecord_t r;
    if (TorqueControl_GetRouteRecord(row,&r))
    {
      extra = snprintf(message + length,sizeof(message)-(size_t)length,
        "route_diag:%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%lu,%lu,%u,%u,%u,%lu,%lu,%lu\n",
        (unsigned)row,(unsigned)r.pwm,
        (unsigned)r.enable_mask,(unsigned)r.enable_readback,
        (int)r.norm_ma[0],(int)r.norm_ma[1],
        (int)r.physical_ma[0],(int)r.physical_ma[1],(int)r.physical_ma[2],(int)r.physical_ma[3],
        (unsigned long)r.samples[0],(unsigned long)r.samples[1],
        (unsigned)r.compare[0],(unsigned)r.compare[1],(unsigned)r.compare[2],
        (unsigned long)r.cr1,(unsigned long)r.ccer,(unsigned long)r.bdtr);
      if (extra <= 0 || extra >= (int)sizeof(message)-length) return;
      length += extra;
      cursor = (uint8_t)((row+1U) % FOC_ROUTE_CASES);
    }
  }
  extra = snprintf(message + length, sizeof(message) - (size_t)length,
    "absolute:%08lX%08lX%08lX,%u,%u,%u\n"
    "cal_status:%u,%u,%lu\nui_status:%u,%u,%u\nui_perf:%lu,%lu\npeak_rpm:%u,%u,%u\npeak_ms:%u,%u,%u\nrecover:%u\nstop_info:%u,%s,%u\nntc:%d,%d,%u\ntrial:%u,%u,%u\n",
    (unsigned long)HAL_GetUIDw0(),(unsigned long)HAL_GetUIDw1(),(unsigned long)HAL_GetUIDw2(),
    (unsigned)encoder1.raw_angle,(unsigned)encoder2.raw_angle,
    (unsigned)(last_angle_mask==3 && now-encoder_sample_timestamp<=5U),
    (unsigned)TorqueControl_HasCalibration(), (unsigned)TorqueControl_LastStartReusedCalibration(),
    (unsigned long)TorqueControl_CalibrationGeneration(),
    (unsigned)ui.page, (unsigned)ui.edit, (unsigned)MotorUI_GetStatus(&ui),
    (unsigned long)ui_render_max_cycles, (unsigned long)ui_flush_max_cycles,
    (unsigned)Trial_Id(), TorqueControl_PeakRpm(0), TorqueControl_PeakRpm(1),
    (unsigned)Trial_Id(), TorqueControl_PeakMs(0), TorqueControl_PeakMs(1),
    (unsigned)TorqueControl_RecoveryReady(),
    (unsigned)Trial_Id(), Trial_StopReason(), (unsigned)Trial_StopAxis(),
    (int)TorqueControl_GetNtcDeciC(0U), (int)TorqueControl_GetNtcDeciC(1U),
    (unsigned)TorqueControl_GetBusMv(),
    (unsigned)Trial_Id(), (unsigned)Trial_Status(), (unsigned)TorqueControl_AcquisitionReady());
  if (extra <= 0 || extra >= (int)sizeof(message) - length) return;
  length += extra;
  (void)HAL_UART_Transmit_IT(&huart3, (uint8_t *)message, (uint16_t)length);
}

static void BoardDemo_FormatCurrent(char text[5], int16_t value)
{
  int32_t magnitude = value;
  text[0] = ' ';
  text[1] = ' ';
  text[2] = ' ';
  text[3] = '0';
  text[4] = '\0';
  if (magnitude < 0) magnitude = -magnitude;
  if (magnitude > 999) magnitude = 999;
  text[3] = (char)('0' + magnitude % 10);
  if (magnitude >= 10) text[2] = (char)('0' + (magnitude / 10) % 10);
  if (magnitude >= 100) text[1] = (char)('0' + magnitude / 100);
  if (value < 0)
    text[(magnitude >= 100) ? 0 : ((magnitude >= 10) ? 1 : 2)] = '-';
}

static void BoardDemo_FormatRaw(char text[5], uint16_t raw)
{
  if (raw > 4095U) raw = 4095U;
  text[0] = (raw >= 1000U) ? (char)('0' + raw / 1000U) : ' ';
  text[1] = (raw >= 100U) ? (char)('0' + (raw / 100U) % 10U) : ' ';
  text[2] = (raw >= 10U) ? (char)('0' + (raw / 10U) % 10U) : ' ';
  text[3] = (char)('0' + raw % 10U);
  text[4] = '\0';
}

static void BoardDemo_UpdateCurrentScreen(void)
{
  static const uint16_t row_y[4] = {32U, 56U, 80U, 104U};
  static const char *labels[4] = {"M1A:", "M1B:", "M2A:", "M2B:"};
  static const uint16_t colors[4] = {
    ST7789_COLOR_YELLOW, ST7789_COLOR_GREEN,
    ST7789_COLOR_MAGENTA, ST7789_COLOR_CYAN
  };

  BoardDemo_FillRect(184U, 5U, 48U, 14U, 0x0842U);
  if ((current_sampling_ready == 0U) || (current_fault_code != 0U))
  {
    char fault_text[3] = {'A', '0', '\0'};
    if ((current_fault_code >= 11U) && (current_fault_code <= 14U))
    {
      fault_text[0] = 'O';
      fault_text[1] = (char)('0' + current_fault_code - 10U);
    }
    else if ((current_fault_code >= 21U) && (current_fault_code <= 24U))
    {
      fault_text[0] = 'N';
      fault_text[1] = (char)('0' + current_fault_code - 20U);
    }
    else if ((current_fault_code == 1U) || (current_fault_code == 2U))
    {
      fault_text[0] = 'A';
      fault_text[1] = (char)('0' + current_fault_code);
    }
    else if (current_fault_code == 31U || current_fault_code == 32U)
    {
      fault_text[0] = 'R';
      fault_text[1] = (char)('0' + current_fault_code - 30U);
    }
    BoardDemo_DrawText(190U, 8U, fault_text, 1U, ST7789_COLOR_RED);
  }
  else if (current_zero_count < CURRENT_ZERO_SAMPLES)
    BoardDemo_DrawText(190U, 8U, "CAL", 1U, ST7789_COLOR_YELLOW);
  else if (current_zero_valid == 0U)
    BoardDemo_DrawText(190U, 8U, "FAIL", 1U, ST7789_COLOR_RED);
  else if (current_software_mode != 0U)
  {
    const char *soft_status = "S0";
    if (current_trigger_seen_mask == 0x01U) soft_status = "S1";
    else if (current_trigger_seen_mask == 0x02U) soft_status = "S2";
    else if (current_trigger_seen_mask == 0x03U) soft_status = "S3";
    BoardDemo_DrawText(190U, 8U, soft_status, 1U, ST7789_COLOR_YELLOW);
  }
  else if (!current_rate_valid)
    BoardDemo_DrawText(190U, 8U, "RATE", 1U, ST7789_COLOR_YELLOW);
  else
    BoardDemo_DrawText(190U, 8U, "PASS", 1U, ST7789_COLOR_GREEN);

  for (uint8_t i = 0U; i < 4U; i++)
  {
    char current_text[5];
    char raw_text[5];
    BoardDemo_FormatCurrent(current_text, current_ma[i]);
    BoardDemo_FormatRaw(raw_text, current_raw[FOC_CurrentAdcIndex(i)]);
    BoardDemo_FillRect(8U, row_y[i], 224U, 17U, ST7789_COLOR_BLACK);
    BoardDemo_DrawText(8U, row_y[i], labels[i], 2U, colors[i]);
    BoardDemo_DrawText(62U, row_y[i], current_text, 2U, colors[i]);
    BoardDemo_DrawText(116U, row_y[i], "MA", 2U, ST7789_COLOR_WHITE);
    BoardDemo_DrawText(158U, (uint16_t)(row_y[i] + 4U), "R", 1U,
                       ST7789_COLOR_WHITE);
    BoardDemo_DrawText(166U, (uint16_t)(row_y[i] + 4U), raw_text, 1U,
                       ST7789_COLOR_WHITE);
  }
}

static void BoardDemo_DrawCurrentScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
  BoardDemo_DrawText(14U, 5U, "PHASE CURRENT", 2U, ST7789_COLOR_CYAN);
  BoardDemo_UpdateCurrentScreen();
}

static const char *BoardDemo_TorqueStateText(TorqueControl_State_t state,
                                              uint16_t *color)
{
  *color = ST7789_COLOR_WHITE;
  if (state == TORQUE_CONTROL_FAULT_OVERCURRENT)
  {
    *color = ST7789_COLOR_RED;
    return "OC FAULT";
  }
  if (state == TORQUE_CONTROL_FAULT_ENCODER)
  {
    *color = ST7789_COLOR_RED;
    return "ENC FAIL";
  }
  if (state == TORQUE_CONTROL_FAULT_OVERSPEED)
  {
    *color = ST7789_COLOR_RED;
    return "OVERSPEED";
  }
  if (state == TORQUE_CONTROL_FAULT_TIMEOUT)
  {
    *color = ST7789_COLOR_YELLOW;
    return "STOPPED";
  }
  if (state == TORQUE_CONTROL_FAULT_ADC) { *color = ST7789_COLOR_RED; return "ADC LOST"; }
  if (state == TORQUE_CONTROL_FAULT_ALIGNMENT)
  {
    static char detail[20];
    TorqueControl_AlignDiagnostic_t d;
    TorqueControl_GetAlignDiagnostic(&d);
    *color = ST7789_COLOR_RED;
    if (d.travel_failed_motor == 0U) return "ALIGN FAIL";
    (void)snprintf(detail, sizeof(detail), "M%u ALIGN FAIL", (unsigned)d.travel_failed_motor);
    return detail;
  }
  if (state == TORQUE_CONTROL_FAULT_SCHEDULER) { *color = ST7789_COLOR_RED; return "LOOP LATE"; }
  if (state == TORQUE_CONTROL_FAULT_CURRENT_TRACKING) { *color = ST7789_COLOR_RED; return "I TRACK FAIL"; }
  if (state == TORQUE_CONTROL_FAULT_THERMAL) { *color = ST7789_COLOR_RED; return "OVER TEMP"; }
  if (state == TORQUE_CONTROL_FAULT_BUS_VOLTAGE) { *color = ST7789_COLOR_RED; return "VBUS FAULT"; }
  if (state == TORQUE_CONTROL_FAULT_MOTOR_MAP)
  {
    if (TorqueControl_GetRouteMask() == 63U)
    {
      *color = ST7789_COLOR_YELLOW;
      return "MAP DATA READY";
    }
    *color = ST7789_COLOR_RED;
    return "MOTOR MAP FAIL";
  }
  if (state == TORQUE_CONTROL_FAULT_CURRENT_SENSE)
  {
    static char detail[20];
    TorqueControl_AlignDiagnostic_t d;
    TorqueControl_GetAlignDiagnostic(&d);
    *color = ST7789_COLOR_RED;
    if (d.failed_motor == 0U) return "PHASE FAIL";
    uint8_t reason = d.reason[d.failed_motor - 1U];
    const char *text = (reason == TORQUE_ALIGN_SENSE_LOW) ? "I LOW" :
                       (reason == TORQUE_ALIGN_SENSE_POLARITY) ? "I SIGN" :
                       (reason == TORQUE_ALIGN_SENSE_PHASE) ? "I PHASE" : "I SAMPLES";
    (void)snprintf(detail, sizeof(detail), "M%u %s", (unsigned)d.failed_motor, text);
    return detail;
  }
  *color = ST7789_COLOR_CYAN;
  return "READY";
}

static void BoardDemo_UpdateTorqueScreen(void)
{
  char target_text[5];
  char iq1_text[5];
  char iq2_text[5];
  uint16_t target_background = (torque_target_editing != 0U)
                               ? ST7789_COLOR_YELLOW : ST7789_COLOR_BLACK;
  uint16_t target_color = (torque_target_editing != 0U)
                          ? ST7789_COLOR_BLACK : ST7789_COLOR_WHITE;

  /* A complete framebuffer always restores the same rows on retry/exit. */

  uint8_t op=Trial_LiveOp();
  uint8_t linked=op=='h'||op=='l'||op=='r';
  BoardDemo_DrawText(8U, 32U, linked?"MAX:":"SET:", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawText(130U, 32U, "MA", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawText(8U, 61U, "M1 IQ:", 2U, ST7789_COLOR_YELLOW);
  BoardDemo_DrawText(150U, 61U, "MA", 2U, ST7789_COLOR_WHITE);
  BoardDemo_DrawText(8U, 86U, "M2 IQ:", 2U, ST7789_COLOR_MAGENTA);
  BoardDemo_DrawText(150U, 86U, "MA", 2U, ST7789_COLOR_WHITE);

  int16_t displayed=linked?Trial_Target():TorqueControl_GetTarget();
  BoardDemo_FormatCurrent(target_text, linked && displayed<0 ? -displayed : displayed);
  BoardDemo_FormatCurrent(iq1_text, TorqueControl_GetIq(1U));
  BoardDemo_FormatCurrent(iq2_text, TorqueControl_GetIq(2U));
  BoardDemo_FillRect(62U, 29U, 61U, 20U, target_background);
  BoardDemo_DrawText(66U, 32U, target_text, 2U, target_color);
  BoardDemo_FillRect(96U, 59U, 49U, 20U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(96U, 61U, iq1_text, 2U, ST7789_COLOR_YELLOW);
  BoardDemo_FillRect(96U, 84U, 49U, 20U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(96U, 86U, iq2_text, 2U, ST7789_COLOR_MAGENTA);

}

static void BoardDemo_DrawTorqueScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
  BoardDemo_DrawText(45U, 5U, "TORQUE CTRL", 2U, ST7789_COLOR_CYAN);
  BoardDemo_UpdateTorqueScreen();
}

__attribute__((optimize("O2")))
static int16_t BoardDemo_CurrentRawToMa(uint8_t index, uint16_t raw)
{
  static const int8_t current_sign[4] = {
    FOC_ADC0_CURRENT_SIGN, FOC_ADC1_CURRENT_SIGN,
    FOC_ADC2_CURRENT_SIGN, FOC_ADC3_CURRENT_SIGN
  };
  int32_t delta;
  int32_t measured_ma;
  if (index >= 4U) return 0;
  delta = (int32_t)raw - current_offset[index];
  measured_ma = (int32_t)(((int64_t)delta * ADC3_VDDA_MV * 1000L) /
                (4095L * CURRENT_GAIN_V_PER_V * CURRENT_SHUNT_MOHM));
  measured_ma *= current_sign[index];
  if (measured_ma > 32767) measured_ma = 32767;
  if (measured_ma < -32768) measured_ma = -32768;
  return (int16_t)measured_ma;
}

static void BoardDemo_CurrentProcess(uint32_t now)
{
  if ((current_sampling_ready == 0U) ||
      ((uint32_t)(now - current_sample_timestamp) <
       CURRENT_SAMPLE_PERIOD_MS)) return;
  current_sample_timestamp = now;

  if (current_software_mode == 0U)
  {
    /* The injected-complete callback latches both ADC pairs. This remains
       responsive while LCD and UART foreground transfers are blocking. */
    if (current_trigger_seen_mask != 0x03U)
    {
      if ((uint32_t)(now - current_trigger_timestamp) <
          CURRENT_TRIGGER_TIMEOUT_MS) return;

      /* Timer-triggered conversions did not arrive. Keep the analogue
         verification usable with an explicit software-trigger fallback. */
      (void)HAL_ADCEx_InjectedStop_IT(&hadc1);
      (void)HAL_ADCEx_InjectedStop_IT(&hadc2);
      CLEAR_BIT(hadc1.Instance->CR2, ADC_CR2_JEXTEN);
      CLEAR_BIT(hadc2.Instance->CR2, ADC_CR2_JEXTEN);
      current_software_mode = 1U;
      current_adc_fresh_mask = 0U;
      current_zero_count = 0U;
      current_zero_valid = 0U;
      current_calibration_timestamp = now;
      for (uint8_t i = 0U; i < 4U; i++)
      {
        current_zero_sum[i] = 0U;
        current_ma[i] = 0;
      }
      return;
    }

    /* TIM1 and TIM8 are independent, so their callbacks do not have to land
       in the same foreground interval. Watch each stream separately. */
    /* Take time and ISR-owned timestamps as one snapshot. An IRQ can otherwise
     * advance last_tick beyond foreground's old now and underflow unsigned age. */
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t check_now = HAL_GetTick();
    uint32_t age0 = check_now - current_adc_last_tick[0];
    uint32_t age1 = check_now - current_adc_last_tick[1];
    __set_PRIMASK(saved);
    if (age0 > CURRENT_STALE_TIMEOUT_MS || age1 > CURRENT_STALE_TIMEOUT_MS)
    {
      current_fault_code = (age0 > CURRENT_STALE_TIMEOUT_MS) ? 1U : 2U;
      current_sampling_ready = 0U;
      TorqueControl_SetAcquisitionReady(0U);
      return;
    }
  }
  else
  {
    if ((HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) ||
        (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK) ||
        (HAL_ADCEx_InjectedPollForConversion(&hadc1, 2U) != HAL_OK) ||
        (HAL_ADCEx_InjectedPollForConversion(&hadc2, 2U) != HAL_OK))
    {
      current_sampling_ready = 0U;
      return;
    }
    current_raw[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                        &hadc1, ADC_INJECTED_RANK_1);
    current_raw[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                        &hadc1, ADC_INJECTED_RANK_2);
    current_raw[2] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                        &hadc2, ADC_INJECTED_RANK_1);
    current_raw[3] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                        &hadc2, ADC_INJECTED_RANK_2);
  }

  if (current_zero_count < CURRENT_ZERO_SAMPLES)
  {
    if ((OpenLoopMotor_IsRunning(1U) != 0U) ||
        (OpenLoopMotor_IsRunning(2U) != 0U)) return;
    if ((uint32_t)(now - current_calibration_timestamp) <
        CURRENT_ZERO_SETTLE_MS) return;
    for (uint8_t i = 0U; i < 4U; i++)
    {
      if (current_zero_count == 0U)
      {
        current_min[i] = current_raw[i];
        current_max[i] = current_raw[i];
      }
      if (current_raw[i] < current_min[i]) current_min[i] = current_raw[i];
      if (current_raw[i] > current_max[i]) current_max[i] = current_raw[i];
      current_zero_sum[i] += current_raw[i];
    }
    current_zero_count++;
    if (current_zero_count == CURRENT_ZERO_SAMPLES)
    {
      current_fault_code = 0U;
      for (uint8_t i = 0U; i < 4U; i++)
      {
        current_offset[i] = (uint16_t)((current_zero_sum[i] +
                                CURRENT_ZERO_SAMPLES / 2U) /
                               CURRENT_ZERO_SAMPLES);
        if ((current_offset[i] < CURRENT_ADC_MIN_ZERO) ||
            (current_offset[i] > CURRENT_ADC_MAX_ZERO))
        {
          current_zero_valid = 0U;
          if (current_fault_code == 0U)
            current_fault_code = (uint8_t)(11U + i);
        }
        else if ((uint16_t)(current_max[i] - current_min[i]) >
                 CURRENT_ADC_MAX_NOISE)
        {
          current_zero_valid = 0U;
          if (current_fault_code == 0U)
            current_fault_code = (uint8_t)(21U + i);
        }
      }
      current_zero_valid = (current_fault_code == 0U) ? 1U : 0U;
    }
    return;
  }

  for (uint8_t i = 0U; i < 4U; i++)
  {
    uint8_t adc_index = FOC_CurrentAdcIndex(i);
    int32_t measured_ma = BoardDemo_CurrentRawToMa(adc_index, current_raw[adc_index]);
    current_ma[i] = (int16_t)(((int32_t)current_ma[i] * 7 +
                               measured_ma) / 8);
  }
}

static uint16_t BoardDemo_GetPositionDegrees(uint8_t index)
{
  int32_t counts = position_counts[index];
  uint32_t degrees;
  if (counts < 0) counts = -counts;
  degrees = ((uint32_t)counts * 360U + 8192U) / 16384U;
  return (degrees > 999U) ? 999U : (uint16_t)degrees;
}

static void BoardDemo_DrawPositionValue(uint16_t y, uint16_t degrees,
                                        uint16_t color)
{
  char text[4];
  text[0] = (degrees >= 100U) ? (char)('0' + degrees / 100U) : ' ';
  text[1] = (degrees >= 10U) ? (char)('0' + (degrees / 10U) % 10U) : ' ';
  text[2] = (char)('0' + degrees % 10U);
  text[3] = '\0';
  BoardDemo_FillRect(70U, y, 156U, 23U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(70U, y, text, 3U, color);
  BoardDemo_DrawText(130U, (uint16_t)(y + 13U), "DEG", 1U, color);
}

static void BoardDemo_DrawPositionScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
  BoardDemo_DrawText(72U, 5U, "POSITION", 2U, ST7789_COLOR_CYAN);
  BoardDemo_DrawText(8U, 42U, "M1:", 2U, ST7789_COLOR_YELLOW);
  BoardDemo_DrawText(8U, 88U, "M2:", 2U, ST7789_COLOR_MAGENTA);
  BoardDemo_FillRect(2U, 32U, 4U, 34U, ST7789_COLOR_YELLOW);
  BoardDemo_FillRect(2U, 78U, 4U, 34U, ST7789_COLOR_MAGENTA);
  BoardDemo_UpdatePositionScreen();
}

static void BoardDemo_UpdatePositionScreen(void)
{
  BoardDemo_DrawPositionValue(38U, BoardDemo_GetPositionDegrees(0U), ST7789_COLOR_YELLOW);
  BoardDemo_DrawPositionValue(84U, BoardDemo_GetPositionDegrees(1U), ST7789_COLOR_MAGENTA);
}

static void BoardDemo_EncoderProcess(uint32_t now)
{
  uint8_t encoder_valid_mask = 0U;
  TorqueControl_State_t torque_state_before = TorqueControl_GetState();

  if ((uint32_t)(now - encoder_sample_timestamp) >= ENCODER_SAMPLE_PERIOD_MS)
  {
    uint8_t encoder1_ok;
    uint8_t encoder2_ok;
    encoder_sample_timestamp = now;
    encoder1_ok = (MT6816_ReadAngle(&encoder1) == HAL_OK) ? 1U : 0U;
    encoder2_ok = (MT6816_ReadAngle(&encoder2) == HAL_OK) ? 1U : 0U;
    encoder_valid_mask = (uint8_t)(encoder1_ok | (encoder2_ok << 1));
    last_angle_mask=encoder_valid_mask;
  }

  if ((uint32_t)(now - encoder_speed_timestamp) >= ENCODER_SPEED_PERIOD_MS)
  {
    uint32_t elapsed_ms = (uint32_t)(now - encoder_speed_timestamp);
    uint16_t current_raw[2] = {encoder1.raw_angle, encoder2.raw_angle};
    encoder_speed_timestamp = now;

    if (encoder_speed_ready != 0U)
    {
      for (uint8_t i = 0U; i < 2U; i++)
      {
        int32_t signed_delta = (int32_t)current_raw[i] - encoder_last_raw[i];
        int32_t measured_rpm;
        int32_t filtered_rpm;
        if (signed_delta > 8192) signed_delta -= 16384;
        else if (signed_delta < -8192) signed_delta += 16384;

        /* Reject only a grossly corrupted frame. At the 20 ms estimator
           interval, 2048 counts corresponds to about 375 RPM, well above
           the application's hard speed limit. */
        if ((signed_delta > 2048) || (signed_delta < -2048))
        {
          /* Re-synchronize immediately. Keeping the old raw value here
             makes every later valid sample look like another large jump and
             leaves the displayed RPM frozen forever. */
          encoder_last_raw[i] = current_raw[i];
          encoder_speed_rpm[i] = 0;
          continue;
        }

        measured_rpm = (signed_delta * 60000L) /
                       (int32_t)(16384U * elapsed_ms);
        if (measured_rpm > 999) measured_rpm = 999;
        if (measured_rpm < -999) measured_rpm = -999;
        /* A 3/4 old-value filter added roughly 80 ms of phase lag and made
           the low-inertia motors enter a speed-control limit cycle. Keep one
           sample of smoothing while allowing braking torque to arrive in
           time. */
        filtered_rpm = ((int32_t)encoder_speed_rpm[i] + measured_rpm) / 2;
        if ((measured_rpm >= -1) && (measured_rpm <= 1) &&
            (filtered_rpm >= -2) && (filtered_rpm <= 2))
          filtered_rpm = 0;
        encoder_speed_rpm[i] = (int16_t)filtered_rpm;
        encoder_last_raw[i] = current_raw[i];
      }
    }
    else
    {
      encoder_speed_ready = 1U;
      encoder_last_raw[0] = current_raw[0];
      encoder_last_raw[1] = current_raw[1];
    }
  }

  {
    /* The controller estimates velocity from the fresh encoder samples.
       The slower integer RPM estimator above is only for display/telemetry. */
    TorqueControl_Process(now, encoder1.raw_angle, encoder2.raw_angle,
                          encoder_valid_mask,
                          encoder_speed_rpm[0], encoder_speed_rpm[1]);
    if ((torque_state_before == TORQUE_CONTROL_ALIGNING) &&
        (TorqueControl_GetState() == TORQUE_CONTROL_RUNNING))
    {
      /* The alignment snap is not motor running speed. Start the estimator
         again from the aligned rotor position. */
      encoder_speed_rpm[0] = 0;
      encoder_speed_rpm[1] = 0;
      encoder_last_raw[0] = encoder1.raw_angle;
      encoder_last_raw[1] = encoder2.raw_angle;
      encoder_speed_timestamp = now;
      encoder_speed_ready = 1U;
    }
  }
}

static uint8_t StartAngle(MT6816_Handle_t *e, uint8_t index)
{
  start_read_error[index] = 0U;
  if (MT6816_ReadAngle(e) == HAL_OK) return 1U;
  if (e->spi_error || e->parity_error)
  {
    start_read_error[index] = e->spi_error ? 1U : 2U;
    /* Only retry a transport failure, with both bridges still disabled. */
    return MT6816_ReadAngle(e) == HAL_OK;
  }
  start_read_error[index] = (e->no_magnet ? 4U : 0U) | (e->overspeed ? 8U : 0U);
  return 0U;
}

static uint8_t BoardDemo_StartReady(uint8_t needs_encoder)
{
  if (!current_sampling_ready || !current_zero_valid || current_software_mode ||
      current_fault_code || !current_rate_valid)
  {
    start_block_reason = 1U;
    return 0U;
  }
  if (!needs_encoder)
  {
    start_block_reason = 0U;
    return 1U; /* Open-loop diagnostics do not require an angle sensor. */
  }
  uint8_t ok1 = StartAngle(&encoder1, 0U);
  uint8_t ok2 = StartAngle(&encoder2, 1U);
  start_block_reason = !ok1 ? 2U : (!ok2 ? 3U : 0U);
  return (uint8_t)(ok1 && ok2);
}









static uint16_t BoardDemo_BatteryRawToMv(uint16_t raw)
{
  uint32_t battery_mv = (((uint32_t)raw * ADC3_VDDA_MV * BAT_DIVIDER_RATIO) +
                         2047U) / 4095U;
  return (battery_mv > 65535U) ? 65535U : (uint16_t)battery_mv;
}

static int16_t BoardDemo_NtcRawToDeciC(uint16_t raw)
{
  if ((raw <= 1U) || (raw >= 4094U)) return FOC_NTC_INVALID_DECI_C;
  float resistance = (10000.0f * (float)raw) / (4095.0f - (float)raw);
  float kelvin = 1.0f / ((1.0f / 298.15f) +
                         (logf(resistance / 10000.0f) / 3380.0f));
  float celsius = kelvin - 273.15f;
  int32_t deci = (int32_t)(celsius * 10.0f + ((celsius >= 0.0f) ? 0.5f : -0.5f));
  if (deci > 999) deci = 999;
  if (deci < -999) deci = -999;
  return (int16_t)deci;
}

static void BoardDemo_DrawBatteryValue(uint16_t x, uint16_t y, uint16_t raw)
{
  char text[7];
  uint32_t battery_mv = BoardDemo_BatteryRawToMv(raw);
  uint16_t centivolts = (uint16_t)((battery_mv + 5U) / 10U);

  if (centivolts > 9999U) centivolts = 9999U;
  text[0] = (char)('0' + ((centivolts / 1000U) % 10U));
  text[1] = (char)('0' + ((centivolts / 100U) % 10U));
  text[2] = '.';
  text[3] = (char)('0' + ((centivolts / 10U) % 10U));
  text[4] = (char)('0' + (centivolts % 10U));
  text[5] = 'V';
  text[6] = '\0';
  BoardDemo_FillRect(x, y, 108U, 22U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(x, y, text, 3U, ST7789_COLOR_YELLOW);
}

static void BoardDemo_DrawTemperatureValue(uint16_t x, uint16_t y,
                                            uint16_t raw, uint16_t color)
{
  char text[7];
  int32_t temperature_deci = BoardDemo_NtcRawToDeciC(raw);

  if (temperature_deci == FOC_NTC_INVALID_DECI_C)
  {
    text[0] = '-'; text[1] = '-'; text[2] = '-';
    text[3] = '-'; text[4] = 'C'; text[5] = ' '; text[6] = '\0';
  }
  else
  {
    text[0] = (temperature_deci < 0) ? '-' : ' ';
    if (temperature_deci < 0) temperature_deci = -temperature_deci;
    text[1] = (char)('0' + ((temperature_deci / 100) % 10));
    text[2] = (char)('0' + ((temperature_deci / 10) % 10));
    text[3] = '.';
    text[4] = (char)('0' + (temperature_deci % 10));
    text[5] = 'C';
    text[6] = '\0';
  }

  BoardDemo_FillRect(x, y, 108U, 22U, ST7789_COLOR_BLACK);
  BoardDemo_DrawText(x, y, text, 3U, color);
}

static void BoardDemo_DrawAdcScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 25U, 0x0842U);
  BoardDemo_DrawText(88U, 5U, "ADC3", 2U, ST7789_COLOR_CYAN);

  BoardDemo_DrawText(12U, 37U, "BAT:", 2U, ST7789_COLOR_YELLOW);
  BoardDemo_DrawText(12U, 72U, "NTC1:", 2U, ST7789_COLOR_GREEN);
  BoardDemo_DrawText(12U, 105U, "NTC2:", 2U, ST7789_COLOR_MAGENTA);

  BoardDemo_FillRect(4U, 29U, 4U, 28U, ST7789_COLOR_YELLOW);
  BoardDemo_FillRect(4U, 64U, 4U, 28U, ST7789_COLOR_GREEN);
  BoardDemo_FillRect(4U, 97U, 4U, 28U, ST7789_COLOR_MAGENTA);
  BoardDemo_UpdateAdcScreen();
}

static void BoardDemo_UpdateAdcScreen(void)
{
  if (adc3_sample_count > 0U)
  {
    for (uint8_t i = 0U; i < 3U; i++)
    {
      adc3_average[i] = (uint16_t)(adc3_sum[i] / adc3_sample_count);
      adc3_sum[i] = 0U;
    }
    adc3_sample_count = 0U;
  }

  BoardDemo_DrawBatteryValue(104U, 34U, adc3_average[0]);
  BoardDemo_DrawTemperatureValue(104U, 69U, adc3_average[1], ST7789_COLOR_GREEN);
  BoardDemo_DrawTemperatureValue(104U, 102U, adc3_average[2], ST7789_COLOR_MAGENTA);
}

static void BoardDemo_AdcProcess(uint32_t now)
{
  if (adc3_conversion_done != 0U)
  {
    static uint16_t adc3_filt[3];
    static uint8_t adc3_filt_ready;
    adc3_conversion_done = 0U;
    for (uint8_t i = 0U; i < 3U; i++)
    {
      uint16_t sample = adc3_dma_values[i];
      adc3_sum[i] += sample;
      adc3_average[i] = sample;
      adc3_filt[i] = adc3_filt_ready
        ? (uint16_t)(((uint32_t)adc3_filt[i] * 7U + sample + 4U) / 8U)
        : sample;
    }
    adc3_filt_ready = 1U;
    if (adc3_sample_count < UINT16_MAX) adc3_sample_count++;
    TorqueControl_UpdateBusAndTemp(
      BoardDemo_BatteryRawToMv(adc3_filt[0]),
      BoardDemo_NtcRawToDeciC(adc3_filt[1]),
      BoardDemo_NtcRawToDeciC(adc3_filt[2]));
  }

  if ((adc3_conversion_active == 0U) &&
      ((uint32_t)(now - adc3_sample_timestamp) >= ADC3_SAMPLE_PERIOD_MS))
  {
    adc3_sample_timestamp = now;
    if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)adc3_dma_values, 3U) == HAL_OK)
    {
      adc3_conversion_active = 1U;
    }
  }
}

static void BoardDemo_DrawFooter(void)
{
  MotorUI_Status status = MotorUI_GetStatus(&ui);
  uint16_t color = ST7789_COLOR_CYAN;
  const char *text = "READY", *hint = "KEY3 EDIT";
  if (current_page == PAGE_POSITION) hint = "KEY3 START";
  if (current_page == PAGE_CALIBRATE) hint = "KEY3 RECAL";
  switch (status)
  {
    case MOTOR_UI_FAULT:
      text = BoardDemo_TorqueStateText(TorqueControl_GetState(), &color);
      hint = "KEY3 ACK"; break;
    case MOTOR_UI_BLOCKED:
      text = ui.blocked == 1U ? "WAIT ADC" : ui.blocked == 2U ? "M1 ENC FAIL" :
             ui.blocked == 3U ? "M2 ENC FAIL" : "START BLOCK";
      color = ST7789_COLOR_RED; hint = "KEY3 RETRY"; break;
    case MOTOR_UI_WAIT_ADC: text = "WAIT ADC"; color = ST7789_COLOR_YELLOW; break;
    case MOTOR_UI_EDITING: text = "EDIT"; hint = "KEY3 START"; color = ST7789_COLOR_YELLOW; break;
    case MOTOR_UI_CALIBRATING: text = "CALIBRATING"; hint = "KEY3 STOP"; color = ST7789_COLOR_YELLOW; break;
    case MOTOR_UI_RUNNING: text = "RUNNING"; hint = "KEY3 STOP"; color = ST7789_COLOR_GREEN; break;
    case MOTOR_UI_HOLD: text = "HOLD"; hint = "KEY3 STOP"; color = ST7789_COLOR_GREEN; break;
    case MOTOR_UI_STOPPED: text = "STOPPED"; break;
    case MOTOR_UI_CAL_READY: text = "CAL READY"; color = ST7789_COLOR_GREEN; break;
    case MOTOR_UI_NEEDS_CAL: text = "NEEDS CAL"; hint = "KEY3 START"; color = ST7789_COLOR_YELLOW; break;
    default: break;
  }
  BoardDemo_FillRect(0U, 113U, 240U, 22U, ST7789_COLOR_BLACK);
  if (Trial_Status() == 1U && (current_page == PAGE_ENCODER || current_page == PAGE_POSITION))
  {
    char target[24];
    (void)snprintf(target, sizeof(target), "SET %d %s", (int)Trial_Target(),
                   current_page == PAGE_ENCODER ? "RPM" : "DEG");
    BoardDemo_DrawText(8U, 113U, target, 1U, ST7789_COLOR_WHITE);
  }
  else if (current_page == PAGE_ENCODER || current_page == PAGE_OPENLOOP)
  {
    char target[24];
    (void)snprintf(target, sizeof(target), "SET %d RPM", (int)OpenLoopMotor_GetTargetRpm());
    BoardDemo_DrawText(8U, 113U, target, 1U, speed_target_editing ? ST7789_COLOR_YELLOW : ST7789_COLOR_WHITE);
  }
  BoardDemo_DrawText(8U, 125U, text, 1U, color);
  BoardDemo_DrawText(164U, 125U, hint, 1U, ST7789_COLOR_WHITE);
  if (ui.edit != MOTOR_UI_EDIT_NONE)
    BoardDemo_DrawText(164U, 113U, "HOLD EXIT", 1U, ST7789_COLOR_YELLOW);
}

static void BoardDemo_DrawCalibrationScreen(void)
{
  BoardDemo_FillScreen(ST7789_COLOR_BLACK);
  BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
  BoardDemo_DrawText(60U, 5U, "CALIBRATE", 2U, ST7789_COLOR_CYAN);
  BoardDemo_DrawText(8U, 38U, TorqueControl_HasCalibration() ? "CALIBRATION READY" : "FIRST START CALIBRATES", 1U, ST7789_COLOR_WHITE);
  BoardDemo_DrawText(8U, 60U, "NORMAL STOP KEEPS ZERO", 1U, ST7789_COLOR_GREEN);
  BoardDemo_DrawText(8U, 82U, "POWER OFF RESETS ZERO", 1U, ST7789_COLOR_YELLOW);
}

static int BoardDemo_DisplayMode(uint8_t op, int value)
{
  switch (op) {
    case 'o': return LCD_OPEN;
    case 'v': return LCD_SPEED;
    case 'p': return LCD_POSITION;
    case 'h': case 'l': case 'r': return LCD_LINK;
    case 'z': return LCD_CAL;
    case 'g':
      switch(value) {
        case KNOB_TEETH: return LCD_RATCHET;
        case KNOB_SPRING: return LCD_SPRING;
        case KNOB_FREE: return LCD_FREE;
        case KNOB_GLIDE: return LCD_GLIDE;
        case KNOB_HOME: return LCD_HOME;
        default: return value>=KNOB_DAMPED ? LCD_DAMP : LCD_GEAR;
      }
    default: return LCD_CURRENT;
  }
}

enum { UI_FULL, UI_ICON, UI_GEARS, UI_UNCHANGED };
static uint8_t update_area;
static int previous_mode=-1, previous_state, previous_value;
static uint32_t last_full;
static LcdMotion previous_motion;

static void BoardDemo_ModeFrame(int mode,int state,int value)
{
  uint32_t now=HAL_GetTick();
  int full=mode!=previous_mode || state!=previous_state || value!=previous_value ||
           ST7789_NeedsFullFrame() || now-last_full>=3000U;
  int dynamic=(state==LCD_LIVE || state==LCD_HOLD) && mode!=LCD_CAL;
  LcdMotion sample={0};
  if(dynamic) {
    for(int k=0;k<2;k++) {
      if(mode==LCD_CURRENT) {
        sample.iq[k]=TorqueControl_GetIq(k+1)*foc_encoder_direction[k];
      } else if(mode==LCD_OPEN) {
        sample.speed[k]=encoder_speed_rpm[k];
      } else {
        if(mode!=LCD_SPEED) {
          float a=TorqueControl_GetPosition(k+1);
          if(mode>=LCD_GEAR && mode<=LCD_DAMP) a-=TorqueControl_KnobOrigin(k);
          float d=-a*(180.0f/FOC_PI);
          if(mode==LCD_GEAR || mode==LCD_SPRING || mode==LCD_DAMP)
            d=FOC_Clamp(d,-100.0f,100.0f);
          else d=remainderf(d,360.0f);
          sample.angle[k]=(int16_t)lroundf(d);
        }
        if(mode==LCD_SPEED || mode==LCD_FREE || mode==LCD_GLIDE)
          sample.speed[k]=(int16_t)lroundf(TorqueControl_GetVelocity(k+1)*(60.0f/FOC_TWO_PI));
      }
    }
  }
  if(!full && (!dynamic || !memcmp(&sample,&previous_motion,sizeof sample))) {
    update_area=UI_UNCHANGED;
    return;
  }
  if(full) {
    LcdMode_Draw(render_buffer,mode,state,value,now);
    previous_mode=mode; previous_state=state; previous_value=value;
    last_full=now;
  } else update_area=mode==LCD_GEAR ? UI_GEARS : UI_ICON;
  if(dynamic) LcdMode_Update(render_buffer,mode,&sample);
  previous_motion=sample;
}

static void BoardDemo_DrawPage(uint8_t page)
{
  MotorUI_Status status=MotorUI_GetStatus(&ui);
  uint8_t op=Trial_LiveOp();
  int16_t detail=0;
  int value=op ? Trial_Target() : 0;
  int state=LCD_IDLE;
  /* Preserve fault, local editing and diagnostic pages. */
  if (!current_fault_code && status!=MOTOR_UI_FAULT && status!=MOTOR_UI_BLOCKED &&
      status!=MOTOR_UI_EDITING && status!=MOTOR_UI_WAIT_ADC) {
    if (status==MOTOR_UI_CALIBRATING || op=='z') {
      op='z';
      state=LCD_ALIGN;
    } else if (MotorUI_IsRunning()) {
      state=status==MOTOR_UI_HOLD ? LCD_HOLD : LCD_LIVE;
      if (op=='l') value=2;
      if (op=='r') value=3;
      if (op=='h') value=value<0 ? -1 : 1;
    } else if ((op=Trial_DisplayMode(&detail))!=0) {
      value=detail;
      state=LCD_SELECTED;
    }
    if (!op) {
      if (page==PAGE_OPENLOOP || page==PAGE_ENCODER) {
        op=page==PAGE_OPENLOOP ? 'o' : 'v';
        value=OpenLoopMotor_GetTargetRpm();
      } else if (page==PAGE_POSITION) op='p';
      else if (page==PAGE_TORQUE) { op='i'; value=TorqueControl_GetTarget(); }
    }
    if (op) {
      int mode=BoardDemo_DisplayMode(op,value);
      BoardDemo_ModeFrame(mode,state,value);
      return;
    }
  }
  previous_mode=-1;
  if (page == PAGE_FLASH) BoardDemo_DrawFlashScreen();
  else if (page == PAGE_ADC) BoardDemo_DrawAdcScreen();
  else if (page == PAGE_ENCODER || page == PAGE_OPENLOOP) BoardDemo_DrawEncoderScreen();
  else if (page == PAGE_POSITION) BoardDemo_DrawPositionScreen();
  else if (page == PAGE_CURRENT) BoardDemo_DrawCurrentScreen();
  else if (page == PAGE_CALIBRATE) BoardDemo_DrawCalibrationScreen();
  else BoardDemo_DrawTorqueScreen();
  if (page == PAGE_ENCODER || page == PAGE_OPENLOOP || page == PAGE_POSITION ||
      page == PAGE_TORQUE || page == PAGE_CALIBRATE) BoardDemo_DrawFooter();
  else if (MotorUI_GetStatus(&ui) == MOTOR_UI_FAULT)
  {
    uint16_t color;
    const char *text = BoardDemo_TorqueStateText(TorqueControl_GetState(), &color);
    BoardDemo_FillRect(0U, 0U, 240U, 24U, 0x0842U);
    BoardDemo_DrawText(8U, 9U, text, 1U, color);
    BoardDemo_DrawText(164U, 9U, "KEY3 ACK", 1U, ST7789_COLOR_WHITE);
  }
}



static int8_t BoardDemo_ReadRotary(void)
{
  int8_t step = 0;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (rotary_pending_steps > 0)
  {
    rotary_pending_steps--;
    step = 1;
  }
  else if (rotary_pending_steps < 0)
  {
    rotary_pending_steps++;
    step = -1;
  }
  if (primask == 0U) __enable_irq();
  return step;
}

static void BoardDemo_ResetRotary(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  rotary_pending_steps = 0;
  rotary_accumulator = 0;
  rotary_last_state = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_SET ? 2U : 0U) |
                      (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_SET ? 1U : 0U);
  __set_PRIMASK(saved);
}

void BoardDemo_Tick1ms(void)
{
  static const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
  };
  uint8_t state = 0U;
  uint8_t transition;

  if (rotary_initialized == 0U) return;

  if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_SET) state |= 2U;
  if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_SET) state |= 1U;
  if (state == rotary_last_state) return;

  transition = (uint8_t)((rotary_last_state << 2) | state);
  rotary_last_state = state;
  rotary_accumulator += transition_table[transition];
  if (rotary_accumulator >= 4)
  {
    rotary_accumulator = 0;
    if (rotary_pending_steps > -8) rotary_pending_steps--;
  }
  else if (rotary_accumulator <= -4)
  {
    rotary_accumulator = 0;
    if (rotary_pending_steps < 8) rotary_pending_steps++;
  }
}

static void BoardDemo_UpdateRgb(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t motor_running = (uint8_t)(OpenLoopMotor_IsRunning(1U) |
                                    OpenLoopMotor_IsRunning(2U) |
                                    TorqueControl_IsActive());
  uint8_t state_changed = (motor_running != rgb_motor_state) ? 1U : 0U;
  uint8_t brightness;

  if ((state_changed == 0U) &&
      ((uint32_t)(now - rgb_breath_timestamp) < RGB_BREATH_PERIOD_MS)) return;
  if (WS2812_IsBusy() != 0U) return;

  if (state_changed == 0U)
  {
    if (rgb_breath_up != 0U)
    {
      if (++rgb_breath_level >= RGB_BREATH_STEPS)
      {
        rgb_breath_level = RGB_BREATH_STEPS;
        rgb_breath_up = 0U;
      }
    }
    else
    {
      if (rgb_breath_level > 0U) rgb_breath_level--;
      if (rgb_breath_level == 0U) rgb_breath_up = 1U;
    }
  }

  /* Quadratic brightness gives a softer, more natural breathing effect. */
  brightness = (uint8_t)(2U +
               ((uint32_t)rgb_breath_level * rgb_breath_level * 46U) /
               (RGB_BREATH_STEPS * RGB_BREATH_STEPS));

  if (motor_running != 0U)
  {
    WS2812_SetPixel(0U, brightness, 0U, 0U);
    WS2812_SetPixel(1U, brightness, 0U, 0U);
  }
  else
  {
    WS2812_SetPixel(0U, 0U, brightness, 0U);
    WS2812_SetPixel(1U, 0U, brightness, 0U);
  }
  if (WS2812_Show() == HAL_OK)
  {
    rgb_motor_state = motor_running;
    rgb_breath_timestamp = now;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC3)
  {
    adc3_conversion_active = 0U;
    adc3_conversion_done = 1U;
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1 || hadc->Instance == ADC2)
  {
    current_fault_code = (hadc->Instance == ADC1) ? 1U : 2U;
    current_sampling_ready = 0U;
    TorqueControl_SetAcquisitionReady(0U);
  }
  else if (hadc->Instance == ADC3)
  {
    adc3_conversion_active = 0U;
  }
}

__attribute__((optimize("O2")))
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t base;
  uint8_t mask;
  if (hadc->Instance == ADC1)
  {
    base = 0U;
    mask = 0x01U;
  }
  else if (hadc->Instance == ADC2)
  {
    base = 2U;
    mask = 0x02U;
  }
  else
  {
    return;
  }

  current_raw[base] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                      hadc, ADC_INJECTED_RANK_1);
  current_raw[base + 1U] = (uint16_t)HAL_ADCEx_InjectedGetValue(
                                      hadc, ADC_INJECTED_RANK_2);
  current_adc_fresh_mask |= mask;
  current_trigger_seen_mask |= mask;
  current_adc_last_tick[base / 2U] = HAL_GetTick();

  if ((current_zero_valid != 0U) && (current_software_mode == 0U))
  {
    uint8_t motor = FOC_CurrentMotorFromAdcGroup((uint8_t)(base / 2U));
    uint8_t phase = (uint8_t)(2U * (motor - 1U));
    uint8_t adc_a = FOC_CurrentAdcIndex(phase);
    uint8_t adc_b = FOC_CurrentAdcIndex((uint8_t)(phase + 1U));
    TorqueControl_CurrentSample(motor,
      BoardDemo_CurrentRawToMa(adc_a, current_raw[adc_a]),
      BoardDemo_CurrentRawToMa(adc_b, current_raw[adc_b]));
  }
}

static uint8_t trial_rx;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart != &huart3) return;
  if (!uart->ErrorCode) Trial_Byte(trial_rx);
  (void)HAL_UART_Receive_IT(uart, &trial_rx, 1U);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart3) {
    __HAL_UART_CLEAR_OREFLAG(uart);
    if (uart->RxState == HAL_UART_STATE_READY)
      (void)HAL_UART_Receive_IT(uart, &trial_rx, 1U);
  }
}
static uint8_t TrialReady(uint16_t *a, uint16_t *b)
{
  if (HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_RESET ||
      !BoardDemo_StartReady(1U)) return 0U;
  *a = encoder1.raw_angle;
  *b = encoder2.raw_angle;
  return 1U;
}

void BoardDemo_Init(void)
{
  uint32_t now;

  Buzzer_Init();

  lcd_ready = (ST7789_Init(&hspi3) == HAL_OK) ? 1U : 0U;
  W25Q32_Init(&hspi3);
  /* SPI3 is shared with the LCD: inspect flash before any queued frame. */
  if (W25Q32_ReadJedecId(flash_test_result.jedec_id) == HAL_OK)
    flash_test_result.id_ok = (uint8_t)(flash_test_result.jedec_id[0] == 0xEFU &&
      flash_test_result.jedec_id[1] == 0x40U && flash_test_result.jedec_id[2] == 0x16U);
  MT6816_Init(&encoder1, &hspi1, ENC1_SPI_CS_GPIO_Port, ENC1_SPI_CS_Pin);
  MT6816_Init(&encoder2, &hspi2, ENC2_SPI_CS_GPIO_Port, ENC2_SPI_CS_Pin);
  OpenLoopMotor_Init();
  TorqueControl_Init();
  (void)HAL_UART_Receive_IT(&huart3, &trial_rx, 1U);

  WS2812_Init(&htim4, TIM_CHANNEL_1);
  Buzzer_Play(3U, 150U, 150U);
  /* The board LED is active-low: RESET turns it on. */
  HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin, GPIO_PIN_RESET);
  now = HAL_GetTick();
  led_timestamp = now;
  screen_timestamp = now;
  adc3_sample_timestamp = now;
  encoder_sample_timestamp = now;
  encoder_speed_timestamp = now;
  current_sample_timestamp = now;
  current_trigger_timestamp = now;
  current_calibration_timestamp = now;
  encoder_last_raw[0] = 0U;
  encoder_last_raw[1] = 0U;
  encoder_speed_rpm[0] = 0U;
  encoder_speed_rpm[1] = 0U;
  encoder_speed_ready = 0U;
  MotorUI_Init(&ui);
  speed_telemetry_timestamp = now;
  current_zero_count = 0U;
  current_zero_valid = 0U;
  current_adc_fresh_mask = 0U;
  current_trigger_seen_mask = 0U;
  current_adc_last_tick[0] = now;
  current_adc_last_tick[1] = now;
  current_fault_code = 0U;
  current_software_mode = 0U;
  current_rate_valid = 0U;
  current_rate_tick = now;
  current_rate_samples[0] = current_rate_samples[1] = 0U;
  for (uint8_t i = 0U; i < 4U; i++)
  {
    current_raw[i] = 0U;
    current_offset[i] = 0U;
    current_min[i] = 0U;
    current_max[i] = 0U;
    current_zero_sum[i] = 0U;
    current_ma[i] = 0;
  }

  /* Initialize all shared state before enabling the ADC interrupts. */
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 4000U);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, 4000U);
  current_sampling_ready = 1U;
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
  {
    current_sampling_ready = 0U;
    current_fault_code = 1U;
  }
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4) != HAL_OK)
  {
    current_sampling_ready = 0U;
    current_fault_code = 2U;
  }
  if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
  {
    current_sampling_ready = 0U;
    current_fault_code = 1U;
  }
  if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
  {
    current_sampling_ready = 0U;
    current_fault_code = 2U;
  }
  position_counts[0] = 0;
  position_counts[1] = 0;
  rotary_last_state = 0U;
  if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_SET)
    rotary_last_state |= 2U;
  if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_SET)
    rotary_last_state |= 1U;
  rotary_accumulator = 0;
  rotary_pending_steps = 0;
  rotary_initialized = 1U;
  current_page = PAGE_ENCODER;
  adc3_conversion_done = 0U;
  adc3_conversion_active = 0U;
  adc3_sample_count = 0U;
  for (uint8_t i = 0U; i < 3U; i++)
  {
    adc3_sum[i] = 0U;
    adc3_average[i] = 0U;
  }
  if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)adc3_dma_values, 3U) == HAL_OK)
  {
    adc3_conversion_active = 1U;
  }
  rgb_motor_state = 0xFFU;
  rgb_breath_level = 0U;
  rgb_breath_up = 1U;
  rgb_breath_timestamp = now;
  intro_start = HAL_GetTick();
  intro_active = 1U;
}

void BoardDemo_Process(void)
{
  uint32_t now = HAL_GetTick();
  Buzzer_Process();
  BoardDemo_AdcProcess(now);
  BoardDemo_CurrentProcess(now);
  /* Verify actual interrupt cadence; software-trigger fallback never qualifies.
   * This catches missing/double PWM triggers before enabling either bridge. */
  if (!current_zero_valid || current_software_mode)
  {
    current_rate_valid = 0U;
    current_rate_tick = now;
    current_rate_samples[0] = foc_current_samples[0];
    current_rate_samples[1] = foc_current_samples[1];
  }
  else if (now - current_rate_tick >= 100U)
  {
    float expected = TorqueControl_ExpectedSampleHz() *
                     ((float)(now - current_rate_tick) * 0.001f);
    current_rate_valid = 1U;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
      uint32_t count = foc_current_samples[i] - current_rate_samples[i];
      current_rate_samples[i] = foc_current_samples[i];
      if (fabsf((float)count - expected) > expected * FOC_SAMPLE_RATE_TOLERANCE)
      {
        current_rate_valid = 0U;
        current_fault_code = (uint8_t)(31U + i);
      }
    }
    current_rate_tick = now;
  }
  BoardDemo_EncoderProcess(now);
  OpenLoopMotor_Process();
  TorqueControl_SetAcquisitionReady((uint8_t)(current_sampling_ready && current_zero_valid &&
    current_rate_valid && !current_software_mode && !current_fault_code));
  static uint8_t previous_running;
  MotorUI_Tick(&ui);
  uint8_t running = MotorUI_IsRunning();
  if (previous_running != running) BoardDemo_ResetRotary();
  int8_t step = BoardDemo_ReadRotary(); /* Drain even during motion. */
  uint8_t button = OpenLoopMotor_TakeButtonPress();
  if (button || step || running || Trial_LiveOp() || current_fault_code ||
      MotorUI_GetStatus(&ui)==MOTOR_UI_FAULT || now-intro_start>=1400U) intro_active=0;
  if (step && !button && Trial_LiveOp()=='g' && TorqueControl_Gear()) {
    TorqueControl_SetGear((int)TorqueControl_Gear()+step);
    step=0;
  }
  if (button == MOTOR_BUTTON_CANCEL || button == MOTOR_BUTTON_STOP)
  {
    BoardDemo_ResetRotary();
    MotorUI_Cancel(&ui);
  }
  else if (button == MOTOR_BUTTON_SHORT)
  {
    uint8_t blocked = 0U;
    int16_t preview_detail;
    uint8_t viewing = Trial_DisplayMode(&preview_detail) && !running;
    if (!viewing && MotorUI_WantsStart(&ui))
    {
      (void)BoardDemo_StartReady((uint8_t)(ui.page != PAGE_OPENLOOP));
      blocked = start_block_reason;
    }
    BoardDemo_ResetRotary();
    /* First press leaves host preview without starting a hidden local page. */
    if (!viewing) MotorUI_Key(&ui, encoder1.raw_angle, encoder2.raw_angle, blocked);
    if (ui.page == PAGE_POSITION && TorqueControl_IsActive())
      position_counts[0] = position_counts[1] = 0;
  }
  else if (!running) MotorUI_Rotate(&ui, step);
  Trial_Process(&ui, button || step, TrialReady);
  MotorUI_Tick(&ui);
  previous_running = MotorUI_IsRunning();
  if (TorqueControl_GetState() == TORQUE_CONTROL_RUNNING && TorqueControl_GetMode() == TORQUE_CONTROL_MODE_POSITION)
  {
    position_counts[0] = (int32_t)(TorqueControl_GetPosition(1U) * (16384.0f / FOC_TWO_PI));
    position_counts[1] = (int32_t)(TorqueControl_GetPosition(2U) * (16384.0f / FOC_TWO_PI));
  }
  BoardDemo_SendSpeedTelemetry(now);
  BoardDemo_UpdateRgb();
  if ((uint32_t)(now - led_timestamp) >= 1000U)
  {
    led_timestamp = now;
    HAL_GPIO_TogglePin(USER_LED_GPIO_Port, USER_LED_Pin);
  }
  if (lcd_ready)
  {
    uint32_t began = DWT->CYCCNT;
    ST7789_Process();
    uint32_t elapsed = DWT->CYCCNT - began;
    if (elapsed > ui_flush_max_cycles) ui_flush_max_cycles = elapsed;
    uint32_t refresh_ms=intro_active ? 50U : (previous_mode<0 && !running ? 100U : 33U);
    if (!ST7789_FrameBusy() && now - screen_timestamp >= refresh_ms)
    {
      screen_timestamp = now;
      began = DWT->CYCCNT;
      update_area=UI_FULL;
      render_buffer = ui_frame;
      if (intro_active) LcdMode_Boot(render_buffer,now-intro_start);
      else BoardDemo_DrawPage(current_page);
      render_buffer = NULL;
      if(update_area==UI_FULL) (void)ST7789_QueueFrame(ui_frame);
      else if(update_area==UI_ICON) (void)ST7789_QueueRegion(ui_frame,150,36,80,88);
      else if(update_area==UI_GEARS) (void)ST7789_QueueRegion(ui_frame,8,125,224,10);
      elapsed = DWT->CYCCNT - began;
      if (elapsed > ui_render_max_cycles) ui_render_max_cycles = elapsed;
    }
  }
}
