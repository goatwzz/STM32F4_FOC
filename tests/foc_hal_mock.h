#ifndef FOC_HAL_MOCK_H
#define FOC_HAL_MOCK_H
#define __MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t CR1, CCER, BDTR; } MockTimRegisters;
typedef struct { uint32_t arr, ccr[4], active[4]; struct { uint32_t Prescaler; } Init; MockTimRegisters *Instance; } TIM_HandleTypeDef;
typedef struct { uint16_t pins; } GPIO_TypeDef;
typedef enum {GPIO_PIN_RESET, GPIO_PIN_SET} GPIO_PinState;
typedef enum {HAL_OK, HAL_ERROR} HAL_StatusTypeDef;
typedef struct { uint8_t unused; } SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, uint8_t *data, uint16_t size, uint32_t timeout);
static inline void HAL_Delay(uint32_t ms) { (void)ms; }
typedef struct { uint32_t DEMCR; } MockCoreDebug;
typedef struct { uint32_t CYCCNT, CTRL; } MockDWT;
typedef struct { uint32_t CFGR; } MockRCC;
extern MockCoreDebug mock_core;
extern MockDWT mock_dwt;
extern MockRCC mock_rcc;
extern GPIO_TypeDef mock_gpio;
extern uint32_t mock_tick, mock_primask, SystemCoreClock;
extern void (*mock_pending_irq)(void);
#define CoreDebug (&mock_core)
#define DWT (&mock_dwt)
#define RCC (&mock_rcc)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define RCC_CFGR_PPRE2 0xE000U
#define M1_ENABLE_GPIO_Port (&mock_gpio)
#define M2_ENABLE_GPIO_Port (&mock_gpio)
#define KEY3_GPIO_Port (&mock_gpio)
#define M1_ENABLE_Pin 1U
#define M2_ENABLE_Pin 2U
#define KEY3_Pin 4U
#define LCD_CS_GPIO_Port (&mock_gpio)
#define LCD_CS_Pin 8U
#define LCD_DC_GPIO_Port (&mock_gpio)
#define LCD_DC_Pin 16U
#define LCD_RES_GPIO_Port (&mock_gpio)
#define LCD_RES_Pin 32U
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define TIM_CHANNEL_3 2U
#define TIM_CR1_UDIS 2U
extern int mock_update_after_channel;
static inline void Mock_TimerUpdate(TIM_HandleTypeDef *t)
{
  if ((t->Instance->CR1 & TIM_CR1_UDIS) == 0U)
    for (unsigned i = 0; i < 4; ++i) t->active[i] = t->ccr[i];
}
static inline void Mock_SetCompare(TIM_HandleTypeDef *t, unsigned channel, uint32_t value)
{
  t->ccr[channel] = value;
  if ((int)channel == mock_update_after_channel) Mock_TimerUpdate(t);
}
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->arr)
#define __HAL_TIM_GET_COMPARE(t,c) ((t)->ccr[c])
#define __HAL_TIM_SET_COMPARE(t,c,v) Mock_SetCompare(t,c,(uint32_t)(v))
static inline uint32_t __get_PRIMASK(void)
{
  if (!mock_primask && mock_pending_irq)
  {
    void (*irq)(void) = mock_pending_irq;
    mock_pending_irq = NULL;
    irq();
  }
  return mock_primask;
}
static inline void __disable_irq(void) { mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t v) { mock_primask = v; }
static inline uint32_t HAL_GetTick(void) { return mock_tick; }
static inline uint32_t HAL_RCC_GetPCLK2Freq(void) { return 84000000U; }
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *g, uint16_t pin, GPIO_PinState state)
{
  if (state == GPIO_PIN_SET) g->pins |= pin; else g->pins &= (uint16_t)~pin;
}
static inline GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *g, uint16_t pin)
{
  return (g->pins & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
static inline HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t channel)
{
  extern unsigned mock_pwm_fail_at;
  (void)t; (void)channel;
  return mock_pwm_fail_at && --mock_pwm_fail_at == 0U ? HAL_ERROR : HAL_OK;
}
#endif
