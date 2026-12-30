#ifndef MT6816_H
#define MT6816_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct
{
  SPI_HandleTypeDef *hspi;
  GPIO_TypeDef *cs_port;
  uint16_t cs_pin;
  uint16_t raw_angle;
  uint8_t no_magnet;
  uint8_t parity_error;
  uint8_t overspeed;
  uint8_t spi_error;
  uint32_t valid_count;
  uint32_t error_count;
} MT6816_Handle_t;

void MT6816_Init(MT6816_Handle_t *encoder, SPI_HandleTypeDef *hspi,
                 GPIO_TypeDef *cs_port, uint16_t cs_pin);
HAL_StatusTypeDef MT6816_ReadAngle(MT6816_Handle_t *encoder);
uint16_t MT6816_GetAngleTenths(const MT6816_Handle_t *encoder);

#ifdef __cplusplus
}
#endif

#endif /* MT6816_H */
