#include "mt6816.h"
#include <string.h>

#define MT6816_READ_FLAG        0x80U
#define MT6816_REG_ANGLE_HIGH   0x03U
#define MT6816_REG_ANGLE_LOW    0x04U
#define MT6816_REG_STATUS       0x05U
#define MT6816_NO_MAGNET_BIT    0x02U
#define MT6816_OVERSPEED_BIT    0x08U
/* HAL uses unsigned tick difference >= Timeout. Allow a tick boundary
 * during a two-byte transaction without immediately timing out. */
#define MT6816_SPI_TIMEOUT_MS   2U

static HAL_StatusTypeDef MT6816_ReadRegister(MT6816_Handle_t *encoder,
                                              uint8_t address, uint8_t *data)
{
  uint8_t tx[2] = {(uint8_t)(MT6816_READ_FLAG | address), 0x00U};
  uint8_t rx[2] = {0U, 0U};
  HAL_StatusTypeDef status;

  HAL_GPIO_WritePin(encoder->cs_port, encoder->cs_pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(encoder->hspi, tx, rx, 2U,
                                   MT6816_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(encoder->cs_port, encoder->cs_pin, GPIO_PIN_SET);
  if (status == HAL_OK) *data = rx[1];
  return status;
}

static uint8_t MT6816_HasOddParity(uint16_t value)
{
  value ^= value >> 8;
  value ^= value >> 4;
  value ^= value >> 2;
  value ^= value >> 1;
  return (uint8_t)(value & 1U);
}

void MT6816_Init(MT6816_Handle_t *encoder, SPI_HandleTypeDef *hspi,
                 GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
  if (encoder == NULL) return;
  memset(encoder, 0, sizeof(*encoder));
  encoder->hspi = hspi;
  encoder->cs_port = cs_port;
  encoder->cs_pin = cs_pin;
  HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef MT6816_ReadAngle(MT6816_Handle_t *encoder)
{
  uint8_t angle_high;
  uint8_t angle_low;
  uint8_t status_register;
  uint16_t frame;
  HAL_StatusTypeDef status;

  if ((encoder == NULL) || (encoder->hspi == NULL)) return HAL_ERROR;
  encoder->spi_error = 0U;

  for (uint8_t attempt = 0U; attempt < 2U; attempt++)
  {
    status = MT6816_ReadRegister(encoder, MT6816_REG_ANGLE_HIGH, &angle_high);
    if (status != HAL_OK) break;
    status = MT6816_ReadRegister(encoder, MT6816_REG_ANGLE_LOW, &angle_low);
    if (status != HAL_OK) break;

    frame = (uint16_t)(((uint16_t)angle_high << 8) | angle_low);
    encoder->parity_error = MT6816_HasOddParity(frame);
    encoder->no_magnet = ((angle_low & MT6816_NO_MAGNET_BIT) != 0U) ? 1U : 0U;
    if (encoder->parity_error == 0U)
    {
      encoder->raw_angle = (uint16_t)(frame >> 2);
      status = MT6816_ReadRegister(encoder, MT6816_REG_STATUS, &status_register);
      if (status != HAL_OK) break;
      encoder->overspeed = ((status_register & MT6816_OVERSPEED_BIT) != 0U) ? 1U : 0U;
      if ((encoder->no_magnet != 0U) || (encoder->overspeed != 0U))
      {
        encoder->error_count++;
        return HAL_ERROR;
      }
      encoder->valid_count++;
      return HAL_OK;
    }
  }

  if (status != HAL_OK) encoder->spi_error = 1U;
  encoder->error_count++;
  return HAL_ERROR;
}

uint16_t MT6816_GetAngleTenths(const MT6816_Handle_t *encoder)
{
  uint32_t angle_tenths;
  if (encoder == NULL) return 0U;
  angle_tenths = (((uint32_t)encoder->raw_angle * 3600U) + 8192U) / 16384U;
  return (angle_tenths >= 3600U) ? 0U : (uint16_t)angle_tenths;
}
