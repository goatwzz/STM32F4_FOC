#ifndef W25Q32_H
#define W25Q32_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define W25Q32_TEST_SECTOR_ADDRESS 0x003FF000UL

typedef struct
{
  uint8_t jedec_id[3];
  uint8_t id_ok;
  uint8_t erase_ok;
  uint8_t write_ok;
  uint8_t read_ok;
} W25Q32_TestResult_t;

void W25Q32_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef W25Q32_ReadJedecId(uint8_t id[3]);
HAL_StatusTypeDef W25Q32_SelfTest(W25Q32_TestResult_t *result);

#ifdef __cplusplus
}
#endif

#endif /* W25Q32_H */
