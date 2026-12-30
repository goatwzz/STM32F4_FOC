#include "w25q32.h"
#include <string.h>

#define W25Q32_CMD_WRITE_ENABLE  0x06U
#define W25Q32_CMD_READ_STATUS1  0x05U
#define W25Q32_CMD_JEDEC_ID      0x9FU
#define W25Q32_CMD_READ_DATA     0x03U
#define W25Q32_CMD_PAGE_PROGRAM  0x02U
#define W25Q32_CMD_SECTOR_ERASE  0x20U
#define W25Q32_STATUS_BUSY       0x01U
#define W25Q32_SPI_TIMEOUT_MS    100U
#define W25Q32_ERASE_TIMEOUT_MS  3000U
#define W25Q32_PROGRAM_TIMEOUT_MS 500U
#define W25Q32_TEST_SIZE         256U

static SPI_HandleTypeDef *flash_spi;
static uint8_t flash_write_buffer[W25Q32_TEST_SIZE];
static uint8_t flash_read_buffer[W25Q32_TEST_SIZE];

static void W25Q32_Select(void)
{
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET);
}

static void W25Q32_Deselect(void)
{
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
}

static HAL_StatusTypeDef W25Q32_WriteEnable(void)
{
  uint8_t command = W25Q32_CMD_WRITE_ENABLE;
  HAL_StatusTypeDef status;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, &command, 1U, W25Q32_SPI_TIMEOUT_MS);
  W25Q32_Deselect();
  return status;
}

static HAL_StatusTypeDef W25Q32_ReadStatus(uint8_t *status_register)
{
  uint8_t command = W25Q32_CMD_READ_STATUS1;
  HAL_StatusTypeDef status;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, &command, 1U, W25Q32_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(flash_spi, status_register, 1U, W25Q32_SPI_TIMEOUT_MS);
  }
  W25Q32_Deselect();
  return status;
}

static HAL_StatusTypeDef W25Q32_WaitReady(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  uint8_t status_register;
  do
  {
    if (W25Q32_ReadStatus(&status_register) != HAL_OK) return HAL_ERROR;
    if ((status_register & W25Q32_STATUS_BUSY) == 0U) return HAL_OK;
    HAL_Delay(1U);
  } while ((uint32_t)(HAL_GetTick() - start) < timeout_ms);
  return HAL_TIMEOUT;
}

static HAL_StatusTypeDef W25Q32_Read(uint32_t address, uint8_t *data, uint16_t size)
{
  uint8_t command[4] = {
    W25Q32_CMD_READ_DATA,
    (uint8_t)(address >> 16),
    (uint8_t)(address >> 8),
    (uint8_t)address
  };
  HAL_StatusTypeDef status;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, command, sizeof(command), W25Q32_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(flash_spi, data, size, W25Q32_SPI_TIMEOUT_MS);
  }
  W25Q32_Deselect();
  return status;
}

static HAL_StatusTypeDef W25Q32_EraseSector(uint32_t address)
{
  uint8_t command[4] = {
    W25Q32_CMD_SECTOR_ERASE,
    (uint8_t)(address >> 16),
    (uint8_t)(address >> 8),
    (uint8_t)address
  };
  HAL_StatusTypeDef status = W25Q32_WriteEnable();
  if (status != HAL_OK) return status;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, command, sizeof(command), W25Q32_SPI_TIMEOUT_MS);
  W25Q32_Deselect();
  if (status != HAL_OK) return status;
  return W25Q32_WaitReady(W25Q32_ERASE_TIMEOUT_MS);
}

static HAL_StatusTypeDef W25Q32_PageProgram(uint32_t address,
                                            const uint8_t *data, uint16_t size)
{
  uint8_t command[4] = {
    W25Q32_CMD_PAGE_PROGRAM,
    (uint8_t)(address >> 16),
    (uint8_t)(address >> 8),
    (uint8_t)address
  };
  HAL_StatusTypeDef status;
  if ((size == 0U) || (size > 256U) || (((address & 0xFFU) + size) > 256U)) return HAL_ERROR;
  status = W25Q32_WriteEnable();
  if (status != HAL_OK) return status;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, command, sizeof(command), W25Q32_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Transmit(flash_spi, (uint8_t *)data, size, W25Q32_SPI_TIMEOUT_MS);
  }
  W25Q32_Deselect();
  if (status != HAL_OK) return status;
  return W25Q32_WaitReady(W25Q32_PROGRAM_TIMEOUT_MS);
}

void W25Q32_Init(SPI_HandleTypeDef *hspi)
{
  flash_spi = hspi;
  W25Q32_Deselect();
}

HAL_StatusTypeDef W25Q32_ReadJedecId(uint8_t id[3])
{
  uint8_t command = W25Q32_CMD_JEDEC_ID;
  HAL_StatusTypeDef status;
  if ((flash_spi == NULL) || (id == NULL)) return HAL_ERROR;
  W25Q32_Select();
  status = HAL_SPI_Transmit(flash_spi, &command, 1U, W25Q32_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(flash_spi, id, 3U, W25Q32_SPI_TIMEOUT_MS);
  }
  W25Q32_Deselect();
  return status;
}

HAL_StatusTypeDef W25Q32_SelfTest(W25Q32_TestResult_t *result)
{
  HAL_StatusTypeDef status;
  if ((flash_spi == NULL) || (result == NULL)) return HAL_ERROR;
  memset(result, 0, sizeof(*result));

  status = W25Q32_ReadJedecId(result->jedec_id);
  if (status != HAL_OK) return status;
  result->id_ok = ((result->jedec_id[0] == 0xEFU) &&
                   (result->jedec_id[1] == 0x40U) &&
                   (result->jedec_id[2] == 0x16U)) ? 1U : 0U;
  if (result->id_ok == 0U) return HAL_ERROR;

  status = W25Q32_EraseSector(W25Q32_TEST_SECTOR_ADDRESS);
  if (status != HAL_OK) return status;
  status = W25Q32_Read(W25Q32_TEST_SECTOR_ADDRESS, flash_read_buffer, W25Q32_TEST_SIZE);
  if (status != HAL_OK) return status;
  result->erase_ok = 1U;
  for (uint16_t i = 0U; i < W25Q32_TEST_SIZE; i++)
  {
    if (flash_read_buffer[i] != 0xFFU) result->erase_ok = 0U;
    flash_write_buffer[i] = (uint8_t)(i ^ 0xA5U);
  }
  if (result->erase_ok == 0U) return HAL_ERROR;

  status = W25Q32_PageProgram(W25Q32_TEST_SECTOR_ADDRESS,
                              flash_write_buffer, W25Q32_TEST_SIZE);
  result->write_ok = (status == HAL_OK) ? 1U : 0U;
  if (status != HAL_OK) return status;
  status = W25Q32_Read(W25Q32_TEST_SECTOR_ADDRESS, flash_read_buffer, W25Q32_TEST_SIZE);
  if (status != HAL_OK) return status;
  result->read_ok = (memcmp(flash_write_buffer, flash_read_buffer,
                            W25Q32_TEST_SIZE) == 0) ? 1U : 0U;
  return (result->read_ok != 0U) ? HAL_OK : HAL_ERROR;
}
