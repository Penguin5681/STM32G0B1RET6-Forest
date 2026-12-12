#ifndef W25Q64_H
#define W25Q64_H
#include "stm32g0xx_hal.h"
#include <stdint.h>
#define W25Q64_CAPACITY_BYTES  (8UL * 1024UL * 1024UL)
#define W25Q64_PAGE_SIZE       256U
#define W25Q64_SECTOR_SIZE     4096U
#define W25Q64_SECTOR_COUNT    2048U
typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint8_t jedec_id[3];
    uint8_t initialized;
} W25Q64_t;
HAL_StatusTypeDef W25Q64_Init(W25Q64_t *dev, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
HAL_StatusTypeDef W25Q64_ReadJedec(W25Q64_t *dev, uint8_t id[3]);
HAL_StatusTypeDef W25Q64_Read(W25Q64_t *dev, uint32_t address, uint8_t *data, uint32_t length);
HAL_StatusTypeDef W25Q64_Program(W25Q64_t *dev, uint32_t address, const uint8_t *data, uint32_t length);
HAL_StatusTypeDef W25Q64_EraseSector(W25Q64_t *dev, uint32_t address);
HAL_StatusTypeDef W25Q64_IsErased(W25Q64_t *dev, uint32_t address, uint32_t length, uint8_t *is_erased);
HAL_StatusTypeDef W25Q64_WaitReady(W25Q64_t *dev, uint32_t timeout_ms);
#endif
