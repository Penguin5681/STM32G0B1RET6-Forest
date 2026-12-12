#ifndef FLASH_LOG_H
#define FLASH_LOG_H
#include "w25q64.h"
#include "sensor_manager.h"
#include <stdint.h>
#define FLASH_LOG_RECORD_SIZE 40U
#define FLASH_LOG_DATA_SECTORS 2046U
#define FLASH_LOG_RECORDS_PER_SECTOR 102U
typedef struct {
    W25Q64_t flash;
    uint16_t write_sector, read_sector;
    uint8_t write_slot, read_slot;
    uint32_t next_sequence, metadata_generation, write_generation;
    uint32_t records_written, records_marked_sent;
    uint16_t metadata_sector;
    uint16_t metadata_slot;
    uint8_t initialized;
    uint8_t queue_full;
    uint8_t last_error;
    uint8_t checkpoint_counter;
} FlashLog_t;
HAL_StatusTypeDef FlashLog_Init(FlashLog_t *log, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
HAL_StatusTypeDef FlashLog_AppendSnapshot(FlashLog_t *log, const SensorSnapshot_t *snapshot, uint32_t *record_sequence);
HAL_StatusTypeDef FlashLog_PeekNext(FlashLog_t *log, uint8_t record[FLASH_LOG_RECORD_SIZE], uint32_t *record_sequence);
HAL_StatusTypeDef FlashLog_MarkNextSent(FlashLog_t *log);
HAL_StatusTypeDef FlashLog_Checkpoint(FlashLog_t *log);
uint8_t FlashLog_HasPending(FlashLog_t *log);
#endif
