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
    /* Read-only diagnostics for FlashLog_Init(). */
    uint8_t init_stage;
    uint8_t init_failure_reason;
    uint8_t init_metadata_found;
    uint8_t init_sector0_erased;
    HAL_StatusTypeDef init_last_status;
} FlashLog_t;

/* FlashLog_Init diagnostic stages. */
#define FLASH_LOG_INIT_STAGE_RESET                 0U
#define FLASH_LOG_INIT_STAGE_FLASH_READY            1U
#define FLASH_LOG_INIT_STAGE_METADATA_SCANNED       2U
#define FLASH_LOG_INIT_STAGE_SECTOR0_SCANNED        3U
#define FLASH_LOG_INIT_STAGE_SECTOR_HEADER_WRITTEN  4U
#define FLASH_LOG_INIT_STAGE_METADATA_WRITTEN       5U
#define FLASH_LOG_INIT_STAGE_RECOVERY_COMPLETE      6U
#define FLASH_LOG_INIT_STAGE_READY                  7U

/* FlashLog_Init diagnostic failure reasons. */
#define FLASH_LOG_INIT_FAIL_NONE                   0U
#define FLASH_LOG_INIT_FAIL_FLASH_DRIVER            1U
#define FLASH_LOG_INIT_FAIL_METADATA_SCAN           2U
#define FLASH_LOG_INIT_FAIL_SECTOR0_SCAN            3U
#define FLASH_LOG_INIT_FAIL_SECTOR0_NOT_ERASED      4U
#define FLASH_LOG_INIT_FAIL_SECTOR_HEADER_WRITE     5U
#define FLASH_LOG_INIT_FAIL_INITIAL_METADATA_WRITE  6U
#define FLASH_LOG_INIT_FAIL_METADATA_STATE          7U
#define FLASH_LOG_INIT_FAIL_RECOVER_WRITE           8U
#define FLASH_LOG_INIT_FAIL_RECOVER_READ            9U
#define FLASH_LOG_INIT_FAIL_CURRENT_HEADER_READ    10U
#define FLASH_LOG_INIT_FAIL_CURRENT_HEADER_INVALID 11U
#define FLASH_LOG_INIT_FAIL_RECOVERY_CHECKPOINT    12U
HAL_StatusTypeDef FlashLog_Init(FlashLog_t *log, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
HAL_StatusTypeDef FlashLog_AppendSnapshot(FlashLog_t *log, const SensorSnapshot_t *snapshot, uint32_t *record_sequence);
HAL_StatusTypeDef FlashLog_PeekNext(FlashLog_t *log, uint8_t record[FLASH_LOG_RECORD_SIZE], uint32_t *record_sequence);
HAL_StatusTypeDef FlashLog_MarkNextSent(FlashLog_t *log);
HAL_StatusTypeDef FlashLog_Checkpoint(FlashLog_t *log);
uint8_t FlashLog_HasPending(FlashLog_t *log);
#endif
