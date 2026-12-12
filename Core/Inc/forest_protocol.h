#ifndef FOREST_PROTOCOL_H
#define FOREST_PROTOCOL_H
#include <stdint.h>
#include "flash_log.h"
#define FOREST_RADIO_PAYLOAD_SIZE 32U
#define FOREST_RECORD_FRAGMENT_COUNT 2U
void ForestProtocol_BuildFragment(const uint8_t record[FLASH_LOG_RECORD_SIZE],uint8_t fragment_index,uint8_t frame[FOREST_RADIO_PAYLOAD_SIZE]);
#endif
