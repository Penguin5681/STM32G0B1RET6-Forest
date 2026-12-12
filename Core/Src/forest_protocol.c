#include "forest_protocol.h"
#include <string.h>
static uint16_t crc16(const uint8_t*p,uint16_t n){uint16_t c=0xFFFFU;for(uint16_t i=0;i<n;i++){c^=(uint16_t)p[i]<<8;for(uint8_t b=0;b<8;b++)c=(c&0x8000U)?(uint16_t)((c<<1)^0x1021U):(uint16_t)(c<<1);}return c;}
static uint32_t get32(const uint8_t*p){return(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
void ForestProtocol_BuildFragment(const uint8_t record[FLASH_LOG_RECORD_SIZE],uint8_t idx,uint8_t frame[32]){if(!record||!frame)return;memset(frame,0,32U);frame[0]=0x46U;frame[1]=0x4EU;frame[2]=1U;frame[3]=1U;uint32_t seq=get32(&record[4]);frame[4]=(uint8_t)seq;frame[5]=(uint8_t)(seq>>8);frame[6]=(uint8_t)(seq>>16);frame[7]=(uint8_t)(seq>>24);frame[8]=idx;frame[9]=FOREST_RECORD_FRAGMENT_COUNT;uint16_t c=crc16(record,FLASH_LOG_RECORD_SIZE);frame[10]=(uint8_t)c;frame[11]=(uint8_t)(c>>8);if(idx<2U)memcpy(&frame[12],&record[(uint16_t)idx*20U],20U);}
