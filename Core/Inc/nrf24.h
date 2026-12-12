#ifndef NRF24_H
#define NRF24_H
#include "stm32g0xx_hal.h"
#include <stdint.h>
typedef struct {SPI_HandleTypeDef *spi;GPIO_TypeDef *csn_port,*ce_port;uint16_t csn_pin,ce_pin;uint8_t channel,initialized;uint8_t address[5];uint8_t config,rf_setup;} NRF24_t;
HAL_StatusTypeDef NRF24_Init(NRF24_t *dev,SPI_HandleTypeDef *spi,GPIO_TypeDef *csn_port,uint16_t csn_pin,GPIO_TypeDef *ce_port,uint16_t ce_pin,uint8_t channel,const uint8_t address[5]);
HAL_StatusTypeDef NRF24_ReadRegister(NRF24_t *dev,uint8_t reg,uint8_t *value);
HAL_StatusTypeDef NRF24_WriteRegister(NRF24_t *dev,uint8_t reg,uint8_t value);
HAL_StatusTypeDef NRF24_Transmit(NRF24_t *dev,const uint8_t *payload,uint8_t length,uint32_t timeout_ms);
#endif
