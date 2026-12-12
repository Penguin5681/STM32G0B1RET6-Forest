#include "nrf24.h"
#include <string.h>
#define CMD_R_REGISTER 0x00U
#define CMD_W_REGISTER 0x20U
#define CMD_W_TX_PAYLOAD 0xA0U
#define CMD_FLUSH_TX 0xE1U
#define REG_CONFIG 0x00U
#define REG_EN_AA 0x01U
#define REG_SETUP_RETR 0x04U
#define REG_RF_CH 0x05U
#define REG_RF_SETUP 0x06U
#define REG_STATUS 0x07U
#define REG_TX_ADDR 0x10U
#define REG_RX_ADDR_P0 0x0AU
#define REG_SETUP_AW 0x03U
#define REG_DYNPD 0x1CU
#define REG_FEATURE 0x1DU
static void csn(NRF24_t*d,GPIO_PinState s){HAL_GPIO_WritePin(d->csn_port,d->csn_pin,s);}static void ce(NRF24_t*d,GPIO_PinState s){HAL_GPIO_WritePin(d->ce_port,d->ce_pin,s);}
static HAL_StatusTypeDef command(NRF24_t*d,uint8_t cmd,const uint8_t*tx,uint8_t*rx,uint8_t n){uint8_t status=0xFFU;csn(d,GPIO_PIN_RESET);HAL_StatusTypeDef s=HAL_SPI_TransmitReceive(d->spi,&cmd,&status,1U,100U);if(s==HAL_OK&&n){if(tx&&rx)s=HAL_SPI_TransmitReceive(d->spi,(uint8_t*)tx,rx,n,100U);else if(tx)s=HAL_SPI_Transmit(d->spi,(uint8_t*)tx,n,100U);else if(rx){uint8_t ff[32];memset(ff,0xFF,sizeof(ff));s=HAL_SPI_TransmitReceive(d->spi,ff,rx,n,100U);}}csn(d,GPIO_PIN_SET);return s;}
HAL_StatusTypeDef NRF24_ReadRegister(NRF24_t*d,uint8_t reg,uint8_t*v){if(!d||!v)return HAL_ERROR;return command(d,(uint8_t)(CMD_R_REGISTER|(reg&0x1FU)),NULL,v,1U);}
HAL_StatusTypeDef NRF24_WriteRegister(NRF24_t*d,uint8_t reg,uint8_t v){if(!d)return HAL_ERROR;return command(d,(uint8_t)(CMD_W_REGISTER|(reg&0x1FU)),&v,NULL,1U);}
static HAL_StatusTypeDef write_buf(NRF24_t*d,uint8_t reg,const uint8_t*data,uint8_t n){if(!d||!data||n>5U)return HAL_ERROR;return command(d,(uint8_t)(CMD_W_REGISTER|(reg&0x1FU)),data,NULL,n);}
static HAL_StatusTypeDef read_status(NRF24_t*d,uint8_t *st){uint8_t cmd=0xFFU;csn(d,GPIO_PIN_RESET);HAL_StatusTypeDef s=HAL_SPI_TransmitReceive(d->spi,&cmd,st,1U,100U);csn(d,GPIO_PIN_SET);return s;}
HAL_StatusTypeDef NRF24_Init(NRF24_t*d,SPI_HandleTypeDef*spi,GPIO_TypeDef*cp,uint16_t cpin,GPIO_TypeDef*ep,uint16_t epin,uint8_t channel,const uint8_t address[5]){uint8_t a[5];if(!d||!spi||!cp||!ep||!address||channel>125U)return HAL_ERROR;memset(d,0,sizeof(*d));d->spi=spi;d->csn_port=cp;d->csn_pin=cpin;d->ce_port=ep;d->ce_pin=epin;d->channel=channel;memcpy(d->address,address,5U);csn(d,GPIO_PIN_SET);ce(d,GPIO_PIN_RESET);HAL_Delay(2U);
    HAL_StatusTypeDef s=NRF24_WriteRegister(d,REG_CONFIG,0x08U);if(s!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_EN_AA,0x00U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_SETUP_RETR,0x00U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_SETUP_AW,0x03U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_RF_CH,channel))!=HAL_OK)return s;
    d->rf_setup=0x06U; if((s=NRF24_WriteRegister(d,REG_RF_SETUP,d->rf_setup))!=HAL_OK)return s;
    if((s=write_buf(d,REG_TX_ADDR,address,5U))!=HAL_OK)return s;
    memcpy(a,address,5U);if((s=write_buf(d,REG_RX_ADDR_P0,a,5U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_DYNPD,0x00U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_FEATURE,0x00U))!=HAL_OK)return s;
    if((s=NRF24_WriteRegister(d,REG_STATUS,0x70U))!=HAL_OK)return s;
    (void)command(d,CMD_FLUSH_TX,NULL,NULL,0U);
    d->config=0x0AU; if((s=NRF24_WriteRegister(d,REG_CONFIG,d->config))!=HAL_OK)return s;
    HAL_Delay(2U);d->initialized=1U;return HAL_OK;}
HAL_StatusTypeDef NRF24_Transmit(NRF24_t*d,const uint8_t*p,uint8_t n,uint32_t timeout){uint8_t status=0U;if(!d||!d->initialized||!p||n==0U||n>32U)return HAL_ERROR;ce(d,GPIO_PIN_RESET);(void)NRF24_WriteRegister(d,REG_STATUS,0x70U);(void)command(d,CMD_FLUSH_TX,NULL,NULL,0U);HAL_StatusTypeDef s=command(d,CMD_W_TX_PAYLOAD,p,NULL,n);if(s!=HAL_OK)return s;ce(d,GPIO_PIN_SET);HAL_Delay(1U);ce(d,GPIO_PIN_RESET);uint32_t start=HAL_GetTick();do{s=read_status(d,&status);if(s!=HAL_OK)return s;if(status&0x20U){(void)NRF24_WriteRegister(d,REG_STATUS,0x20U);return HAL_OK;}if(status&0x10U){(void)NRF24_WriteRegister(d,REG_STATUS,0x10U);(void)command(d,CMD_FLUSH_TX,NULL,NULL,0U);return HAL_ERROR;}}while((uint32_t)(HAL_GetTick()-start)<timeout);(void)command(d,CMD_FLUSH_TX,NULL,NULL,0U);return HAL_TIMEOUT;}
