#include "w25q64.h"
#include <stddef.h>
#include <string.h>
#define CMD_WRITE_ENABLE 0x06U
#define CMD_READ_STATUS1 0x05U
#define CMD_READ_JEDEC   0x9FU
#define CMD_READ_DATA    0x03U
#define CMD_PAGE_PROGRAM 0x02U
#define CMD_SECTOR_ERASE 0x20U
static void CS(W25Q64_t *d, GPIO_PinState s) { HAL_GPIO_WritePin(d->cs_port, d->cs_pin, s); }
static HAL_StatusTypeDef xfer(W25Q64_t *d, uint8_t *tx, uint8_t *rx, uint16_t n)
{ return HAL_SPI_TransmitReceive(d->spi, tx, rx, n, 100U); }
static HAL_StatusTypeDef write_enable(W25Q64_t *d)
{
    uint8_t c=CMD_WRITE_ENABLE;
    uint8_t status_tx[2] = {CMD_READ_STATUS1, 0xFFU};
    uint8_t status_rx[2] = {0U, 0U};
    CS(d,GPIO_PIN_RESET);
    HAL_StatusTypeDef s=HAL_SPI_Transmit(d->spi,&c,1U,100U);
    CS(d,GPIO_PIN_SET);
    if (s != HAL_OK) return s;
    CS(d,GPIO_PIN_RESET);
    s=xfer(d,status_tx,status_rx,2U);
    CS(d,GPIO_PIN_SET);
    if (s != HAL_OK) return s;
    return ((status_rx[1] & 0x02U) != 0U) ? HAL_OK : HAL_ERROR;
}
HAL_StatusTypeDef W25Q64_WaitReady(W25Q64_t *d, uint32_t timeout_ms)
{
    uint32_t start=HAL_GetTick(); uint8_t tx[2]={CMD_READ_STATUS1,0xFFU},rx[2]={0};
    if (!d || !d->spi) return HAL_ERROR;
    do {
        CS(d,GPIO_PIN_RESET); HAL_StatusTypeDef s=xfer(d,tx,rx,2U); CS(d,GPIO_PIN_SET);
        if (s!=HAL_OK) return s;
        if ((rx[1]&0x01U)==0U) return HAL_OK;
        HAL_Delay(1U);
    } while ((uint32_t)(HAL_GetTick()-start)<timeout_ms);
    return HAL_TIMEOUT;
}
HAL_StatusTypeDef W25Q64_ReadJedec(W25Q64_t *d, uint8_t id[3])
{
    uint8_t tx[4]={CMD_READ_JEDEC,0xFFU,0xFFU,0xFFU},rx[4]={0};
    if (!d || !id) return HAL_ERROR;
    CS(d,GPIO_PIN_RESET); HAL_StatusTypeDef s=xfer(d,tx,rx,4U); CS(d,GPIO_PIN_SET);
    if (s==HAL_OK) { id[0]=rx[1]; id[1]=rx[2]; id[2]=rx[3]; }
    return s;
}
HAL_StatusTypeDef W25Q64_Init(W25Q64_t *d, SPI_HandleTypeDef *spi, GPIO_TypeDef *port, uint16_t pin)
{
    if (!d || !spi || !port || pin==0U) return HAL_ERROR;
    memset(d,0,sizeof(*d)); d->spi=spi; d->cs_port=port; d->cs_pin=pin; CS(d,GPIO_PIN_SET);
    HAL_Delay(2U);
    HAL_StatusTypeDef s=W25Q64_ReadJedec(d,d->jedec_id);
    if (s!=HAL_OK) return s;
    if (d->jedec_id[0]!=0xEFU || d->jedec_id[1]!=0x40U || d->jedec_id[2]!=0x17U) return HAL_ERROR;
    d->initialized=1U; return HAL_OK;
}
HAL_StatusTypeDef W25Q64_Read(W25Q64_t *d, uint32_t addr, uint8_t *data, uint32_t len)
{
    uint8_t cmd[4], tx[64], rx[64];
    if (!d || !d->initialized || (!data && len) || addr>W25Q64_CAPACITY_BYTES || len>(W25Q64_CAPACITY_BYTES-addr)) return HAL_ERROR;
    cmd[0]=CMD_READ_DATA; cmd[1]=(uint8_t)(addr>>16); cmd[2]=(uint8_t)(addr>>8); cmd[3]=(uint8_t)addr;
    CS(d,GPIO_PIN_RESET); HAL_StatusTypeDef s=HAL_SPI_Transmit(d->spi,cmd,4U,100U);
    memset(tx,0xFF,sizeof(tx));
    while (s==HAL_OK && len) {
        uint16_t n=(uint16_t)((len>sizeof(tx))?sizeof(tx):len);
        s=xfer(d,tx,rx,n); if (s==HAL_OK) memcpy(data,rx,n);
        data+=n; len-=n;
    }
    CS(d,GPIO_PIN_SET); return s;
}
HAL_StatusTypeDef W25Q64_Program(W25Q64_t *d, uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint8_t cmd[4];
    uint8_t verify[W25Q64_PAGE_SIZE];
    if (!d || !d->initialized || (!data && len) || addr>W25Q64_CAPACITY_BYTES || len>(W25Q64_CAPACITY_BYTES-addr)) return HAL_ERROR;
    while (len) {
        uint32_t page_left=W25Q64_PAGE_SIZE-(addr%W25Q64_PAGE_SIZE);
        uint16_t n=(uint16_t)((len<page_left)?len:page_left);
        HAL_StatusTypeDef s=write_enable(d); if (s!=HAL_OK) return s;
        cmd[0]=CMD_PAGE_PROGRAM; cmd[1]=(uint8_t)(addr>>16); cmd[2]=(uint8_t)(addr>>8); cmd[3]=(uint8_t)addr;
        CS(d,GPIO_PIN_RESET); s=HAL_SPI_Transmit(d->spi,cmd,4U,100U);
        if (s==HAL_OK) s=HAL_SPI_Transmit(d->spi,(uint8_t *)data,n,200U);
        CS(d,GPIO_PIN_SET); if (s!=HAL_OK) return s;
        s=W25Q64_WaitReady(d,20U); if (s!=HAL_OK) return s;
        s=W25Q64_Read(d,addr,verify,n); if (s!=HAL_OK) return s;
        if (memcmp(verify,data,n)!=0) return HAL_ERROR;
        addr+=n; data+=n; len-=n;
    }
    return HAL_OK;
}
HAL_StatusTypeDef W25Q64_EraseSector(W25Q64_t *d, uint32_t addr)
{
    uint8_t cmd[4];
    if (!d || !d->initialized || addr>=W25Q64_CAPACITY_BYTES) return HAL_ERROR;
    addr &= ~(W25Q64_SECTOR_SIZE-1UL);
    HAL_StatusTypeDef s=write_enable(d); if (s!=HAL_OK) return s;
    cmd[0]=CMD_SECTOR_ERASE; cmd[1]=(uint8_t)(addr>>16); cmd[2]=(uint8_t)(addr>>8); cmd[3]=(uint8_t)addr;
    CS(d,GPIO_PIN_RESET); s=HAL_SPI_Transmit(d->spi,cmd,4U,100U); CS(d,GPIO_PIN_SET);
    if (s!=HAL_OK) return s;
    return W25Q64_WaitReady(d,4000U);
}
HAL_StatusTypeDef W25Q64_IsErased(W25Q64_t *d, uint32_t addr, uint32_t len, uint8_t *erased)
{
    uint8_t buf[64]; if (!erased) return HAL_ERROR; *erased=1U;
    while (len) { uint16_t n=(uint16_t)((len>sizeof(buf))?sizeof(buf):len); HAL_StatusTypeDef s=W25Q64_Read(d,addr,buf,n); if (s!=HAL_OK) return s; for(uint16_t i=0;i<n;i++) if(buf[i]!=0xFFU){*erased=0U;return HAL_OK;} addr+=n;len-=n; }
    return HAL_OK;
}
