#ifndef BMP280_H
#define BMP280_H

#include "stm32g0xx_hal.h"
#include <stdint.h>

typedef struct
{
    I2C_HandleTypeDef *i2c;
    uint16_t address;
    uint16_t dig_t1;
    int16_t dig_t2;
    int16_t dig_t3;
    uint16_t dig_p1;
    int16_t dig_p2;
    int16_t dig_p3;
    int16_t dig_p4;
    int16_t dig_p5;
    int16_t dig_p6;
    int16_t dig_p7;
    int16_t dig_p8;
    int16_t dig_p9;
    uint8_t initialized;
    uint8_t init_stage;
    uint8_t chip_id;
    uint8_t status_register;
    uint8_t calibration_raw[24];
    HAL_StatusTypeDef last_hal_status;
} BMP280_Device_t;

typedef struct
{
    uint32_t raw_temperature;
    uint32_t raw_pressure;
    float temperature_c;
    float pressure_pa;
    float pressure_hpa;
} BMP280_Measurement_t;

HAL_StatusTypeDef BMP280_Init(BMP280_Device_t *device,
                              I2C_HandleTypeDef *i2c,
                              uint8_t address_7bit);
HAL_StatusTypeDef BMP280_Read(BMP280_Device_t *device,
                              BMP280_Measurement_t *measurement);

#endif
