#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include "bmp280.h"
#include "dht22.h"
#include "mq135.h"
#include <stdint.h>

typedef struct
{
    uint32_t timestamp_ms;
    uint32_t sequence;
    HAL_StatusTypeDef bmp_status;
    HAL_StatusTypeDef dht_status;
    HAL_StatusTypeDef mq135_status;
    uint8_t bmp_valid;
    uint8_t dht_valid;
    uint8_t mq135_valid;
    BMP280_Measurement_t bmp;
    DHT22_Measurement_t dht;
    MQ135_Measurement_t mq135;
} SensorSnapshot_t;

typedef struct
{
    BMP280_Device_t bmp280;
    DHT22_Device_t dht22;
    MQ135_Device_t mq135;
    uint32_t sequence;
    uint8_t bmp_address_7bit;
    uint8_t initialized;
} SensorManager_t;

HAL_StatusTypeDef SensorManager_Init(SensorManager_t *manager,
                                     I2C_HandleTypeDef *i2c,
                                     ADC_HandleTypeDef *adc,
                                     TIM_HandleTypeDef *timer,
                                     GPIO_TypeDef *dht_port,
                                     uint16_t dht_pin,
                                     uint8_t bmp_address_7bit,
                                     float adc_vdda_v,
                                     float mq135_divider_ratio);
HAL_StatusTypeDef SensorManager_Read(SensorManager_t *manager,
                                     SensorSnapshot_t *snapshot);

#endif
