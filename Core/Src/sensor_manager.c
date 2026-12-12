#include "sensor_manager.h"

#define SENSOR_MQ135_OVERSAMPLE_COUNT 8U

HAL_StatusTypeDef SensorManager_Init(SensorManager_t *manager,
                                     I2C_HandleTypeDef *i2c,
                                     ADC_HandleTypeDef *adc,
                                     TIM_HandleTypeDef *timer,
                                     GPIO_TypeDef *dht_port,
                                     uint16_t dht_pin,
                                     uint8_t bmp_address_7bit,
                                     float adc_vdda_v,
                                     float mq135_divider_ratio)
{
    HAL_StatusTypeDef bmp_status;
    HAL_StatusTypeDef dht_status;
    HAL_StatusTypeDef mq135_status;

    if ((manager == NULL) || (i2c == NULL) || (adc == NULL) ||
        (timer == NULL) || (dht_port == NULL))
    {
        return HAL_ERROR;
    }

    *manager = (SensorManager_t){0};

    if ((bmp_address_7bit != 0x76U) && (bmp_address_7bit != 0x77U))
    {
        bmp_address_7bit = 0x76U;
    }

    bmp_status = BMP280_Init(&manager->bmp280, i2c, bmp_address_7bit);
    dht_status = DHT22_Init(&manager->dht22, timer, dht_port, dht_pin);
    mq135_status = MQ135_Init(&manager->mq135,
                              adc,
                              adc_vdda_v,
                              mq135_divider_ratio,
                              SENSOR_MQ135_OVERSAMPLE_COUNT);

    manager->bmp_address_7bit = bmp_address_7bit;
    manager->initialized = 1U;

    if ((bmp_status == HAL_OK) && (dht_status == HAL_OK) &&
        (mq135_status == HAL_OK))
    {
        return HAL_OK;
    }

    return HAL_ERROR;
}

HAL_StatusTypeDef SensorManager_Read(SensorManager_t *manager,
                                     SensorSnapshot_t *snapshot)
{
    if ((manager == NULL) || (snapshot == NULL) ||
        (manager->initialized == 0U))
    {
        return HAL_ERROR;
    }

    *snapshot = (SensorSnapshot_t){0};
    snapshot->timestamp_ms = HAL_GetTick();
    snapshot->sequence = ++manager->sequence;

    if (manager->bmp280.initialized == 0U)
    {
        snapshot->bmp_status = BMP280_Init(&manager->bmp280,
                                            manager->bmp280.i2c,
                                            manager->bmp_address_7bit);
    }
    else
    {
        snapshot->bmp_status = HAL_OK;
    }
    if (snapshot->bmp_status == HAL_OK)
    {
        snapshot->bmp_status = BMP280_Read(&manager->bmp280, &snapshot->bmp);
    }
    snapshot->bmp_valid = (snapshot->bmp_status == HAL_OK) ? 1U : 0U;

    snapshot->dht_status = DHT22_Read(&manager->dht22, &snapshot->dht);
    snapshot->dht_valid = (snapshot->dht_status == HAL_OK) ? 1U : 0U;

    snapshot->mq135_status = MQ135_Read(&manager->mq135, &snapshot->mq135);
    snapshot->mq135_valid = (snapshot->mq135_status == HAL_OK) ? 1U : 0U;

    if ((snapshot->bmp_valid != 0U) &&
        (snapshot->dht_valid != 0U) &&
        (snapshot->mq135_valid != 0U))
    {
        return HAL_OK;
    }

    return HAL_ERROR;
}
