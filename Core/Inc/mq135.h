#ifndef MQ135_H
#define MQ135_H

#include "stm32g0xx_hal.h"
#include <stdint.h>

typedef struct
{
    ADC_HandleTypeDef *adc;
    float vdda_v;
    float divider_ratio;
    uint8_t samples_per_read;
    uint8_t initialized;
    uint8_t preheat_complete;
    uint32_t initialized_tick;
} MQ135_Device_t;

typedef struct
{
    uint16_t raw_average;
    uint16_t raw_minimum;
    uint16_t raw_maximum;
    float adc_voltage_v;
    float module_output_voltage_v;
    uint32_t warmup_elapsed_ms;
    uint8_t preheat_complete;
} MQ135_Measurement_t;

HAL_StatusTypeDef MQ135_Init(MQ135_Device_t *device,
                             ADC_HandleTypeDef *adc,
                             float vdda_v,
                             float divider_ratio,
                             uint8_t samples_per_read);
HAL_StatusTypeDef MQ135_Read(MQ135_Device_t *device,
                             MQ135_Measurement_t *measurement);

#endif
