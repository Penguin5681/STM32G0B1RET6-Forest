#include "mq135.h"

#define MQ135_ADC_MAX_COUNT 4095U
#define MQ135_ADC_TIMEOUT_MS 20U
#define MQ135_INITIAL_PREHEAT_MS (48UL * 60UL * 60UL * 1000UL)

HAL_StatusTypeDef MQ135_Init(MQ135_Device_t *device,
                             ADC_HandleTypeDef *adc,
                             float vdda_v,
                             float divider_ratio,
                             uint8_t samples_per_read)
{
    if ((device == NULL) || (adc == NULL) ||
        (vdda_v < 2.0f) || (vdda_v > 3.6f) ||
        (divider_ratio <= 0.0f) || (divider_ratio > 1.0f) ||
        (samples_per_read == 0U) || (samples_per_read > 32U))
    {
        return HAL_ERROR;
    }

    device->adc = adc;
    device->vdda_v = vdda_v;
    device->divider_ratio = divider_ratio;
    device->samples_per_read = samples_per_read;
    device->initialized_tick = HAL_GetTick();
    device->initialized = 1U;

    return HAL_OK;
}

HAL_StatusTypeDef MQ135_Read(MQ135_Device_t *device,
                             MQ135_Measurement_t *measurement)
{
    uint32_t sum = 0U;
    uint16_t sample;
    uint8_t index;
    HAL_StatusTypeDef status;

    if ((device == NULL) || (measurement == NULL) ||
        (device->initialized == 0U) || (device->adc == NULL))
    {
        return HAL_ERROR;
    }

    measurement->raw_average = 0U;
    measurement->raw_minimum = MQ135_ADC_MAX_COUNT;
    measurement->raw_maximum = 0U;
    measurement->adc_voltage_v = 0.0f;
    measurement->module_output_voltage_v = 0.0f;

    for (index = 0U; index < device->samples_per_read; index++)
    {
        status = HAL_ADC_Start(device->adc);
        if (status != HAL_OK)
        {
            (void)HAL_ADC_Stop(device->adc);
            return status;
        }

        status = HAL_ADC_PollForConversion(device->adc,
                                           MQ135_ADC_TIMEOUT_MS);
        if (status != HAL_OK)
        {
            (void)HAL_ADC_Stop(device->adc);
            return status;
        }

        sample = (uint16_t)HAL_ADC_GetValue(device->adc);
        status = HAL_ADC_Stop(device->adc);
        if (status != HAL_OK)
        {
            return status;
        }

        sum += sample;
        if (sample < measurement->raw_minimum)
        {
            measurement->raw_minimum = sample;
        }
        if (sample > measurement->raw_maximum)
        {
            measurement->raw_maximum = sample;
        }
    }

    measurement->raw_average = (uint16_t)(sum / device->samples_per_read);
    measurement->adc_voltage_v =
        ((float)measurement->raw_average * device->vdda_v) / 4095.0f;
    measurement->module_output_voltage_v =
        measurement->adc_voltage_v / device->divider_ratio;

    measurement->warmup_elapsed_ms =
        (uint32_t)(HAL_GetTick() - device->initialized_tick);
    if (measurement->warmup_elapsed_ms >= MQ135_INITIAL_PREHEAT_MS)
    {
        device->preheat_complete = 1U;
    }

    if (device->preheat_complete != 0U)
    {
        measurement->warmup_elapsed_ms = MQ135_INITIAL_PREHEAT_MS;
    }
    measurement->preheat_complete = device->preheat_complete;

    return HAL_OK;
}
