#include "dht22.h"

#define DHT22_POWER_ON_WAIT_MS     2100U
#define DHT22_MIN_INTERVAL_MS      2000U
#define DHT22_START_LOW_US         1200U
#define DHT22_RESPONSE_TIMEOUT_US  120U
#define DHT22_BIT_TIMEOUT_US       110U
#define DHT22_BIT_ONE_THRESHOLD_US 45U
#define DHT22_TIMER_STALL_MS       5U

static uint16_t DHT22_TimerCount(const DHT22_Device_t *device)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(device->timer);
}

static HAL_StatusTypeDef DHT22_DelayUs(const DHT22_Device_t *device,
                                        uint16_t delay_us)
{
    uint16_t start_count;
    uint32_t start_tick;

    start_count = DHT22_TimerCount(device);
    start_tick = HAL_GetTick();

    while ((uint16_t)(DHT22_TimerCount(device) - start_count) < delay_us)
    {
        if ((uint32_t)(HAL_GetTick() - start_tick) > DHT22_TIMER_STALL_MS)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}

static uint8_t DHT22_WaitForLevel(DHT22_Device_t *device,
                                  GPIO_PinState expected,
                                  uint16_t timeout_us,
                                  uint16_t *elapsed_us)
{
    uint16_t start_count = DHT22_TimerCount(device);
    uint32_t start_tick = HAL_GetTick();
    uint16_t elapsed;

    while (HAL_GPIO_ReadPin(device->port, device->pin) != expected)
    {
        device->debug_pin_level = (uint8_t)HAL_GPIO_ReadPin(device->port, device->pin);
        elapsed = (uint16_t)(DHT22_TimerCount(device) - start_count);
        if (elapsed >= timeout_us)
        {
            return 0U;
        }

        if ((uint32_t)(HAL_GetTick() - start_tick) > DHT22_TIMER_STALL_MS)
        {
            return 0U;
        }
    }

    device->debug_pin_level = (uint8_t)HAL_GPIO_ReadPin(device->port, device->pin);
    if (elapsed_us != NULL)
    {
        *elapsed_us = (uint16_t)(DHT22_TimerCount(device) - start_count);
        device->debug_pulse_width_us = *elapsed_us;
    }

    return 1U;
}

static void DHT22_ConfigureInput(DHT22_Device_t *device)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = device->pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(device->port, &gpio);
}

static HAL_StatusTypeDef DHT22_ReadFrame(DHT22_Device_t *device,
                                          uint8_t frame[5])
{
    GPIO_InitTypeDef gpio = {0};
    HAL_StatusTypeDef status = HAL_TIMEOUT;
    uint16_t pulse_width;
    uint8_t bit_index;
    uint8_t byte_index;

    for (byte_index = 0U; byte_index < 5U; byte_index++)
    {
        frame[byte_index] = 0U;
    }

    gpio.Pin = device->pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_WritePin(device->port, device->pin, GPIO_PIN_RESET);
    HAL_GPIO_Init(device->port, &gpio);
    HAL_GPIO_WritePin(device->port, device->pin, GPIO_PIN_RESET);

    device->debug_stage = 1U;
    device->debug_timer_start = DHT22_TimerCount(device);
    status = DHT22_DelayUs(device, DHT22_START_LOW_US);
    device->debug_timer_end = DHT22_TimerCount(device);
    HAL_GPIO_WritePin(device->port, device->pin, GPIO_PIN_SET);
    DHT22_ConfigureInput(device);

    if (status != HAL_OK)
    {
        return status;
    }

    device->debug_stage = 2U;
    if (DHT22_WaitForLevel(device, GPIO_PIN_RESET,
                           DHT22_RESPONSE_TIMEOUT_US, NULL) == 0U)
    {
        device->debug_stage = 20U;
        return HAL_TIMEOUT;
    }

    device->debug_stage = 3U;
    if (DHT22_WaitForLevel(device, GPIO_PIN_SET,
                           DHT22_RESPONSE_TIMEOUT_US, NULL) == 0U)
    {
        device->debug_stage = 30U;
        return HAL_TIMEOUT;
    }

    device->debug_stage = 4U;
    if (DHT22_WaitForLevel(device, GPIO_PIN_RESET,
                           DHT22_RESPONSE_TIMEOUT_US, NULL) == 0U)
    {
        device->debug_stage = 40U;
        return HAL_TIMEOUT;
    }

    for (bit_index = 0U; bit_index < 40U; bit_index++)
    {
        device->debug_stage = 5U;
        if (DHT22_WaitForLevel(device, GPIO_PIN_SET,
                               DHT22_BIT_TIMEOUT_US, NULL) == 0U)
        {
            device->debug_stage = 50U;
            return HAL_TIMEOUT;
        }

        device->debug_stage = 6U;
        if (DHT22_WaitForLevel(device, GPIO_PIN_RESET,
                               DHT22_BIT_TIMEOUT_US, &pulse_width) == 0U)
        {
            device->debug_stage = 60U;
            return HAL_TIMEOUT;
        }

        byte_index = (uint8_t)(bit_index / 8U);
        frame[byte_index] <<= 1;
        if (pulse_width > DHT22_BIT_ONE_THRESHOLD_US)
        {
            frame[byte_index] |= 1U;
        }
    }

    device->debug_stage = 7U;
    return HAL_OK;
}

HAL_StatusTypeDef DHT22_Init(DHT22_Device_t *device,
                             TIM_HandleTypeDef *timer,
                             GPIO_TypeDef *port,
                             uint16_t pin)
{
    if ((device == NULL) || (timer == NULL) || (port == NULL) || (pin == 0U))
    {
        return HAL_ERROR;
    }

    if ((timer->Instance != TIM4) || (timer->Init.Period != 65535U) ||
        ((timer->Instance->CR1 & TIM_CR1_CEN) == 0U))
    {
        return HAL_ERROR;
    }

    device->port = port;
    device->pin = pin;
    device->timer = timer;
    device->initialized_tick = HAL_GetTick();
    device->last_attempt_tick = 0U;
    device->has_attempted = 0U;
    device->initialized = 1U;

    DHT22_ConfigureInput(device);
    return HAL_OK;
}

HAL_StatusTypeDef DHT22_Read(DHT22_Device_t *device,
                             DHT22_Measurement_t *measurement)
{
    uint8_t frame[5];
    uint16_t humidity_raw;
    uint16_t temperature_raw;
    uint16_t temperature_magnitude;
    uint8_t expected_checksum;
    uint32_t now;
    HAL_StatusTypeDef status;

    if ((device == NULL) || (measurement == NULL) ||
        (device->initialized == 0U))
    {
        return HAL_ERROR;
    }

    now = HAL_GetTick();

    if ((uint32_t)(now - device->initialized_tick) <= DHT22_POWER_ON_WAIT_MS)
    {
        return HAL_BUSY;
    }

    if ((device->has_attempted != 0U) &&
        ((uint32_t)(now - device->last_attempt_tick) < DHT22_MIN_INTERVAL_MS))
    {
        return HAL_BUSY;
    }

    device->last_attempt_tick = now;
    device->has_attempted = 1U;
    device->debug_stage = 0U;
    device->debug_pulse_width_us = 0U;

    status = DHT22_ReadFrame(device, frame);
    DHT22_ConfigureInput(device);
    if (status != HAL_OK)
    {
        return status;
    }

    device->debug_stage = 8U;
    expected_checksum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    if (expected_checksum != frame[4])
    {
        return HAL_ERROR;
    }

    humidity_raw = (uint16_t)(((uint16_t)frame[0] << 8) | frame[1]);
    temperature_raw = (uint16_t)(((uint16_t)frame[2] << 8) | frame[3]);

    if ((humidity_raw > 1000U) || ((temperature_raw & 0x7FFFU) > 800U))
    {
        return HAL_ERROR;
    }

    temperature_magnitude = (uint16_t)(temperature_raw & 0x7FFFU);
    measurement->humidity_percent = (float)humidity_raw / 10.0f;
    measurement->temperature_c = (float)temperature_magnitude / 10.0f;
    if ((temperature_raw & 0x8000U) != 0U)
    {
        measurement->temperature_c = -measurement->temperature_c;
    }
    measurement->checksum = frame[4];
    device->debug_stage = 9U;

    return HAL_OK;
}
