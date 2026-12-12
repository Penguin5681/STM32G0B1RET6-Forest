#ifndef DHT22_H
#define DHT22_H

#include "stm32g0xx_hal.h"
#include <stdint.h>

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    TIM_HandleTypeDef *timer;
    uint32_t initialized_tick;
    uint32_t last_attempt_tick;
    uint8_t has_attempted;
    uint8_t initialized;
    uint8_t debug_stage;
    uint8_t debug_pin_level;
    uint16_t debug_pulse_width_us;
    uint16_t debug_timer_start;
    uint16_t debug_timer_end;
} DHT22_Device_t;

typedef struct
{
    float temperature_c;
    float humidity_percent;
    uint8_t checksum;
} DHT22_Measurement_t;

HAL_StatusTypeDef DHT22_Init(DHT22_Device_t *device,
                             TIM_HandleTypeDef *timer,
                             GPIO_TypeDef *port,
                             uint16_t pin);
HAL_StatusTypeDef DHT22_Read(DHT22_Device_t *device,
                             DHT22_Measurement_t *measurement);

#endif
