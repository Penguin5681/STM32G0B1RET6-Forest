#include "bmp280.h"

#define BMP280_REG_ID             0xD0U
#define BMP280_REG_CALIB_START    0x88U
#define BMP280_REG_STATUS         0xF3U
#define BMP280_REG_CONFIG         0xF5U
#define BMP280_REG_CTRL_MEAS      0xF4U
#define BMP280_REG_DATA_START     0xF7U
#define BMP280_REG_RESET           0xE0U
#define BMP280_RESET_COMMAND       0xB6U
#define BMP280_CHIP_ID            0x58U
#define BMP280_CTRL_MEAS_FORCED   0x4DU
#define BMP280_CONFIG_FILTER_OFF  0x00U
#define BMP280_MEASUREMENT_WAIT_MS 20U
#define BMP280_I2C_TIMEOUT_MS     100U
#define BMP280_NVM_COPY_TIMEOUT_MS 100U

static uint16_t BMP280_U16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int16_t BMP280_S16(const uint8_t *data)
{
    return (int16_t)BMP280_U16(data);
}

static HAL_StatusTypeDef BMP280_ReadRegister(BMP280_Device_t *device,
                                              uint8_t reg,
                                              uint8_t *data,
                                              uint16_t length)
{
    if ((device == NULL) || (device->i2c == NULL) || (data == NULL) ||
        (length == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(device->i2c,
                            device->address,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            length,
                            BMP280_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef BMP280_WriteRegister(BMP280_Device_t *device,
                                               uint8_t reg,
                                               uint8_t value)
{
    if ((device == NULL) || (device->i2c == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Write(device->i2c,
                             device->address,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             BMP280_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef BMP280_WaitForNvmCopy(BMP280_Device_t *device)
{
    uint8_t status_register = 0U;
    uint32_t start_tick = HAL_GetTick();
    HAL_StatusTypeDef status;

    do
    {
        status = BMP280_ReadRegister(device,
                                     BMP280_REG_STATUS,
                                     &status_register,
                                     1U);
        if (status != HAL_OK)
        {
            return status;
        }

        device->status_register = status_register;
        if ((status_register & 0x01U) == 0U)
        {
            return HAL_OK;
        }

        HAL_Delay(1U);
    }
    while ((uint32_t)(HAL_GetTick() - start_tick) < BMP280_NVM_COPY_TIMEOUT_MS);

    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef BMP280_ReadCalibration(BMP280_Device_t *device)
{
    HAL_StatusTypeDef status;

    status = BMP280_ReadRegister(device,
                                 BMP280_REG_CALIB_START,
                                 device->calibration_raw,
                                 sizeof(device->calibration_raw));
    if (status != HAL_OK)
    {
        return status;
    }

    device->dig_t1 = BMP280_U16(&device->calibration_raw[0]);
    device->dig_t2 = BMP280_S16(&device->calibration_raw[2]);
    device->dig_t3 = BMP280_S16(&device->calibration_raw[4]);
    device->dig_p1 = BMP280_U16(&device->calibration_raw[6]);
    device->dig_p2 = BMP280_S16(&device->calibration_raw[8]);
    device->dig_p3 = BMP280_S16(&device->calibration_raw[10]);
    device->dig_p4 = BMP280_S16(&device->calibration_raw[12]);
    device->dig_p5 = BMP280_S16(&device->calibration_raw[14]);
    device->dig_p6 = BMP280_S16(&device->calibration_raw[16]);
    device->dig_p7 = BMP280_S16(&device->calibration_raw[18]);
    device->dig_p8 = BMP280_S16(&device->calibration_raw[20]);
    device->dig_p9 = BMP280_S16(&device->calibration_raw[22]);

    if (device->dig_p1 == 0U)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef BMP280_Init(BMP280_Device_t *device,
                              I2C_HandleTypeDef *i2c,
                              uint8_t address_7bit)
{
    HAL_StatusTypeDef status;

    if ((device == NULL) || (i2c == NULL) ||
        ((address_7bit != 0x76U) && (address_7bit != 0x77U)))
    {
        return HAL_ERROR;
    }

    *device = (BMP280_Device_t){0};
    device->i2c = i2c;
    device->address = (uint16_t)(address_7bit << 1);
    device->init_stage = 1U;

    status = BMP280_ReadRegister(device, BMP280_REG_ID,
                                 &device->chip_id, 1U);
    device->last_hal_status = status;
    if (status != HAL_OK)
    {
        device->init_stage = 2U;
        return status;
    }

    if (device->chip_id != BMP280_CHIP_ID)
    {
        device->init_stage = 3U;
        return HAL_ERROR;
    }

    /* Force a fresh NVM-to-register copy before reading calibration data. */
    device->init_stage = 4U;
    status = BMP280_WriteRegister(device, BMP280_REG_RESET,
                                  BMP280_RESET_COMMAND);
    device->last_hal_status = status;
    if (status != HAL_OK)
    {
        device->init_stage = 5U;
        return status;
    }

    HAL_Delay(3U);

    device->init_stage = 6U;
    status = BMP280_WaitForNvmCopy(device);
    device->last_hal_status = status;
    if (status != HAL_OK)
    {
        device->init_stage = 7U;
        return status;
    }

    device->init_stage = 8U;
    status = BMP280_ReadCalibration(device);
    device->last_hal_status = status;
    if (status != HAL_OK)
    {
        device->init_stage = 9U;
        return status;
    }

    device->init_stage = 10U;
    status = BMP280_WriteRegister(device, BMP280_REG_CONFIG,
                                  BMP280_CONFIG_FILTER_OFF);
    device->last_hal_status = status;
    if (status != HAL_OK)
    {
        device->init_stage = 11U;
        return status;
    }

    device->initialized = 1U;
    device->init_stage = 12U;
    return HAL_OK;
}

static HAL_StatusTypeDef BMP280_Compensate(BMP280_Device_t *device,
                                            uint32_t raw_temperature,
                                            uint32_t raw_pressure,
                                            BMP280_Measurement_t *measurement)
{
    double var1;
    double var2;
    double temperature;
    double pressure_var;
    double pressure;
    int32_t t_fine;

    var1 = (((double)raw_temperature / 16384.0) -
            ((double)device->dig_t1 / 1024.0)) * (double)device->dig_t2;

    var2 = ((((double)raw_temperature / 131072.0) -
             ((double)device->dig_t1 / 8192.0)) *
            (((double)raw_temperature / 131072.0) -
             ((double)device->dig_t1 / 8192.0))) * (double)device->dig_t3;

    t_fine = (int32_t)(var1 + var2);
    temperature = (var1 + var2) / 5120.0;

    var1 = ((double)t_fine / 2.0) - 64000.0;
    var2 = var1 * var1 * (double)device->dig_p6 / 32768.0;
    var2 += var1 * (double)device->dig_p5 * 2.0;
    var2 = (var2 / 4.0) + ((double)device->dig_p4 * 65536.0);
    var1 = (((double)device->dig_p3 * var1 * var1 / 524288.0) +
            ((double)device->dig_p2 * var1)) / 524288.0;
    var1 = (1.0 + (var1 / 32768.0)) * (double)device->dig_p1;

    if (var1 == 0.0)
    {
        return HAL_ERROR;
    }

    pressure_var = 1048576.0 - (double)raw_pressure;
    pressure_var = (pressure_var - (var2 / 4096.0)) * 6250.0 / var1;
    var1 = (double)device->dig_p9 * pressure_var * pressure_var / 2147483648.0;
    var2 = pressure_var * (double)device->dig_p8 / 32768.0;
    pressure = pressure_var + (var1 + var2 + (double)device->dig_p7) / 16.0;

    if ((temperature < -40.0) || (temperature > 85.0) ||
        (pressure < 30000.0) || (pressure > 110000.0))
    {
        return HAL_ERROR;
    }

    measurement->raw_temperature = raw_temperature;
    measurement->raw_pressure = raw_pressure;
    measurement->temperature_c = (float)temperature;
    measurement->pressure_pa = (float)pressure;
    measurement->pressure_hpa = (float)(pressure / 100.0);

    return HAL_OK;
}

HAL_StatusTypeDef BMP280_Read(BMP280_Device_t *device,
                              BMP280_Measurement_t *measurement)
{
    uint8_t raw_data[6];
    uint32_t raw_pressure;
    uint32_t raw_temperature;
    HAL_StatusTypeDef status;

    if ((device == NULL) || (measurement == NULL) ||
        (device->initialized == 0U))
    {
        return HAL_ERROR;
    }

    status = BMP280_WriteRegister(device,
                                  BMP280_REG_CTRL_MEAS,
                                  BMP280_CTRL_MEAS_FORCED);
    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(BMP280_MEASUREMENT_WAIT_MS);

    status = BMP280_ReadRegister(device,
                                 BMP280_REG_DATA_START,
                                 raw_data,
                                 sizeof(raw_data));
    if (status != HAL_OK)
    {
        return status;
    }

    raw_pressure = ((uint32_t)raw_data[0] << 12) |
                   ((uint32_t)raw_data[1] << 4) |
                   ((uint32_t)raw_data[2] >> 4);

    raw_temperature = ((uint32_t)raw_data[3] << 12) |
                      ((uint32_t)raw_data[4] << 4) |
                      ((uint32_t)raw_data[5] >> 4);

    if ((raw_pressure == 0x80000UL) || (raw_temperature == 0x80000UL))
    {
        return HAL_ERROR;
    }

    return BMP280_Compensate(device,
                             raw_temperature,
                             raw_pressure,
                             measurement);
}
