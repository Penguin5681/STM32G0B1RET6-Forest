/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "sensor_manager.h"
#include "flash_log.h"
#include "nrf24.h"
#include "forest_protocol.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define SENSOR_SAMPLE_INTERVAL_MS 2200U
#define RADIO_BATCH_INTERVAL_MS 5000U
#define RADIO_BATCH_MAX_RECORDS 32U
#define NRF24_RF_CHANNEL 76U
#define MARK_RECORD_SENT_ON_TX_DS 1U
/* One-time destructive W25Q64 format. Set back to 0U after success. */
#define FORESTNODE_FORMAT_FLASH_ONCE 1U
#define SENSOR_FAULT_BMP280       (1UL << 0)
#define SENSOR_FAULT_DHT22        (1UL << 1)
#define SENSOR_FAULT_MQ135        (1UL << 2)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

volatile HAL_StatusTypeDef bmp_status = HAL_ERROR;
volatile HAL_StatusTypeDef flash_status = HAL_ERROR;
volatile HAL_StatusTypeDef radio_status = HAL_ERROR;
volatile HAL_StatusTypeDef adc_status = HAL_ERROR;
volatile HAL_StatusTypeDef adc_calibration_status = HAL_ERROR;
volatile HAL_StatusTypeDef timer_start_status = HAL_ERROR;

volatile uint8_t bmp280_id;
volatile uint8_t bmp_detected_address;
volatile uint8_t bmp_test_pass;

volatile uint8_t flash_jedec[3];
volatile uint8_t flash_test_pass;

volatile uint8_t nrf_status;
volatile uint8_t nrf_config;
volatile uint8_t nrf_config_valid;
volatile uint8_t nrf_rf_ch_original;
volatile uint8_t nrf_rf_ch_test;
volatile uint8_t nrf_rf_ch_restored;
volatile uint8_t nrf_register_test_pass;
volatile uint8_t radio_test_pass;

volatile uint16_t mq135_raw;
volatile float mq135_adc_voltage;
volatile float mq135_sensor_voltage;
volatile uint8_t adc_test_pass;

volatile uint8_t startup_complete;
volatile uint8_t fatal_error;
volatile uint32_t main_loop_heartbeat;
volatile uint32_t diagnostic_runs;
volatile uint32_t diagnostic_fault_mask;

SensorManager_t sensor_manager;
SensorSnapshot_t forestnode_snapshot;
volatile HAL_StatusTypeDef sensor_manager_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef sensor_manager_sample_status = HAL_ERROR;
volatile uint8_t sensor_manager_init_complete;
volatile uint32_t sensor_sample_count;
volatile uint32_t sensor_sample_fault_mask;

static uint32_t last_sensor_sample_tick;
static uint32_t last_radio_batch_tick;
static uint32_t sensor_now;

FlashLog_t forest_log;
NRF24_t forest_radio;
volatile HAL_StatusTypeDef flash_log_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef radio_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef flash_append_status = HAL_ERROR;
volatile HAL_StatusTypeDef radio_batch_status = HAL_ERROR;
volatile HAL_StatusTypeDef flash_mark_sent_status = HAL_ERROR;
volatile uint8_t flash_log_ready;
volatile uint8_t radio_ready;
volatile uint32_t records_logged;
volatile uint32_t records_transmitted_to_air;
volatile uint32_t radio_fragments_transmitted;
volatile uint32_t radio_batch_failures;
volatile uint32_t flash_queue_full_events;
volatile uint32_t last_transmitted_sequence;
/* External W25Q64 one-time format diagnostics. */
volatile HAL_StatusTypeDef flash_format_status = HAL_ERROR;
volatile uint32_t flash_format_sector;
volatile uint8_t flash_format_erase_complete;
volatile uint8_t flash_format_log_reinit_ok;
static const uint8_t forest_radio_address[5] = {'F','N','O','D','1'};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM4_Init(void);

/* USER CODE BEGIN PFP */

static void Probe_BMP280(void);
static void Probe_Flash(void);
static void Probe_NRF24(void);
static void Read_MQ135(void);
static void Run_Diagnostics(void);
static HAL_StatusTypeDef TransmitPendingBatch(void);
static HAL_StatusTypeDef NRF_ReadRegister(uint8_t reg, uint8_t *value);
static HAL_StatusTypeDef NRF_WriteRegister(uint8_t reg, uint8_t value);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
	SCB->VTOR = FLASH_BASE;
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM4_Init();

  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

  adc_calibration_status =
      HAL_ADCEx_Calibration_Start(&hadc1);

  if (adc_calibration_status != HAL_OK)
      Error_Handler();

  timer_start_status = HAL_TIM_Base_Start(&htim4);
  if (timer_start_status != HAL_OK)
      Error_Handler();

  HAL_Delay(15U);

  /* Keep the existing bus-level diagnostics, but run them only once. */
  Run_Diagnostics();

  sensor_manager_init_status = SensorManager_Init(
      &sensor_manager,
      &hi2c1,
      &hadc1,
      &htim4,
      GPIOB,
      GPIO_PIN_10,
      (bmp_detected_address != 0U) ? bmp_detected_address : 0x76U,
      3.3f,
      0.6f
  );

  sensor_manager_init_complete = 1U;

  /* External flash: W25Q64, CS=PB2. Init refuses to format non-erased data
     if metadata is absent, preventing accidental destruction of old records. */
  flash_log_init_status = FlashLog_Init(&forest_log, &hspi1, GPIOB, GPIO_PIN_2);
  flash_log_ready = (flash_log_init_status == HAL_OK) ? 1U : 0U;

#if FORESTNODE_FORMAT_FLASH_ONCE
  /*
   * Explicitly erase all 2048 sectors (8 MiB) only when the diagnostic
   * failure is specifically: no valid metadata + non-erased sector 0.
   * This is destructive. After one successful format, set the macro above
   * to 0U and rebuild/reflash the normal firmware.
   */
  if ((flash_log_init_status != HAL_OK) &&
      (forest_log.flash.initialized != 0U) &&
      (forest_log.init_failure_reason == FLASH_LOG_INIT_FAIL_SECTOR0_NOT_ERASED))
  {
      flash_format_status = HAL_OK;
      flash_format_erase_complete = 0U;
      flash_format_log_reinit_ok = 0U;

      for (flash_format_sector = 0U;
           flash_format_sector < W25Q64_SECTOR_COUNT;
           flash_format_sector++)
      {
          flash_format_status = W25Q64_EraseSector(
              &forest_log.flash,
              flash_format_sector * W25Q64_SECTOR_SIZE
          );
          if (flash_format_status != HAL_OK)
          {
              break;
          }
      }

      if (flash_format_status == HAL_OK)
      {
          flash_format_erase_complete = 1U;
          flash_log_init_status = FlashLog_Init(
              &forest_log, &hspi1, GPIOB, GPIO_PIN_2
          );
          flash_log_ready = (flash_log_init_status == HAL_OK) ? 1U : 0U;
          flash_format_log_reinit_ok = flash_log_ready;
      }
  }
#endif

  /* nRF24L01 transmitter-only configuration. Receiver must use the same
     5-byte address, channel 76 and 1Mbps data rate. Auto-ACK is disabled. */
  radio_init_status = NRF24_Init(&forest_radio, &hspi1,
                                 GPIOB, GPIO_PIN_0,
                                 GPIOB, GPIO_PIN_1,
                                 NRF24_RF_CHANNEL,
                                 forest_radio_address);
  radio_ready = (radio_init_status == HAL_OK) ? 1U : 0U;

  last_sensor_sample_tick = HAL_GetTick();
  last_radio_batch_tick = HAL_GetTick();
  startup_complete = 1U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    main_loop_heartbeat++;
    sensor_now = HAL_GetTick();

    if ((uint32_t)(sensor_now - last_sensor_sample_tick) >=
        SENSOR_SAMPLE_INTERVAL_MS)
    {
      last_sensor_sample_tick = sensor_now;
      sensor_manager_sample_status = SensorManager_Read(
          &sensor_manager,
          &forestnode_snapshot
      );

      sensor_sample_count = forestnode_snapshot.sequence;
      sensor_sample_fault_mask = 0U;

      if (forestnode_snapshot.bmp_valid == 0U)
      {
        sensor_sample_fault_mask |= SENSOR_FAULT_BMP280;
      }
      if (forestnode_snapshot.dht_valid == 0U)
      {
        sensor_sample_fault_mask |= SENSOR_FAULT_DHT22;
      }
      if (forestnode_snapshot.mq135_valid == 0U)
      {
        sensor_sample_fault_mask |= SENSOR_FAULT_MQ135;
      }

      /* Preserve partial readings when at least one sensor is valid. */
      if (flash_log_ready != 0U &&
          (forestnode_snapshot.bmp_valid || forestnode_snapshot.dht_valid ||
           forestnode_snapshot.mq135_valid))
      {
        flash_append_status = FlashLog_AppendSnapshot(
            &forest_log, &forestnode_snapshot, NULL);
        if (flash_append_status == HAL_OK)
        {
          records_logged++;
        }
        else if (flash_append_status == HAL_BUSY)
        {
          flash_queue_full_events++;
        }
      }
      else
      {
        flash_append_status = HAL_ERROR;
      }
    }

    sensor_now = HAL_GetTick();
    if ((uint32_t)(sensor_now - last_radio_batch_tick) >= RADIO_BATCH_INTERVAL_MS)
    {
      last_radio_batch_tick = sensor_now;
      if (flash_log_ready != 0U && radio_ready != 0U && FlashLog_HasPending(&forest_log))
      {
        radio_batch_status = TransmitPendingBatch();
        if (radio_batch_status != HAL_OK)
        {
          radio_batch_failures++;
        }
      }
      else
      {
        radio_batch_status = HAL_OK;
      }
    }

    HAL_Delay(10U);
    /* USER CODE END 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 15;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_2, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

#define BMP280_ADDRESS_76       (0x76U << 1)
#define BMP280_ADDRESS_77       (0x77U << 1)
#define BMP280_REG_CHIP_ID      0xD0U
#define BMP280_CHIP_ID          0x58U

#define W25Q64_CMD_JEDEC_ID     0x9FU
#define W25Q64_JEDEC_MFG        0xEFU
#define W25Q64_JEDEC_TYPE       0x40U
#define W25Q64_JEDEC_CAPACITY   0x17U

#define NRF24_CMD_READ_REG      0x00U
#define NRF24_CMD_WRITE_REG     0x20U
#define NRF24_REG_CONFIG        0x00U
#define NRF24_REG_RF_CH         0x05U
#define NRF24_CONFIG_RESET      0x08U
#define NRF24_TEST_CHANNEL      0x4CU

#define ADC_REFERENCE_VOLTAGE_V 3.3f
#define MQ135_DIVIDER_RATIO     0.6f

#define DIAG_FAULT_BMP280       (1UL << 0)
#define DIAG_FAULT_FLASH        (1UL << 1)
#define DIAG_FAULT_RADIO        (1UL << 2)
#define DIAG_FAULT_ADC          (1UL << 3)

static void Probe_BMP280(void)
{
    uint8_t id = 0U;
    HAL_StatusTypeDef status_76;

    bmp280_id = 0U;
    bmp_detected_address = 0U;
    bmp_test_pass = 0U;

    status_76 = HAL_I2C_Mem_Read(
        &hi2c1,
        BMP280_ADDRESS_76,
        BMP280_REG_CHIP_ID,
        I2C_MEMADD_SIZE_8BIT,
        &id,
        1U,
        100U
    );

    if ((status_76 == HAL_OK) && (id == BMP280_CHIP_ID))
    {
        bmp_status = HAL_OK;
        bmp280_id = id;
        bmp_detected_address = 0x76U;
        bmp_test_pass = 1U;
        return;
    }

    id = 0U;
    bmp_status = HAL_I2C_Mem_Read(
        &hi2c1,
        BMP280_ADDRESS_77,
        BMP280_REG_CHIP_ID,
        I2C_MEMADD_SIZE_8BIT,
        &id,
        1U,
        100U
    );

    if ((bmp_status == HAL_OK) && (id == BMP280_CHIP_ID))
    {
        bmp280_id = id;
        bmp_detected_address = 0x77U;
        bmp_test_pass = 1U;
    }
    else
    {
        bmp280_id = id;
        bmp_test_pass = 0U;

        if (bmp_status == HAL_OK)
        {
            bmp_status = HAL_ERROR;
        }
    }
}

static void Probe_Flash(void)
{
    const uint8_t tx[4] = {
        W25Q64_CMD_JEDEC_ID,
        0xFFU,
        0xFFU,
        0xFFU
    };
    uint8_t rx[4] = {0U, 0U, 0U, 0U};

    flash_jedec[0] = 0U;
    flash_jedec[1] = 0U;
    flash_jedec[2] = 0U;
    flash_test_pass = 0U;

    /* Keep the radio deselected while using the shared SPI bus. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);

    flash_status = HAL_SPI_TransmitReceive(
        &hspi1,
        (uint8_t *)tx,
        rx,
        sizeof(tx),
        100U
    );

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

    if (flash_status == HAL_OK)
    {
        flash_jedec[0] = rx[1];
        flash_jedec[1] = rx[2];
        flash_jedec[2] = rx[3];

        flash_test_pass =
            (flash_jedec[0] == W25Q64_JEDEC_MFG) &&
            (flash_jedec[1] == W25Q64_JEDEC_TYPE) &&
            (flash_jedec[2] == W25Q64_JEDEC_CAPACITY);
    }
}

static HAL_StatusTypeDef NRF_ReadRegister(uint8_t reg, uint8_t *value)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0U, 0U};
    HAL_StatusTypeDef status;

    if (value == NULL)
    {
        return HAL_ERROR;
    }

    tx[0] = (uint8_t)(NRF24_CMD_READ_REG | (reg & 0x1FU));
    tx[1] = 0xFFU;

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    status = HAL_SPI_TransmitReceive(
        &hspi1,
        tx,
        rx,
        sizeof(tx),
        100U
    );

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        nrf_status = rx[0];
        *value = rx[1];
    }

    return status;
}

static HAL_StatusTypeDef NRF_WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0U, 0U};
    HAL_StatusTypeDef status;

    tx[0] = (uint8_t)(NRF24_CMD_WRITE_REG | (reg & 0x1FU));
    tx[1] = value;

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    status = HAL_SPI_TransmitReceive(
        &hspi1,
        tx,
        rx,
        sizeof(tx),
        100U
    );

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        nrf_status = rx[0];
    }

    return status;
}

static void Probe_NRF24(void)
{
    HAL_StatusTypeDef status;
    uint8_t config_value = 0U;
    uint8_t original_channel = 0U;
    uint8_t test_channel = 0U;
    uint8_t restored_channel = 0U;
    uint8_t original_channel_valid = 0U;
    uint8_t restore_ok = 0U;

    nrf_status = 0U;
    nrf_config = 0U;
    nrf_config_valid = 0U;
    nrf_rf_ch_original = 0U;
    nrf_rf_ch_test = 0U;
    nrf_rf_ch_restored = 0U;
    nrf_register_test_pass = 0U;
    radio_test_pass = 0U;

    /* Keep the radio in standby and deselect the flash. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

    status = NRF_ReadRegister(NRF24_REG_CONFIG, &config_value);
    radio_status = status;

    if (status != HAL_OK)
    {
        return;
    }

    nrf_config = config_value;
    nrf_config_valid = (nrf_config == NRF24_CONFIG_RESET);

    if (nrf_config_valid == 0U)
    {
        return;
    }

    status = NRF_ReadRegister(NRF24_REG_RF_CH, &original_channel);
    radio_status = status;

    if (status != HAL_OK)
    {
        return;
    }

    nrf_rf_ch_original = original_channel;
    original_channel_valid = 1U;

    status = NRF_WriteRegister(NRF24_REG_RF_CH, NRF24_TEST_CHANNEL);
    radio_status = status;

    if (status == HAL_OK)
    {
        status = NRF_ReadRegister(NRF24_REG_RF_CH, &test_channel);
        radio_status = status;
    }

    nrf_rf_ch_test = test_channel;

    /* Always attempt to restore the original channel after the test. */
    if (original_channel_valid != 0U)
    {
        HAL_StatusTypeDef restore_status;

        restore_status = NRF_WriteRegister(
            NRF24_REG_RF_CH,
            original_channel
        );

        if (restore_status == HAL_OK)
        {
            restore_status = NRF_ReadRegister(
                NRF24_REG_RF_CH,
                &restored_channel
            );
        }

        if (restore_status == HAL_OK)
        {
            nrf_rf_ch_restored = restored_channel;
            restore_ok = (restored_channel == original_channel);
        }
        else
        {
            radio_status = restore_status;
        }
    }

    nrf_register_test_pass =
        (radio_status == HAL_OK) &&
        (test_channel == NRF24_TEST_CHANNEL) &&
        (restore_ok != 0U);

    radio_test_pass =
        (nrf_config_valid != 0U) &&
        (nrf_register_test_pass != 0U);
}

static void Read_MQ135(void)
{
    mq135_raw = 0U;
    mq135_adc_voltage = 0.0f;
    mq135_sensor_voltage = 0.0f;
    adc_test_pass = 0U;

    adc_status = HAL_ADC_Start(&hadc1);

    if (adc_status != HAL_OK)
    {
        return;
    }

    adc_status = HAL_ADC_PollForConversion(&hadc1, 100U);

    if (adc_status == HAL_OK)
    {
        mq135_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);

        /* This voltage estimate assumes VDDA is exactly 3.3 V. */
        mq135_adc_voltage =
            ((float)mq135_raw * ADC_REFERENCE_VOLTAGE_V) / 4095.0f;

        /* Assumes 10 kOhm top resistor and 15 kOhm bottom resistor. */
        mq135_sensor_voltage =
            mq135_adc_voltage / MQ135_DIVIDER_RATIO;

        adc_test_pass = 1U;
    }

    if (HAL_ADC_Stop(&hadc1) != HAL_OK)
    {
        adc_test_pass = 0U;
        adc_status = HAL_ERROR;
    }
}

static void Run_Diagnostics(void)
{
    diagnostic_fault_mask = 0U;

    Probe_BMP280();
    if (bmp_test_pass == 0U)
    {
        diagnostic_fault_mask |= DIAG_FAULT_BMP280;
    }

    Probe_Flash();
    if (flash_test_pass == 0U)
    {
        diagnostic_fault_mask |= DIAG_FAULT_FLASH;
    }

    Probe_NRF24();
    if (radio_test_pass == 0U)
    {
        diagnostic_fault_mask |= DIAG_FAULT_RADIO;
    }

    Read_MQ135();
    if (adc_test_pass == 0U)
    {
        diagnostic_fault_mask |= DIAG_FAULT_ADC;
    }

    diagnostic_runs++;
}

static HAL_StatusTypeDef TransmitPendingBatch(void)
{
  uint8_t record[FLASH_LOG_RECORD_SIZE];
  uint8_t frame[FOREST_RADIO_PAYLOAD_SIZE];
  uint32_t sequence;
  uint32_t sent_this_cycle = 0U;
  HAL_StatusTypeDef status;

  while (sent_this_cycle < RADIO_BATCH_MAX_RECORDS && FlashLog_HasPending(&forest_log))
  {
    status = FlashLog_PeekNext(&forest_log, record, &sequence);
    if (status != HAL_OK)
    {
      return status;
    }

    for (uint8_t fragment = 0U; fragment < FOREST_RECORD_FRAGMENT_COUNT; fragment++)
    {
      ForestProtocol_BuildFragment(record, fragment, frame);
      status = NRF24_Transmit(&forest_radio, frame, FOREST_RADIO_PAYLOAD_SIZE, 10U);
      if (status != HAL_OK)
      {
        /* Keep the record pending. A later batch may retransmit fragment 0;
           the receiver must deduplicate by sequence + fragment index. */
        return status;
      }
      radio_fragments_transmitted++;
    }

#if MARK_RECORD_SENT_ON_TX_DS
    /* TX_DS without auto-ACK means the radio completed the on-air transmission.
       It does NOT prove a receiver received or stored the record. */
    flash_mark_sent_status = FlashLog_MarkNextSent(&forest_log);
    if (flash_mark_sent_status != HAL_OK)
    {
      return flash_mark_sent_status;
    }
    records_transmitted_to_air++;
    last_transmitted_sequence = sequence;
    sent_this_cycle++;
#else
    return HAL_ERROR;
#endif
  }

  return HAL_OK;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  fatal_error = 1U;
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
