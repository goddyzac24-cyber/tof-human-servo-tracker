/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : VL53L5CX 8x8 ranging experiment
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "vl53l5cx_api.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VL53_ROWS                  8
#define VL53_COLS                  8
#define VL53_ZONE_COUNT           64
#define VL53_RANGING_FREQUENCY_HZ  10
#define VL53_INTEGRATION_TIME_MS   15U
#define VL53_SHARPENER_PERCENT     14U
#define VL53_VHV_REPEAT_FRAMES     120U
#define VL53_PRINT_LEGACY_TABLE    0U
#define TOF_BINARY_VERSION         1U
#define TOF_BINARY_HEADER_SIZE     12U
#define TOF_BINARY_ZONE_SIZE       (5U + (10U * VL53L5CX_NB_TARGET_PER_ZONE))
#define TOF_BINARY_PAYLOAD_SIZE    (VL53_ZONE_COUNT * TOF_BINARY_ZONE_SIZE)
#define TOF_BINARY_PACKET_SIZE     (TOF_BINARY_HEADER_SIZE + TOF_BINARY_PAYLOAD_SIZE + 4U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
VL53L5CX_Configuration dev;
VL53L5CX_ResultsData results;
char uart_buf[256];
static uint8_t tof_packet[TOF_BINARY_PACKET_SIZE];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void UART_Print(const char *s);
static void I2C_Scan(void);
static void I2C_RecoverBus(void);
static uint8_t VL53_IsZoneValid(const VL53L5CX_ResultsData *data,
                                uint8_t zone);
static void VL53_PrintQualityFrame(const VL53L5CX_ResultsData *data,
                                   uint8_t stream_count);
static void VL53_SendBinaryFrame(const VL53L5CX_ResultsData *data,
                                 uint8_t stream_count);
static uint32_t CRC32_IEEE(const uint8_t *data, uint16_t length);
static void PutU16LE(uint8_t *destination, uint16_t value);
static void PutU32LE(uint8_t *destination, uint32_t value);
static void VL53_PrintMatrix(const VL53L5CX_ResultsData *data);
static void VL53_PrintUsefulDistances(const VL53L5CX_ResultsData *data);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint8_t status;
  uint8_t is_ready;
  uint8_t resolution;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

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
  MX_I2C1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  UART_Print("\r\n========================================\r\n");
  UART_Print("VL53L5CX 8x8 ranging experiment\r\n");
  UART_Print("========================================\r\n");

  /* A debugger reset does not power-cycle the sensor. If reset happened in
   * the middle of an I2C transfer, clock the slave to a byte boundary and
   * issue STOP before trying to boot it again. */
  I2C_RecoverBus();

  /*
   * STM32 HAL 的 I2C 地址参数使用左移一位后的 8 位地址。
   * VL53L5CX 的 7 位地址是 0x29，因此这里使用 0x52。
   */
  {
    uint8_t device_id = 0;

    if (HAL_I2C_Mem_Read(&hi2c1,
                         0x52,
                         0x0000,
                         I2C_MEMADD_SIZE_16BIT,
                         &device_id,
                         1,
                         100) == HAL_OK)
    {
      snprintf(uart_buf,
               sizeof(uart_buf),
               "Device ID read: 0x%02X\r\n",
               (unsigned int)device_id);
      UART_Print(uart_buf);
    }
    else
    {
      UART_Print("I2C device-ID read failed\r\n");
    }
  }

  /* 告诉 VL53L5CX 驱动当前传感器使用的 I2C 地址。 */
  dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

  UART_Print("VL53L5CX initializing...\r\n");
  status = vl53l5cx_init(&dev);

  snprintf(uart_buf,
           sizeof(uart_buf),
           "Init status: %u\r\n",
           (unsigned int)status);
  UART_Print(uart_buf);

  if (status != 0U)
  {
    UART_Print("ERROR: VL53L5CX initialization failed\r\n");
    Error_Handler();
  }

  /*
   * 关键顺序：
   * init -> set_resolution -> set_frequency -> start_ranging
   *
   * VL53L5CX 初始化后的默认分辨率是 4x4，必须在开始测距前改为 8x8。
   */
  status = vl53l5cx_set_resolution(&dev, VL53L5CX_RESOLUTION_8X8);

  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set 8x8 status: %u\r\n",
           (unsigned int)status);
  UART_Print(uart_buf);

  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set 8x8 resolution\r\n");
    Error_Handler();
  }

  /* 读回设置值，防止“函数调用了，但设置没有真正生效”。 */
  resolution = 0U;
  status = vl53l5cx_get_resolution(&dev, &resolution);

  snprintf(uart_buf,
           sizeof(uart_buf),
           "Resolution readback: %u zones (status=%u)\r\n",
           (unsigned int)resolution,
           (unsigned int)status);
  UART_Print(uart_buf);

  if ((status != 0U) || (resolution != VL53L5CX_RESOLUTION_8X8))
  {
    UART_Print("ERROR: Sensor is not in 8x8 mode\r\n");
    Error_Handler();
  }

  /* 8x8 模式允许的最大频率是 15 Hz。 */
  status = vl53l5cx_set_ranging_frequency_hz(
      &dev,
      VL53_RANGING_FREQUENCY_HZ);

  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set frequency to %u Hz: status=%u\r\n",
           (unsigned int)VL53_RANGING_FREQUENCY_HZ,
           (unsigned int)status);
  UART_Print(uart_buf);

  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set ranging frequency\r\n");
    Error_Handler();
  }

  /*
   * In 8x8 mode the sensor performs four integrations per frame. Four 15 ms
   * integrations plus sensor overhead fit inside the 100 ms period at 10 Hz.
   */
  status = vl53l5cx_set_ranging_mode(
      &dev,
      VL53L5CX_RANGING_MODE_AUTONOMOUS);
  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set autonomous mode: status=%u\r\n",
           (unsigned int)status);
  UART_Print(uart_buf);
  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set autonomous ranging mode\r\n");
    Error_Handler();
  }

  status = vl53l5cx_set_integration_time_ms(
      &dev,
      VL53_INTEGRATION_TIME_MS);
  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set integration to %u ms: status=%u\r\n",
           (unsigned int)VL53_INTEGRATION_TIME_MS,
           (unsigned int)status);
  UART_Print(uart_buf);
  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set integration time\r\n");
    Error_Handler();
  }

  status = vl53l5cx_set_target_order(
      &dev,
      VL53L5CX_TARGET_ORDER_CLOSEST);
  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set target order to closest: status=%u\r\n",
           (unsigned int)status);
  UART_Print(uart_buf);
  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set target order\r\n");
    Error_Handler();
  }

  status = vl53l5cx_set_sharpener_percent(
      &dev,
      VL53_SHARPENER_PERCENT);
  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set sharpener to %u percent: status=%u\r\n",
           (unsigned int)VL53_SHARPENER_PERCENT,
           (unsigned int)status);
  UART_Print(uart_buf);
  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set sharpener\r\n");
    Error_Handler();
  }

  status = vl53l5cx_set_VHV_repeat_count(
      &dev,
      VL53_VHV_REPEAT_FRAMES);
  snprintf(uart_buf,
           sizeof(uart_buf),
           "Set VHV repeat to %u frames: status=%u\r\n",
           (unsigned int)VL53_VHV_REPEAT_FRAMES,
           (unsigned int)status);
  UART_Print(uart_buf);
  if (status != 0U)
  {
    UART_Print("ERROR: Failed to set periodic temperature compensation\r\n");
    Error_Handler();
  }

  status = vl53l5cx_start_ranging(&dev);

  snprintf(uart_buf,
           sizeof(uart_buf),
           "Start ranging status: %u\r\n",
           (unsigned int)status);
  UART_Print(uart_buf);

  if (status != 0U)
  {
    UART_Print("ERROR: Failed to start ranging\r\n");
    Error_Handler();
  }

  UART_Print("Ranging started successfully\r\n\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    is_ready = 0U;
    status = vl53l5cx_check_data_ready(&dev, &is_ready);

    if (status != 0U)
    {
      snprintf(uart_buf,
               sizeof(uart_buf),
               "ERROR: check_data_ready status=%u\r\n",
               (unsigned int)status);
      UART_Print(uart_buf);
      HAL_Delay(100);
      continue;
    }

    if (is_ready != 0U)
    {
      status = vl53l5cx_get_ranging_data(&dev, &results);

      if (status != 0U)
      {
        snprintf(uart_buf,
                 sizeof(uart_buf),
                 "ERROR: get_ranging_data status=%u\r\n",
                 (unsigned int)status);
        UART_Print(uart_buf);
      }
      else
      {
        VL53_SendBinaryFrame(&results, dev.streamcount);
        if (VL53_PRINT_LEGACY_TABLE != 0U)
        {
          VL53_PrintMatrix(&results);
          VL53_PrintUsefulDistances(&results);
        }
      }
    }

    HAL_Delay(1);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  /* 32 MHz provides enough CPU/I2C bandwidth for a full four-target frame
   * while retaining an exact 1 Mbaud USART clock. */
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_10;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2
                                     | RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* Fast-mode Plus, approximately 1 MHz with the 32 MHz PCLK1 source. */
  hi2c1.Init.Timing = 0x00000B0F;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_ENABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_ENABLE;

  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1,
                                   I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 1000000;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*
   * 当前没有配置 LPn GPIO，因为用户代码没有给出 LPn 接到了哪个 STM32 引脚。
   * 如果是裸传感器，LPn 必须通过 47 kOhm 电阻上拉到 IOVDD；不能悬空。
   */
}

/* USER CODE BEGIN 4 */
/**
  * @brief 通过 USART2 发送以 '\0' 结尾的 C 字符串。
  */
static void UART_Print(const char *s)
{
  HAL_UART_Transmit(&huart2,
                    (uint8_t *)s,
                    (uint16_t)strlen(s),
                    HAL_MAX_DELAY);
}

static void I2C_RecoverBus(void)
{
  GPIO_InitTypeDef gpio = {0};

  HAL_I2C_DeInit(&hi2c1);
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  HAL_Delay(1);
  for (uint8_t pulse = 0U; pulse < 9U; pulse++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    HAL_Delay(1);
  }

  /* STOP: SDA low while SCL is high, then release SDA. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  HAL_Delay(1);
  MX_I2C1_Init();
}

static void PutU16LE(uint8_t *destination, uint16_t value)
{
  destination[0] = (uint8_t)(value & 0xFFU);
  destination[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void PutU32LE(uint8_t *destination, uint32_t value)
{
  destination[0] = (uint8_t)(value & 0xFFU);
  destination[1] = (uint8_t)((value >> 8) & 0xFFU);
  destination[2] = (uint8_t)((value >> 16) & 0xFFU);
  destination[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static uint32_t CRC32_IEEE(const uint8_t *data, uint16_t length)
{
  uint32_t crc = 0xFFFFFFFFUL;

  for (uint16_t index = 0U; index < length; index++)
  {
    crc ^= data[index];
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
      crc = (crc >> 1) ^ (0xEDB88320UL & mask);
    }
  }

  return crc ^ 0xFFFFFFFFUL;
}

/**
  * @brief Send one compact, CRC-protected 8x8 four-target frame.
  *
  * Header (little endian): "TOF4", version, rows, cols, targets/zone,
  * stream count, temperature, payload length. Each zone then contains target
  * count, ambient, and four tuples of status/distance/sigma/signal/reflectance.
  */
static void VL53_SendBinaryFrame(const VL53L5CX_ResultsData *data,
                                 uint8_t stream_count)
{
  uint16_t offset = 0U;

  /* Never modify the static packet while the preceding interrupt-driven
   * transfer is still using it. At 1 Mbaud a packet completes in ~29 ms,
   * well before the next 100 ms sensor frame. */
  if (huart2.gState != HAL_UART_STATE_READY)
  {
    return;
  }

  tof_packet[offset++] = 'T';
  tof_packet[offset++] = 'O';
  tof_packet[offset++] = 'F';
  tof_packet[offset++] = '4';
  tof_packet[offset++] = TOF_BINARY_VERSION;
  tof_packet[offset++] = VL53_ROWS;
  tof_packet[offset++] = VL53_COLS;
  tof_packet[offset++] = VL53L5CX_NB_TARGET_PER_ZONE;
  tof_packet[offset++] = stream_count;
  tof_packet[offset++] = (uint8_t)data->silicon_temp_degc;
  PutU16LE(&tof_packet[offset], (uint16_t)TOF_BINARY_PAYLOAD_SIZE);
  offset += 2U;

  for (uint8_t zone = 0U; zone < VL53_ZONE_COUNT; zone++)
  {
    tof_packet[offset++] = data->nb_target_detected[zone];
    PutU32LE(&tof_packet[offset], data->ambient_per_spad[zone]);
    offset += 4U;

    for (uint8_t target = 0U;
         target < VL53L5CX_NB_TARGET_PER_ZONE;
         target++)
    {
      uint16_t target_index =
          (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE + target;
      tof_packet[offset++] = data->target_status[target_index];
      PutU16LE(&tof_packet[offset], (uint16_t)data->distance_mm[target_index]);
      offset += 2U;
      PutU16LE(&tof_packet[offset], data->range_sigma_mm[target_index]);
      offset += 2U;
      PutU32LE(&tof_packet[offset], data->signal_per_spad[target_index]);
      offset += 4U;
      tof_packet[offset++] = data->reflectance[target_index];
    }
  }

  PutU32LE(&tof_packet[offset], CRC32_IEEE(tof_packet, offset));
  offset += 4U;
  (void)HAL_UART_Transmit_IT(&huart2, tof_packet, offset);
}

/**
  * @brief 判断一个 Zone 的结果是否可以用于本次实验。
  * @param data VL53L5CX 本帧结果结构体的地址。
  * @param zone Zone 编号，8x8 模式范围是 0 到 63。
  * @retval 1 表示有效，0 表示无效。
  */
static uint8_t VL53_IsZoneValid(const VL53L5CX_ResultsData *data,
                                uint8_t zone)
{
  uint16_t target_index = (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE;

  if ((data->nb_target_detected[zone] > 0U) &&
      ((data->target_status[target_index] == 5U) ||
       (data->target_status[target_index] == 9U)))
  {
    return 1U;
  }

  return 0U;
}

/**
  * @brief Print one machine-readable frame with sensor-native quality data.
  *
  * Protocol:
  * TOF_FRAME_V3,stream_count,silicon_temperature_c,targets_per_zone
  * Z,zone,target_count,ambient,status0,distance0,sigma0,signal0,reflectance0,
  *   ... repeated once for every configured target slot
  * ... exactly 64 Z lines ...
  * TOF_FRAME_END
  */
static void VL53_PrintQualityFrame(const VL53L5CX_ResultsData *data,
                                   uint8_t stream_count)
{
  snprintf(uart_buf,
           sizeof(uart_buf),
           "TOF_FRAME_V3,%u,%d,%u\r\n",
           (unsigned int)stream_count,
           (int)data->silicon_temp_degc,
           (unsigned int)VL53L5CX_NB_TARGET_PER_ZONE);
  UART_Print(uart_buf);

  for (uint8_t zone = 0U; zone < VL53_ZONE_COUNT; zone++)
  {
    size_t used = (size_t)snprintf(
        uart_buf,
        sizeof(uart_buf),
        "Z,%u,%u,%lu",
        (unsigned int)zone,
        (unsigned int)data->nb_target_detected[zone],
        (unsigned long)data->ambient_per_spad[zone]);

    for (uint8_t target = 0U;
         target < VL53L5CX_NB_TARGET_PER_ZONE;
         target++)
    {
      uint16_t target_index =
          (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE + target;
      used += (size_t)snprintf(
          &uart_buf[used],
          sizeof(uart_buf) - used,
          ",%u,%d,%u,%lu,%u",
          (unsigned int)data->target_status[target_index],
          (int)data->distance_mm[target_index],
          (unsigned int)data->range_sigma_mm[target_index],
          (unsigned long)data->signal_per_spad[target_index],
          (unsigned int)data->reflectance[target_index]);
    }

    snprintf(&uart_buf[used], sizeof(uart_buf) - used, "\r\n");
    UART_Print(uart_buf);
  }

  UART_Print("TOF_FRAME_END\r\n");
}

/**
  * @brief 打印 8x8 距离矩阵，单位为 cm，每个数据列宽为 6 个字符。
  */
static void VL53_PrintMatrix(const VL53L5CX_ResultsData *data)
{
  UART_Print("-------- 8x8 Distance Matrix (cm) --------\r\n");
  UART_Print("    |");

  for (int col = 0; col < VL53_COLS; col++)
  {
    snprintf(uart_buf, sizeof(uart_buf), "%6d", col);
    UART_Print(uart_buf);
  }

  UART_Print("\r\n");
  UART_Print("----+------------------------------------------------\r\n");

  for (int row = 0; row < VL53_ROWS; row++)
  {
    snprintf(uart_buf, sizeof(uart_buf), "R%d  |", row);
    UART_Print(uart_buf);

    for (int col = 0; col < VL53_COLS; col++)
    {
      uint8_t zone = (uint8_t)(row * VL53_COLS + col);

      if (VL53_IsZoneValid(data, zone) != 0U)
      {
        int distance_mm = data->distance_mm[
            (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE];

        /*
         * %4d + '.' + 1 位小数，总宽度正好为 6 个字符。
         * 例如 523 mm 会显示为 "  52.3"。
         */
        snprintf(uart_buf,
                 sizeof(uart_buf),
                 "%4d.%1d",
                 distance_mm / 10,
                 distance_mm % 10);
      }
      else
      {
        /* 4 个空格加 2 个减号，总宽度也是 6。 */
        snprintf(uart_buf, sizeof(uart_buf), "    --");
      }

      UART_Print(uart_buf);
    }

    UART_Print("\r\n");
  }

  UART_Print("----+------------------------------------------------\r\n");
}

/**
  * @brief 打印中心四区中位数和整个 8x8 矩阵中的最近有效距离。
  */
static void VL53_PrintUsefulDistances(const VL53L5CX_ResultsData *data)
{
  static const uint8_t center_zones[4] = {27U, 28U, 35U, 36U};
  int center_values[4];
  int center_count = 0;

  for (int k = 0; k < 4; k++)
  {
    uint8_t zone = center_zones[k];

    if (VL53_IsZoneValid(data, zone) != 0U)
    {
      center_values[center_count] = data->distance_mm[
          (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE];
      center_count++;
    }
  }

  /* 最多只有 4 个数，用简单排序已经足够。 */
  for (int left = 0; left < center_count - 1; left++)
  {
    for (int right = left + 1; right < center_count; right++)
    {
      if (center_values[right] < center_values[left])
      {
        int temp = center_values[left];
        center_values[left] = center_values[right];
        center_values[right] = temp;
      }
    }
  }

  if (center_count > 0)
  {
    int center_median;

    if ((center_count % 2) != 0)
    {
      center_median = center_values[center_count / 2];
    }
    else
    {
      center_median =
          (center_values[center_count / 2 - 1] +
           center_values[center_count / 2]) / 2;
    }

    snprintf(uart_buf,
             sizeof(uart_buf),
             "Center median : %d.%d cm  (valid zones: %d/4)\r\n",
             center_median / 10,
             center_median % 10,
             center_count);
    UART_Print(uart_buf);
  }
  else
  {
    UART_Print("Center median : invalid\r\n");
  }

  {
    int nearest_distance = 32767;
    int nearest_zone = -1;

    for (int zone = 0; zone < VL53_ZONE_COUNT; zone++)
    {
      uint16_t target_index =
          (uint16_t)zone * VL53L5CX_NB_TARGET_PER_ZONE;
      if ((VL53_IsZoneValid(data, (uint8_t)zone) != 0U) &&
          (data->distance_mm[target_index] < nearest_distance))
      {
        nearest_distance = data->distance_mm[target_index];
        nearest_zone = zone;
      }
    }

    if (nearest_zone >= 0)
    {
      int nearest_row = nearest_zone / VL53_COLS;
      int nearest_col = nearest_zone % VL53_COLS;

      snprintf(uart_buf,
               sizeof(uart_buf),
               "Nearest valid: %d.%d cm  "
               "(zone: %d, row: %d, col: %d)\r\n",
               nearest_distance / 10,
               nearest_distance % 10,
               nearest_zone,
               nearest_row,
               nearest_col);
      UART_Print(uart_buf);
    }
    else
    {
      UART_Print("Nearest valid: invalid\r\n");
    }
  }
}

/**
  * @brief 可选的 I2C 扫描函数。目前 main() 没有调用，调试总线时可以使用。
  */
static void I2C_Scan(void)
{
  char msg[64];
  uint8_t found = 0U;

  UART_Print("\r\nScanning I2C bus...\r\n");

  for (uint8_t addr = 1U; addr < 128U; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1,
                              (uint16_t)(addr << 1),
                              2,
                              10) == HAL_OK)
    {
      snprintf(msg,
               sizeof(msg),
               "Found I2C device at 0x%02X\r\n",
               (unsigned int)addr);
      UART_Print(msg);
      found++;
    }
  }

  if (found == 0U)
  {
    UART_Print("No I2C device found\r\n");
  }

  UART_Print("Scan done\r\n");
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number.
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
