/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usb_device.h"
#include "gps_suite.h"
#include "usbd_cdc_if.h"
#include "EKF.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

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
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  gps_uart_dma_config();
  /* USER CODE END 2 */
  
  // DWT
  // Enable TRC (Trace)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  // Reset cycle counter
  DWT->CYCCNT = 0;

  // Enable cycle counter
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;


  
  float x_hat0[EKF_NUM_NOM_STATES] = {35.0000,
                                        -10.0000,
                                        -20.0000,
                                        10.0000,
                                            0.0,
                                            0.0,
                                        0.9924,
                                        -0.0076,
                                        0.0868,
                                        0.0868,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0};
    float IMUMeasurements[6] = {1.4090,
                                1.4172,
                                0.6715,
                                -0.2415,
                                0.1434,
                                0.3260};

    float y_GPS_P[3] = {35.0000,
                        -10.0000,
                        -20.0000};

    float y_GPS_V[3] = {10.0000,
                        0.0,
                        0.0};

    float y_mag[3] = {1,
                     0,
                     0
    };

    float y_baro[3] = {0};
    y_baro[0] = 9.9630e+04f;

    float y_hatGPS[6] = {0};
    EKF_measurement_SR singleMeasurementGPSP, singleMeasurementGPSV, singleMeasurementMAG, singleMeasurementBARO;
    memcpy(singleMeasurementGPSP.y, y_GPS_P, sizeof(y_GPS_P));
    singleMeasurementGPSP.measurementAvailable = true;
    singleMeasurementGPSP.measurementType = EKF_SR_MEAS_GPS_P;
    singleMeasurementGPSP.dim = 3U;
    const float R_GPS_P[9] = {8.792411039999999f,0, 0,
                              0, 8.792411039999999f, 0,
                              0, 0, 8.792411039999999f};
    memcpy(singleMeasurementGPSP.R, R_GPS_P, sizeof(R_GPS_P));


    memcpy(singleMeasurementGPSV.y, y_GPS_V, sizeof(y_GPS_V));
    singleMeasurementGPSV.measurementAvailable = true;
    singleMeasurementGPSV.measurementType = EKF_SR_MEAS_GPS_V;
    singleMeasurementGPSV.dim = 3U;
    const float R_GPS_V[9] = {0.000625000000000f,0, 0,
                              0, 0.000625000000000f, 0,
                              0, 0, 0.000625000000000f};
    memcpy(singleMeasurementGPSV.R, R_GPS_V, sizeof(R_GPS_V));


    float y_hatMag[6] = {0};
    memcpy(singleMeasurementMAG.y, y_mag, sizeof(y_mag));
    singleMeasurementMAG.measurementAvailable = true;
    singleMeasurementMAG.measurementType = EKF_SR_MEAS_MAG;
    singleMeasurementMAG.dim = 3U;
    const float R_mag[9] = {0.001453300000000f, 0, 0,
                            0, 0.001088600000000f, 0,
                            0, 0, 0.000929920000000f};
    memcpy(singleMeasurementMAG.R, R_mag, sizeof(R_mag));

    float y_hatBaro[6] = {0};
    memcpy(singleMeasurementBARO.y, y_baro, sizeof(y_baro));
    singleMeasurementBARO.measurementAvailable = true;
    singleMeasurementBARO.measurementType = EKF_SR_MEAS_BARO;
    singleMeasurementBARO.dim = 1U;
    singleMeasurementBARO.R[0] = 74.276818559999995f;


    float x_hatNew[EKF_NUM_NOM_STATES] = {0};
    float SNew[EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES] = {0};

    bool initialize = true;

    float S0[EKF_NUM_ERR_STATES * EKF_NUM_ERR_STATES] = {
        1.5377, 1.4172, 1.3703, 0.3714, -1.4224, 0.1873, 0.961, 0.508, -0.0348, -2.3299, -0.1952, -0.1461, -0.2612, 1.6039, 0.4716, 0.2398, 0.8577, -0.2919, 0.1644,
        0, 1.6715, -1.7115, -0.2256, 0.4882, -0.0825, 0.124, 0.282, -0.7982, -1.4491, -0.2176, -0.532, 0.4434, 0.0983, -1.2128, -0.6904, -0.6912, 0.3018, 0.7477,
        0, 0, 0.8978, 1.1174, -0.1774, -1.933, 1.4367, 0.0335, 1.0187, 0.3335, -0.3031, 1.6821, 0.3919, 0.0414, 0.0662, -0.6516, 0.4494, 0.3999, -0.273,
        0, 0, 0, -0.0891, -0.1961, -0.439, -1.9609, -1.3337, -0.1332, 0.3914, 0.023, -0.8757, -1.2507, -0.7342, 0.6524, 1.1921, 0.1006, -0.93, 1.5763,
        0, 0, 0, 0, 2.4193, -1.7947, -0.1977, 1.1275, -0.7145, 0.4517, 0.0513, -0.4838, -0.948, -0.0308, 0.3271, -1.6118, 0.8261, -0.1768, -0.4809,
        0, 0, 0, 0, 0, 1.8404, -1.2078, 0.3502, 1.3514, -0.1303, 0.8261, -0.712, -0.7411, 0.2323, 1.0826, -0.0245, 0.5362, -2.1321, 0.3275,
        0, 0, 0, 0, 0, 0, 3.908, -0.2991, -0.2248, 0.1837, 1.527, -1.1742, -0.5078, 0.4264, 1.0061, -1.9488, 0.8979, 1.1454, 0.6647,
        0, 0, 0, 0, 0, 0, 0, 1.0229, -0.589, -0.4762, 0.4669, -0.1922, -0.3206, -0.3728, -0.6509, 1.0205, -0.1319, -0.6291, 0.0852,
        0, 0, 0, 0, 0, 0, 0, 0, 0.7062, 0.862, -0.2097, -0.2741, 0.0125, -0.2365, 0.2571, 0.8617, -0.1472, -1.2038, 0.881,
        0, 0, 0, 0, 0, 0, 0, 0, 0, -0.3617, 0.6252, 1.5301, -3.0292, 2.0237, -0.9444, 0.0012, 1.0078, -0.2539, 0.3232,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.1832, -0.249, -0.457, -2.2584, -1.3218, -0.0708, -2.1237, -1.4286, -0.7841,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.0642, 1.2424, 2.2294, 0.9248, -2.4863, -0.5046, -0.0209, -1.8054,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.0667, 0.3376, 0, 0.5812, -1.2706, -0.5607, 1.8586,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2.0001, -0.0549, -2.1924, -0.3826, 2.1778, -0.6045,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.9111, -2.3193, 0.6487, 1.1385, 0.1034,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0799, 0.8257, -2.4969, 0.5632,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.0149, 0.4413, 0.1136,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -0.3981, -0.9047,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.5323};

  EKF_measurement_SR allMeasurements[4];
  allMeasurements[0] = singleMeasurementGPSP;
  allMeasurements[1] = singleMeasurementGPSV;
  allMeasurements[2] = singleMeasurementMAG;
  allMeasurements[3] = singleMeasurementBARO;
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //uint32_t start, elapsed;
  uint32_t elapsed_us;
  EKF_status_enum ekferr;
  char buff[64];
  uint32_t timers[7];
  uint32_t diff[6];
  extern uint32_t elapsed;
  while (1)
  {
    
    //start = DWT->CYCCNT;
    ekferr = EKF_propagateSR(x_hat0, S0, IMUMeasurements, x_hatNew, SNew);
    //elapsed = DWT->CYCCNT - start;

    (void)ekferr;
    elapsed_us = (uint32_t) ((float)elapsed / 100.0f);  // cycles / MHz

    sprintf(buff, "Cycles: %lu | Time: %lu us\r\n", elapsed, elapsed_us);

    /* USER CODE END WHILE */
    while(CDC_Transmit_FS((uint8_t*)buff, strlen(buff)) == USBD_BUSY);
    HAL_Delay(1000);

    /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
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
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
