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
#include <stdio.h>
#include <math.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_MAX_COUNTS 4095U
#define VREF_MV 3300U
#define R_FIXED_OHM 10000U
#define ADC_AVG_SAMPLES 20U
#define NTC_R0_OHM 10000.0f
#define NTC_T0_KELVIN 298.15f
#define NTC_BETA 3950.0f
#define MPU6050_ADDR (0x68 << 1)
#define MPU6050_REG_WHO_AM_I 0x75
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_ACCEL_SENS_2G 16384.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
	/*int _write(int file, char *ptr, int len)
		{
		  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
		  return len;
		}*/


	/*int __io_putchar(int ch)
	{
	  HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, HAL_MAX_DELAY);
	  return ch;
	}*/
 void _print(char *msg)
 {
	 HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);

 }
 uint16_t Read_ADC_Raw(void)
 {
     uint16_t adc_value = 0;

     HAL_ADC_Start(&hadc1);

     if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
     {
         adc_value = HAL_ADC_GetValue(&hadc1);
     }

     HAL_ADC_Stop(&hadc1);

     return adc_value;
 }
 uint16_t Read_ADC_Average(void)
 {
	 uint32_t sum =0;
	 for (uint8_t i = 0; i < ADC_AVG_SAMPLES; i++)
	 {
		 sum += Read_ADC_Raw();
		 HAL_Delay(5);
	 }
	 return ((uint16_t)(sum / ADC_AVG_SAMPLES));
 }

 uint32_t ADC_To_mV(uint16_t raw)
 {
     return ((uint32_t)raw * 3300U) / 4095U;
 }

 uint32_t NTC_Resistance_Ohm(uint32_t voltage_mv)
 {
	if (voltage_mv >= VREF_MV)
	{
		return 0;
	}

	return (R_FIXED_OHM * voltage_mv) / (VREF_MV - voltage_mv);
 }
 float NTC_Temperature_C(uint32_t ntc_resistance)
 {
	 if (ntc_resistance == 0)
		 return -273.15f;

	 float resistance = (float)ntc_resistance;

	 float temp_kelvin = 1.0f / ((1.0f / NTC_T0_KELVIN) + (1.0f / NTC_BETA) * logf(resistance / NTC_R0_OHM));

	 return temp_kelvin - 273.15f;
 }

 HAL_StatusTypeDef MPU6050_Check(void)
 {
     return HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR, 3, 100);
 }

 uint8_t MPU6050_Read_WhoAmI(void)
 {
     uint8_t who_am_i = 0;

     HAL_I2C_Mem_Read(&hi2c1,
                      MPU6050_ADDR,
                      MPU6050_REG_WHO_AM_I,
                      I2C_MEMADD_SIZE_8BIT,
                      &who_am_i,
                      1,
                      100);

     return who_am_i;
 }

 HAL_StatusTypeDef MPU6050_Wake(void)
 {
     uint8_t data = 0x00;

     return HAL_I2C_Mem_Write(&hi2c1,
                              MPU6050_ADDR,
                              MPU6050_REG_PWR_MGMT_1,
                              I2C_MEMADD_SIZE_8BIT,
                              &data,
                              1,
                              100);
 }
 HAL_StatusTypeDef MPU6050_Read_Accel_Raw(int16_t *ax, int16_t *ay, int16_t *az)
 {
     uint8_t data[6];

     HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1,
                                                 MPU6050_ADDR,
                                                 MPU6050_REG_ACCEL_XOUT_H,
                                                 I2C_MEMADD_SIZE_8BIT,
                                                 data,
                                                 6,
                                                 100);

     if (status != HAL_OK)
     {
         return status;
     }

     *ax = (int16_t)((data[0] << 8) | data[1]);
     *ay = (int16_t)((data[2] << 8) | data[3]);
     *az = (int16_t)((data[4] << 8) | data[5]);

     return HAL_OK;
 }
 float Accel_Raw_To_g(int16_t raw)
 {
     return ((float)raw) / MPU6050_ACCEL_SENS_2G;
 }

 float Calculate_Vibration_Metric(float ax_g, float ay_g, float az_g)
 {
     float magnitude = sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));

     return fabsf(magnitude - 1.0f);
 }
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);
   // _print("[BOOT] STM32 industrial node");
  	/* _print("\r\n[BOOT] STM32 Industrial Sensor Node\r\n");
  	_print("[BOOT] Board: NUCLEO-F446RE\r\n");
  	_print("[BOOT] Firmware: v0.2.0\r\n");
  	_print("[OK] GPIO ready\r\n");
  	_print("[OK] UART ready\r\n"); */
  _print("[BOOT] Checking MPU6050...\r\n");

 if (MPU6050_Check() == HAL_OK)
  {
      _print("[OK] MPU6050 responding on I2C\r\n");

      uint8_t who = MPU6050_Read_WhoAmI();

      char msg[80];
      snprintf(msg, sizeof(msg), "[MPU6050] WHO_AM_I: 0x%02X\r\n", who);
      _print(msg);

      if (who == 0x68)
      {
          _print("[OK] MPU6050 WHO_AM_I correct\r\n");
      }
      else
      {
          _print("[WARN] MPU6050 WHO_AM_I unexpected\r\n");
      }

      if (MPU6050_Wake() == HAL_OK)
      {
          _print("[OK] MPU6050 awake\r\n");
      }
      else
      {
          _print("[ERR] MPU6050 wake failed\r\n");
      }
  }
  else
  {
      _print("[ERR] MPU6050 not responding\r\n");
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    /* USER CODE END WHILE */
 while (1)
 {
     uint16_t adc_avg = Read_ADC_Average();
     uint32_t voltage_mv = ADC_To_mV(adc_avg);
     uint32_t ntc_resistance = NTC_Resistance_Ohm(voltage_mv);
     float temperature_c = NTC_Temperature_C(ntc_resistance);

     int16_t ax_raw = 0;
     int16_t ay_raw = 0;
     int16_t az_raw = 0;

     char msg[250];

     if (MPU6050_Read_Accel_Raw(&ax_raw, &ay_raw, &az_raw) == HAL_OK)
     {
         float ax_g = Accel_Raw_To_g(ax_raw);
         float ay_g = Accel_Raw_To_g(ay_raw);
         float az_g = Accel_Raw_To_g(az_raw);

         float vibration = Calculate_Vibration_Metric(ax_g, ay_g, az_g);

         snprintf(msg, sizeof(msg),
                  "Temp: %.1f C | ADC: %u | AX: %.2f g | AY: %.2f g | AZ: %.2f g | Vib: %.3f\r\n",
                  temperature_c,
                  adc_avg,
                  ax_g,
                  ay_g,
                  az_g,
                  vibration);
     }
     else
     {
         snprintf(msg, sizeof(msg),
                  "Temp: %.1f C | ADC: %u | MPU6050 read error\r\n",
                  temperature_c,
                  adc_avg);
     }

     _print(msg);

     HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
     HAL_Delay(500);
 }
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */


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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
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
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
