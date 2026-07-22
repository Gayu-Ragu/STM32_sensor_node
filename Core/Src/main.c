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
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
    SYSTEM_NORMAL = 0,
    SYSTEM_WARNING,
    SYSTEM_FAULT
} SystemState_t;

typedef enum
{
    FAULT_NONE = 0,
    FAULT_TEMPERATURE_HIGH,
    FAULT_VIBRATION_HIGH,
    FAULT_MPU6050_ERROR
} FaultCode_t;

typedef struct
{
    uint32_t timestamp_ms;

    uint16_t adc_raw;
    uint32_t voltage_mv;
    uint32_t ntc_resistance_ohm;
    float temperature_c;

    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;

    float accel_x_g;
    float accel_y_g;
    float accel_z_g;

    float vibration_metric;

    uint8_t mpu_ok;

    SystemState_t system_state;
    FaultCode_t fault_code;

} SensorData_t;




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
#define TEMP_WARNING_LIMIT_C       28.0f
#define TEMP_FAULT_LIMIT_C         35.0f
#define VIB_WARNING_LIMIT          0.10f
#define VIB_FAULT_LIMIT            0.25f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ProcessingTask */
osThreadId_t ProcessingTaskHandle;
const osThreadAttr_t ProcessingTask_attributes = {
  .name = "ProcessingTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for CommsTask */
osThreadId_t CommsTaskHandle;
const osThreadAttr_t CommsTask_attributes = {
  .name = "CommsTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* USER CODE BEGIN PV */
osMessageQueueId_t sensorQueueHandle;
osMutexId_t sensorDataMutexHandle;

SensorData_t latestSensorData;


uint8_t latestSensorDataValid = 0;
uint8_t mpu6050Ready = 0;
volatile uint8_t clearFaultRequest = 0;

uint8_t faultLatched = 0;
FaultCode_t latchedFaultCode = FAULT_NONE;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);
void StartSensorTask(void *argument);
void StartProcessingTask(void *argument);
void StartCommsTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
		{
		  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
		  return len;
		}


int __io_putchar(int ch)
	{
	  HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, HAL_MAX_DELAY);
	  return ch;
	}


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
		 osDelay(1);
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

 const char *SystemState_ToString(SystemState_t state)
 {
     switch (state)
     {
         case SYSTEM_NORMAL:
             return "NORMAL";

         case SYSTEM_WARNING:
             return "WARNING";

         case SYSTEM_FAULT:
             return "FAULT";

         default:
             return "UNKNOWN";
     }
 }

 const char *FaultCode_ToString(FaultCode_t fault)
 {
     switch (fault)
     {
         case FAULT_NONE:
             return "NONE";

         case FAULT_TEMPERATURE_HIGH:
             return "TEMP_HIGH";

         case FAULT_VIBRATION_HIGH:
             return "VIBRATION_HIGH";

         case FAULT_MPU6050_ERROR:
             return "MPU6050_ERROR";

         default:
             return "UNKNOWN";
     }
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
  _print("\r\n[BOOT] STM32 Industrial Sensor Node\r\n");
  _print("Initializing Sensors");
  /*	_print("[BOOT] Board: NUCLEO-F446RE\r\n");
  	_print("[BOOT] Firmware: v0.2.0\r\n");
  	_print("[OK] GPIO ready\r\n");
  	_print("[OK] UART ready\r\n");
  	 _print("[BOOT] Checking MPU6050...\r\n");*/

 if (MPU6050_Check() == HAL_OK)
  {
      //_print("[OK] MPU6050 responding on I2C\r\n");

      uint8_t who = MPU6050_Read_WhoAmI();

      char msg[80];
      snprintf(msg, sizeof(msg), "[MPU6050] WHO_AM_I: 0x%02X\r\n", who);
      _print(msg);

      if ((who == 0x68) && (MPU6050_Wake() == HAL_OK))
      {
    	  mpu6050Ready = 1;
          _print("[OK] MPU6050 WHO_AM_I correct\r\n");
      }
      else
      {
    	  mpu6050Ready = 0;
          _print("[WARN] MPU6050 WHO_AM_I unexpected\r\n");
      }
  }

else
{
    mpu6050Ready = 0;
    _print("[ERROR] MPU6050 not responding\r\n");
}

 _print("[BOOT] Starting FreeRTOS scheduler\r\n");
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */


  sensorDataMutexHandle = osMutexNew(NULL);

  if (sensorDataMutexHandle == NULL)
  {
      _print("[ERROR] Sensor-data mutex creation failed\r\n");
      Error_Handler();
  }


  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */


  sensorQueueHandle = osMessageQueueNew(
          4,
          sizeof(SensorData_t),
          NULL
  );

  if (sensorQueueHandle == NULL)
  {
      _print("[ERROR] Sensor queue creation failed\r\n");
      Error_Handler();
  }


  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of ProcessingTask */
  ProcessingTaskHandle = osThreadNew(StartProcessingTask, NULL, &ProcessingTask_attributes);

  /* creation of CommsTask */
  CommsTaskHandle = osThreadNew(StartCommsTask, NULL, &CommsTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    /* USER CODE END WHILE */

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

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
    GPIO_PinState previousButtonState;
    GPIO_PinState currentButtonState;

    SystemState_t currentState = SYSTEM_NORMAL;

    uint32_t lastLedChange = osKernelGetTickCount();
    uint32_t ledInterval = 1000;

    previousButtonState =
            HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);

    for (;;)
    {
        /*
         * Read the latest system state.
         * Use the mutex because ProcessingTask updates this structure.
         */
        if (osMutexAcquire(sensorDataMutexHandle, 0) == osOK)
        {
            if (latestSensorDataValid)
            {
                currentState = latestSensorData.system_state;
            }

            osMutexRelease(sensorDataMutexHandle);
        }

        /*
         * Read the blue user button.
         * The configured falling edge normally means the button is active LOW.
         */
        currentButtonState =
                HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);

        if ((previousButtonState == GPIO_PIN_SET) &&
            (currentButtonState == GPIO_PIN_RESET))
        {
            /* Simple debounce */
            osDelay(30);

            if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin)
                    == GPIO_PIN_RESET)
            {
                clearFaultRequest = 1;
            }
        }

        previousButtonState = currentButtonState;

        /*
         * LED state indication
         */
        if (currentState == SYSTEM_FAULT)
        {
            /* FAULT: solid LED */
            HAL_GPIO_WritePin(
                    GPIOA,
                    GPIO_PIN_5,
                    GPIO_PIN_SET
            );
        }
        else
        {
            if (currentState == SYSTEM_WARNING)
            {
                /* WARNING: fast blink */
                ledInterval = 250;
            }
            else
            {
                /* NORMAL: slow blink */
                ledInterval = 1000;
            }

            if ((osKernelGetTickCount() - lastLedChange)
                    >= ledInterval)
            {
                HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
                lastLedChange = osKernelGetTickCount();
            }
        }

        osDelay(20);
    }
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
    SensorData_t sample;
    uint32_t nextWakeTime = osKernelGetTickCount();

    for (;;)
    {
        memset(&sample, 0, sizeof(sample));

        sample.timestamp_ms = osKernelGetTickCount();

        sample.adc_raw = Read_ADC_Average();

        if (mpu6050Ready)
        {
            if (MPU6050_Read_Accel_Raw(
                    &sample.accel_x_raw,
                    &sample.accel_y_raw,
                    &sample.accel_z_raw) == HAL_OK)
            {
                sample.mpu_ok = 1;
            }
            else
            {
                sample.mpu_ok = 0;
            }
        }
        else
        {
            sample.mpu_ok = 0;
        }

        osMessageQueuePut(
                sensorQueueHandle,
                &sample,
                0,
                0
        );

        nextWakeTime += 100;
        osDelayUntil(nextWakeTime);
    }
}

/* USER CODE BEGIN Header_StartProcessingTask */
/**
* @brief Function implementing the ProcessingTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartProcessingTask */
void StartProcessingTask(void *argument)
{
    SensorData_t sample;

    for (;;)
    {
        if (osMessageQueueGet(
                sensorQueueHandle,
                &sample,
                NULL,
                osWaitForever) == osOK)
        {
            /* ADC and thermistor calculations */
            sample.voltage_mv =
                    ADC_To_mV(sample.adc_raw);

            sample.ntc_resistance_ohm =
                    NTC_Resistance_Ohm(sample.voltage_mv);

            sample.temperature_c =
                    NTC_Temperature_C(
                            sample.ntc_resistance_ohm
                    );

            /* MPU6050 calculations */
            if (sample.mpu_ok)
            {
                sample.accel_x_g =
                        Accel_Raw_To_g(sample.accel_x_raw);

                sample.accel_y_g =
                        Accel_Raw_To_g(sample.accel_y_raw);

                sample.accel_z_g =
                        Accel_Raw_To_g(sample.accel_z_raw);

                sample.vibration_metric =
                        Calculate_Vibration_Metric(
                                sample.accel_x_g,
                                sample.accel_y_g,
                                sample.accel_z_g
                        );
            }
            else
            {
                sample.accel_x_g = 0.0f;
                sample.accel_y_g = 0.0f;
                sample.accel_z_g = 0.0f;
                sample.vibration_metric = 0.0f;
            }

            /* Evaluate system state */
            FaultCode_t activeFault = FAULT_NONE;

            /* Check whether a critical condition currently exists */
            if (!sample.mpu_ok)
            {
                activeFault = FAULT_MPU6050_ERROR;
            }
            else if (sample.temperature_c >= TEMP_FAULT_LIMIT_C)
            {
                activeFault = FAULT_TEMPERATURE_HIGH;
            }
            else if (sample.vibration_metric >= VIB_FAULT_LIMIT)
            {
                activeFault = FAULT_VIBRATION_HIGH;
            }

            /* Latch every critical fault */
            if (activeFault != FAULT_NONE)
            {
                faultLatched = 1;
                latchedFaultCode = activeFault;
            }

            /* Process a user clear request */
            if (clearFaultRequest)
            {
                clearFaultRequest = 0;

                /*
                 * Clear only when the physical fault condition
                 * has disappeared.
                 */
                if (activeFault == FAULT_NONE)
                {
                    faultLatched = 0;
                    latchedFaultCode = FAULT_NONE;
                }
            }

            /* Determine the reported system state */
            if (faultLatched)
            {
                sample.system_state = SYSTEM_FAULT;
                sample.fault_code = latchedFaultCode;
            }
            else if ((sample.temperature_c >= TEMP_WARNING_LIMIT_C) ||
                     (sample.vibration_metric >= VIB_WARNING_LIMIT))
            {
                sample.system_state = SYSTEM_WARNING;
                sample.fault_code = FAULT_NONE;
            }
            else
            {
                sample.system_state = SYSTEM_NORMAL;
                sample.fault_code = FAULT_NONE;
            }
            /* Protect the shared result */
            if (osMutexAcquire(
                    sensorDataMutexHandle,
                    osWaitForever) == osOK)
            {
                latestSensorData = sample;
                latestSensorDataValid = 1;

                osMutexRelease(sensorDataMutexHandle);
            }
        }
    }
}

/* USER CODE BEGIN Header_StartCommsTask */
/**
* @brief Function implementing the CommsTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCommsTask */
void StartCommsTask(void *argument)
{   static SystemState_t previousState = SYSTEM_NORMAL;
    char message[320];
    SensorData_t localData;
    uint8_t dataValid;

    uint32_t nextWakeTime = osKernelGetTickCount();

    for (;;)
    {
        dataValid = 0;

        if (osMutexAcquire(
                sensorDataMutexHandle,
                100) == osOK)
        {
            localData = latestSensorData;
            dataValid = latestSensorDataValid;

            osMutexRelease(sensorDataMutexHandle);
        }

        if (dataValid)
        {
        	snprintf(
        	    message,
        	    sizeof(message),

        	    "[DATA] Tick:%lu | State:%s | Fault:%s\r\n"
        	    "       ADC:%u | V:%lu mV | Temp:%.2f C\r\n"
        	    "       A:(%.3f, %.3f, %.3f) g | Vibration:%.4f | MPU:%s\r\n\r\n",

        	    (unsigned long)localData.timestamp_ms,
        	    SystemState_ToString(localData.system_state),
        	    FaultCode_ToString(localData.fault_code),

        	    (unsigned int)localData.adc_raw,
        	    (unsigned long)localData.voltage_mv,
        	    localData.temperature_c,

        	    localData.accel_x_g,
        	    localData.accel_y_g,
        	    localData.accel_z_g,
        	    localData.vibration_metric,

        	    localData.mpu_ok ? "OK" : "ERROR"
        	);

            _print(message);
            if ((previousState != SYSTEM_FAULT) &&
                (localData.system_state == SYSTEM_FAULT))
            {
                _print(
                    "[ALARM] Critical fault latched\r\n"
                    "[ACTION] Remove the fault condition and press B1 to clear\r\n"
                );
            }

            if ((previousState == SYSTEM_FAULT) &&
                (localData.system_state != SYSTEM_FAULT))
            {
                _print("[OK] Latched fault cleared\r\n");
            }

            previousState = localData.system_state;
        }
        else
        {
            _print("[RTOS] Waiting for first sensor sample...\r\n");
        }

        nextWakeTime += 1000;
        osDelayUntil(nextWakeTime);
    }
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
