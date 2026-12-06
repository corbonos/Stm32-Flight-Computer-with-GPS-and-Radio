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
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LOG_START_ADDR  0x08007000U
#define LOG_END_ADDR    0x08008000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_tx;

/* USER CODE BEGIN PV */
uint32_t log_addr;
uint32_t last_log_tick;
uint8_t  rc_reset, rc_cmd;
uint16_t ms_prom[8];
uint8_t  ms_raw[2];
uint32_t ms_d1, ms_d2,ax_d1;
uint8_t  ms_adc[3];
uint8_t  rc_reset;
uint16_t ms_prom[8];
uint32_t ms_d1, ms_d2;
int32_t  dT, TEMP, P;          /* TEMP in 0.01 C, P in Pa */
uint8_t acc_ok;
uint8_t acc_devid;
int16_t acc_x_raw, acc_y_raw, acc_z_raw;
float   acc_x_g, acc_y_g, acc_z_g;
float    temperature_c, pressure_mbar;
int altitude;
#define P0_PA   101325.0f
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
#define ALT_LOW()  HAL_GPIO_WritePin(CSAlt_GPIO_Port, CSAlt_Pin, GPIO_PIN_RESET)
#define ALT_HIGH() HAL_GPIO_WritePin(CSAlt_GPIO_Port, CSAlt_Pin, GPIO_PIN_SET)
#define ACC_LOW()  HAL_GPIO_WritePin(CSAcc_GPIO_Port, CSAcc_Pin, GPIO_PIN_RESET)
#define ACC_HIGH() HAL_GPIO_WritePin(CSAcc_GPIO_Port, CSAcc_Pin, GPIO_PIN_SET)


static uint32_t MS5611_ReadADC(uint8_t convert_cmd)
	{
	    uint8_t cmd = convert_cmd;
	    uint8_t adc[3] = {0};

	    ALT_LOW();
	    HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
	    ALT_HIGH();
	    HAL_Delay(10);                       /* OSR 4096 needs about 9 ms */

	    cmd = 0x00;                          /* ADC read */
	    ALT_LOW();
	    HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
	    HAL_SPI_Receive(&hspi1, adc, 3, 100);
	    ALT_HIGH();

	    return ((uint32_t)adc[0] << 16) | ((uint32_t)adc[1] << 8) | adc[2];
	}
static void ADXL_ReadXYZ(void)
{
    uint8_t cmd = 0x80 | 0x40 | 0x32;
    uint8_t raw[6];

    ACC_LOW();                                  /* CS stays low for all 6 bytes */
    HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
    HAL_SPI_Receive(&hspi1, raw, 6, 100);
    ACC_HIGH();

    acc_x_raw = (int16_t)((raw[1] << 8) | raw[0]);   /* little-endian */
    acc_y_raw = (int16_t)((raw[3] << 8) | raw[2]);
    acc_z_raw = (int16_t)((raw[5] << 8) | raw[4]);

    acc_x_g = acc_x_raw * 0.0039f;
    acc_y_g = acc_y_raw * 0.0039f;
    acc_z_g = acc_z_raw * 0.0039f;
}
	static void MS5611_Compute(void)
	{
	    int64_t C1 = ms_prom[1], C2 = ms_prom[2], C3 = ms_prom[3];
	    int64_t C4 = ms_prom[4], C5 = ms_prom[5], C6 = ms_prom[6];

	    dT   = (int32_t)ms_d2 - (int32_t)(C5 * 256);
	    TEMP = 2000 + (int32_t)(((int64_t)dT * C6) / 8388608);               /* /2^23 */

	    int64_t OFF  = C2 * 65536 + (C4 * dT) / 128;                          /* 2^16, 2^7 */
	    int64_t SENS = C1 * 32768 + (C3 * dT) / 256;                          /* 2^15, 2^8 */

	    /* second-order compensation for low temperature */
	    if (TEMP < 2000)
	    {
	        int64_t t    = TEMP - 2000;
	        int64_t T2   = ((int64_t)dT * dT) / 2147483648LL;                 /* /2^31 */
	        int64_t OFF2 = 5 * t * t / 2;
	        int64_t SENS2 = 5 * t * t / 4;

	        if (TEMP < -1500)
	        {
	            int64_t u = TEMP + 1500;
	            OFF2  += 7 * u * u;
	            SENS2 += 11 * u * u / 2;
	        }
	        TEMP -= (int32_t)T2;
	        OFF  -= OFF2;
	        SENS -= SENS2;
	    }

	    P = (int32_t)((((int64_t)ms_d1 * SENS) / 2097152 - OFF) / 32768);     /* /2^21, /2^15 */

	    temperature_c = TEMP / 100.0f;
	    pressure_mbar = P / 100.0f;
	    altitude      = 44330.0f * (1.0f - powf((float)P / P0_PA, 0.1903f));
	}
	static void ADXL_WriteReg(uint8_t reg, uint8_t val)
	{
	    uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val };
	    ACC_LOW();
	    HAL_SPI_Transmit(&hspi1, tx, 2, 100);
	    ACC_HIGH();
	}
	static uint8_t ADXL_ReadReg(uint8_t reg)
		{
		    uint8_t cmd = 0x80 | (reg & 0x3F);
		    uint8_t val = 0;
		    ACC_LOW();
		    HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
		    HAL_SPI_Receive(&hspi1, &val, 1, 100);
		    ACC_HIGH();
		    return val;
		}
	static void ADXL_Init(void)
	{
	    ACC_HIGH();
	    HAL_Delay(10);

	    acc_devid = ADXL_ReadReg(0x00);
	    acc_ok = (acc_devid == 0xE5);              /* 0xE5 = ADXL345 */
	    if (!acc_ok) return;

	    ADXL_WriteReg(0x31, 0x0B); /* full resolution, +/-16 g */
	    ADXL_WriteReg(0x2C, 0x0A); /* 100 Hz output data rate */
	    ADXL_WriteReg(0x2D, 0x08); /* measurement mode */
	}

	static void Log_Erase(void)
	{
	    FLASH_EraseInitTypeDef e = {0};
	    uint32_t page_err = 0;

	    e.TypeErase   = FLASH_TYPEERASE_PAGES;
	    e.PageAddress = LOG_START_ADDR;
	    e.NbPages     = (LOG_END_ADDR - LOG_START_ADDR) / FLASH_PAGE_SIZE;

	    HAL_FLASH_Unlock();
	    HAL_FLASHEx_Erase(&e, &page_err);
	    HAL_FLASH_Lock();
	    log_addr = LOG_START_ADDR;
	}

	static void Log_FindEnd(void)
	{
	    log_addr = LOG_START_ADDR;
	    while (log_addr < LOG_END_ADDR && *(volatile uint16_t *)log_addr != 0xFFFF)
	    {
	        log_addr += 2;
	    }
	}

	static HAL_StatusTypeDef Log_Write(float altitude_m)
	{
	    if (log_addr >= LOG_END_ADDR) return HAL_ERROR;   // log full

	    // encode: 0.1 m steps with +500 m offset, so 0xFFFF never occurs
	    float v = altitude_m * 10.0f + 5000.0f;
	    if (v < 0.0f)      v = 0.0f;
	    if (v > 65534.0f)  v = 65534.0f;
	    uint16_t word = (uint16_t)v;

	    HAL_FLASH_Unlock();
	    HAL_StatusTypeDef s = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, log_addr, word);
	    HAL_FLASH_Lock();

	    if (s == HAL_OK) log_addr += 2;
	    return s;
	}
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
  MX_I2C1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(CSAcc_GPIO_Port, CSAcc_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(CSAlt_GPIO_Port, CSAlt_Pin, GPIO_PIN_SET);
  HAL_Delay(10);
  ADXL_Init();
  uint8_t cmd = 0x1E;                         /* reset */
   ALT_LOW();
   rc_reset = HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
   HAL_Delay(5);
   ALT_HIGH();
   HAL_Delay(5);

   for (uint8_t k = 0; k < 8; k++)             /* read PROM */
   {
       uint8_t raw[2] = {0, 0};
       cmd = 0xA0 + (k * 2);
       ALT_LOW();
       HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
       HAL_SPI_Receive(&hspi1, raw, 2, 100);
       ALT_HIGH();
       ms_prom[k] = ((uint16_t)raw[0] << 8) | raw[1];
   }
  /* ms_d1 = MS5611_ReadADC(0x48);
   	  ms_d2 = MS5611_ReadADC(0x58);
   	  MS5611_Compute();
   	  int alt_ref = altitude;*/

  Log_Erase(); //uncomment to erase data
  //Log_FindEnd(); //comment to append data
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  	ADXL_ReadXYZ();
	  	ms_d1 = MS5611_ReadADC(0x48);
	  	ms_d2 = MS5611_ReadADC(0x58);
	  	MS5611_Compute();

	  	if (HAL_GetTick() - last_log_tick >= 500)    /* 2 samples per second */
	  	{
	  	    last_log_tick = HAL_GetTick();
	  	    Log_Write(altitude);
	  	}
  /* USER CODE END 3 */
}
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
  hi2c1.Init.Timing = 0x00201D2B;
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
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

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
  HAL_GPIO_WritePin(GPIOA, CSAlt_Pin|CSAcc_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, CSRF_Pin|RFSW_Pin|Buzz_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, Fire1_Pin|Fire2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : CSAlt_Pin CSAcc_Pin CSRF_Pin RFSW_Pin
                           Buzz_Pin */
  GPIO_InitStruct.Pin = CSAlt_Pin|CSAcc_Pin|CSRF_Pin|RFSW_Pin
                          |Buzz_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : Fire1_Pin Fire2_Pin */
  GPIO_InitStruct.Pin = Fire1_Pin|Fire2_Pin;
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
