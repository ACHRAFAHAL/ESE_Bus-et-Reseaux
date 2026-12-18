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
#include <stdio.h>
#include "mpu9250.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BMP280_ADDR            (0x77 << 1)
#define BMP280_REG_ID          0xD0
#define BMP280_CHIP_ID         0x58
#define BMP280_REG_CTRL_MEAS   0xF4
#define BMP280_CTRL_MEAS_VAL   0x57        // osrs_t x2 (010) | osrs_p x16 (101) | mode normal (11)
#define BMP280_REG_CALIB_START 0x88        // Debut des 24 octets d'etalonnage (0x88 -> 0x9F)
#define BMP280_REG_DATA_START  0xF7        // Debut des 6 octets de mesure (0xF7 -> 0xFC)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t reg_id = BMP280_REG_ID;
uint8_t chip_id = 0;
uint8_t cfg_tx[2] = {BMP280_REG_CTRL_MEAS, BMP280_CTRL_MEAS_VAL};
uint8_t ctrl_meas_read = 0;

// Coefficients d'etalonnage (Table 17 datasheet BMP280)
uint16_t dig_T1, dig_P1;
int16_t  dig_T2, dig_T3;
int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

// Variable globale partagee entre compensation temperature et pression
int32_t t_fine = 0;

// Valeurs brutes 32 bits non compensees
int32_t adc_P = 0;
int32_t adc_T = 0;

// Handle et mesures de l'accelerometre MPU9250
MPU9250_Handle_t hmpu;
uint8_t mpu_ok = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
int32_t bmp280_compensate_T_int32(int32_t adc_T);
uint32_t bmp280_compensate_P_int32(int32_t adc_P);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  Compensation temperature 32 bits (Datasheet BMP280, Annexe 8.2)
  * @param  adc_T : temperature brute non compensee (20 bits dans un int32_t)
  * @retval Temperature en 0.01 degC (ex: 2508 = 25.08 degC)
  */
int32_t bmp280_compensate_T_int32(int32_t adc_T)
{
  int32_t var1, var2, T;
  var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) *
          ((int32_t)dig_T3)) >> 14;
  t_fine = var1 + var2;
  T = (t_fine * 5 + 128) >> 8;
  return T;
}

/**
  * @brief  Compensation pression 32 bits (Datasheet BMP280, Annexe 8.2)
  * @note   Necessite l'appel prealable de bmp280_compensate_T_int32() pour t_fine
  * @param  adc_P : pression brute non compensee (20 bits dans un int32_t)
  * @retval Pression en Pa (ex: 101325 = 1013.25 hPa)
  */
uint32_t bmp280_compensate_P_int32(int32_t adc_P)
{
  int32_t var1, var2;
  uint32_t p;

  var1 = (((int32_t)t_fine) >> 1) - (int32_t)64000;
  var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)dig_P6);
  var2 = var2 + ((var1 * ((int32_t)dig_P5)) << 1);
  var2 = (var2 >> 2) + (((int32_t)dig_P4) << 16);
  var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
          ((((int32_t)dig_P2) * var1) >> 1)) >> 18;
  var1 = ((((32768 + var1)) * ((int32_t)dig_P1)) >> 15);

  if (var1 == 0)
  {
    return 0; // Evite toute division par zero
  }

  p = (((uint32_t)(((int32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
  if (p < 0x80000000)
  {
    p = (p << 1) / ((uint32_t)var1);
  }
  else
  {
    p = (p / (uint32_t)var1) * 2;
  }

  var1 = (((int32_t)dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
  var2 = (((int32_t)(p >> 2)) * ((int32_t)dig_P8)) >> 13;
  p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
  return p;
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
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  HAL_Delay(50);
  printf("-----------------------\r\n");

  // 1. Identification (Registre 0xD0 -> attendu 0x58)
  for (uint8_t attempt = 0; attempt < 5; attempt++)
  {
    if (HAL_I2C_Master_Transmit(&hi2c1, BMP280_ADDR, &reg_id, 1, 100) == HAL_OK &&
        HAL_I2C_Master_Receive(&hi2c1, BMP280_ADDR, &chip_id, 1, 100) == HAL_OK)
    {
      printf("ID BMP280 : 0x%02X\r\n", chip_id);
      break;
    }
    HAL_Delay(20);
  }

  // 2. Configuration (Ecriture de 0x57 dans 0xF4, puis relecture immediate)
  for (uint8_t attempt = 0; attempt < 5; attempt++)
  {
    if (HAL_I2C_Master_Transmit(&hi2c1, BMP280_ADDR, cfg_tx, 2, 100) == HAL_OK &&
        HAL_I2C_Master_Receive(&hi2c1, BMP280_ADDR, &ctrl_meas_read, 1, 100) == HAL_OK)
    {
      printf("ctrl_meas : 0x%02X\r\n", ctrl_meas_read);
      break;
    }
    HAL_Delay(20);
  }

  // 3. Recuperation en une fois des 24 octets d'etalonnage (0x88 -> 0x9F) avec tentatives
  uint8_t reg_calib = BMP280_REG_CALIB_START;
  uint8_t calib[24] = {0};
  uint8_t calib_ok = 0;

  for (uint8_t attempt = 0; attempt < 10; attempt++)
  {
    if (HAL_I2C_Master_Transmit(&hi2c1, BMP280_ADDR, &reg_calib, 1, 200) == HAL_OK &&
        HAL_I2C_Master_Receive(&hi2c1, BMP280_ADDR, calib, 24, 200) == HAL_OK)
    {
      dig_T1 = (uint16_t)((calib[1] << 8) | calib[0]);
      dig_T2 = (int16_t)((calib[3] << 8) | calib[2]);
      dig_T3 = (int16_t)((calib[5] << 8) | calib[4]);

      dig_P1 = (uint16_t)((calib[7] << 8) | calib[6]);
      dig_P2 = (int16_t)((calib[9] << 8) | calib[8]);
      dig_P3 = (int16_t)((calib[11] << 8) | calib[10]);
      dig_P4 = (int16_t)((calib[13] << 8) | calib[12]);
      dig_P5 = (int16_t)((calib[15] << 8) | calib[14]);
      dig_P6 = (int16_t)((calib[17] << 8) | calib[16]);
      dig_P7 = (int16_t)((calib[19] << 8) | calib[18]);
      dig_P8 = (int16_t)((calib[21] << 8) | calib[20]);
      dig_P9 = (int16_t)((calib[23] << 8) | calib[22]);

      if (dig_T1 != 0 && dig_P1 != 0)
      {
        calib_ok = 1;
        printf("Etalonnage OK : dig_T1=%u, dig_T2=%d, dig_T3=%d | dig_P1=%u\r\n",
               dig_T1, dig_T2, dig_T3, dig_P1);
        break;
      }
    }
    HAL_Delay(30);
  }

  if (!calib_ok)
  {
    printf("Erreur lecture etalonnage I2C\r\n");
  }

  // 4. Initialisation de l'accelerometre MPU9250 (+/- 2g)
  if (MPU9250_Init(&hmpu, &hi2c1, MPU9250_ACCEL_FS_2G) == HAL_OK)
  {
    mpu_ok = 1;
    printf("ID MPU9250 : 0x%02X (addr 0x%02X)\r\n", hmpu.who_am_i, (unsigned int)hmpu.dev_addr);
  }
  else
  {
    printf("Erreur init MPU9250 (WHO_AM_I=0x%02X)\r\n", hmpu.who_am_i);
  }
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t reg_data = BMP280_REG_DATA_START;
    uint8_t raw[6] = {0};

    if (HAL_I2C_Master_Transmit(&hi2c1, BMP280_ADDR, &reg_data, 1, 100) == HAL_OK &&
        HAL_I2C_Master_Receive(&hi2c1, BMP280_ADDR, raw, 6, 100) == HAL_OK)
    {
      adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
      adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));

      // Si le capteur a subi une micro-coupure d'alimentation (0x80000), on le reconfigure
      if (adc_T == 0x80000 || adc_P == 0x80000)
      {
        HAL_I2C_Master_Transmit(&hi2c1, BMP280_ADDR, cfg_tx, 2, 100);
        printf("Capteur reinitialise (micro-coupure), reconfiguration envoyee...\r\n");
      }
      else
      {
        // Compensation 32 bits (temperature d'abord pour calculer t_fine, puis pression)
        int32_t temp_c100 = bmp280_compensate_T_int32(adc_T);
        uint32_t press_pa = bmp280_compensate_P_int32(adc_P);

        int32_t t_abs = (temp_c100 < 0) ? -temp_c100 : temp_c100;

        printf("Brut -> adc_T=%ld, adc_P=%ld | Temp : %s%ld.%02ld C | Pression : %lu.%02lu hPa (%lu Pa)\r\n",
               adc_T,
               adc_P,
               (temp_c100 < 0) ? "-" : "",
               t_abs / 100,
               t_abs % 100,
               press_pa / 100,
               press_pa % 100,
               press_pa);
      }
    }
    else
    {
      printf("Erreur lecture mesures BMP280 I2C\r\n");
    }

    if (mpu_ok)
    {
      MPU9250_AccelRaw_t accel_raw = {0};
      MPU9250_AccelMg_t accel_mg = {0};

      if (MPU9250_ReadAccelRaw(&hmpu, &accel_raw) == HAL_OK)
      {
        MPU9250_ConvertToMg(&hmpu, &accel_raw, &accel_mg);
        printf("Accel Brut -> X=%d, Y=%d, Z=%d | mg -> X=%ld, Y=%ld, Z=%ld\r\n",
               accel_raw.x, accel_raw.y, accel_raw.z,
               accel_mg.x_mg, accel_mg.y_mg, accel_mg.z_mg);
      }
      else
      {
        printf("Erreur lecture accelerometre MPU9250\r\n");
      }
    }

    HAL_Delay(500);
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
  hi2c1.Init.ClockSpeed = 20000;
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
