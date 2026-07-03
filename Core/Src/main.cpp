/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.cpp
  * @brief          : Exhaust Temperature Sensor — bring-up (UART only, no N2K yet)
  *
  * Hardware (SDolve PCB123):
  *   MAX31856 T+/T-  <- K-type thermocouple, wired to CN3 pins 5 (T+) / 4 (T-)
  *   CS_TC   (PA1)   -> MAX31856 chip-select, through U12 isolator -> CS_ISO_TC
  *   EN_SPI  (PA3)   -> shared SPI bus isolator enable (active-high, U11)
  *   SPI1            -> PA5/PA6/PA7 (SCK/MISO/MOSI, 22 Ω series)
  *   USART1          -> debug output (115200 8N1)
  *
  * This is phase 1: just prove the sensor reads correctly over UART.
  * CAN / NMEA2000 (PGN 130316, Temperature Extended Range) is added later —
  * Core/Libs/NMEA2000-master, NMEA2000_STM32-master and STM32_CAN-main are
  * already present and building (see CMakeLists.txt) for that next step.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
extern "C" {
  #include "max31856.h"
  #include "exhaust_temperature.h"
}

#include <stdio.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TEMP_POLL_PERIOD_MS   1000   // ms - how often to read the MAX31856
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static uint32_t last_temp_poll = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void PollExhaustTemperature(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
extern "C" UART_HandleTypeDef huart1;

static void PollExhaustTemperature(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - last_temp_poll) < TEMP_POLL_PERIOD_MS) { return; }
  last_temp_poll = now;

  float   temp_c    = 0.0f;
  uint8_t fault_sr   = 0u;
  uint8_t has_fault  = MAX31856_ReadTemperature(&temp_c, &fault_sr);

  char    msg[64];
  int     n;
  int     ti = (int)(temp_c * 100.0f);

  if (!has_fault) {
    n = snprintf(msg, sizeof(msg), "Exhaust temp: %d.%02d C\r\n",
                 ti / 100, (ti < 0 ? -ti : ti) % 100);
  } else {
    n = snprintf(msg, sizeof(msg), "Exhaust temp: FAULT (%s)\r\n",
                 ExhaustTemp_FaultString(fault_sr));
  }
  if (n > 0) { HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)n, 100); }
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  HAL_Delay(200);

  HAL_UART_Transmit(&huart1, (uint8_t *)"=== SDolve Exhaust Temperature (bring-up) ===\r\n", 48, 100);

  // Power up the shared SPI bus isolator before talking to the MAX31856.
  // Left enabled continuously for this bring-up build; gate it per-poll
  // later if power budget matters once N2K is wired in.
  HAL_GPIO_WritePin(EN_SPI_GPIO_Port, EN_SPI_Pin, GPIO_PIN_SET);
  HAL_Delay(1);

  if (MAX31856_Init(MAX31856_TC_TYPE_K) != 0) {
    HAL_UART_Transmit(&huart1, (uint8_t *)"MAX31856 init FAILED (check wiring/EN_SPI/CS_TC)\r\n", 51, 100);
  } else {
    HAL_UART_Transmit(&huart1, (uint8_t *)"MAX31856 OK\r\n", 13, 100);
  }

  HAL_UART_Transmit(&huart1, (uint8_t *)"System ready!\r\n\r\n", 17, 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    PollExhaustTemperature();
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

  // 72 MHz (HSE 8 MHz x PLL x9), PCLK1 = 36 MHz, PCLK2 = 72 MHz.
  RCC_OscInitStruct.OscillatorType  = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState        = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue  = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState        = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState    = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource   = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL      = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                   | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }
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
  while (1) { }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
