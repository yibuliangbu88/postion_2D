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
#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_tim.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "can.h"
#include "spi.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mag_encoder.h"
#include "message_app.h"
#include "app_build_config.h"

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

/* USER CODE BEGIN PV */
uint8_t rcv_buf[64] = {0U};
volatile int rcv_flag = 0;
volatile uint32_t g_uart_idle_irq_cnt = 0U;
volatile uint32_t g_uart_rx_deal_cnt = 0U;
volatile uint32_t g_uart_dma_restart_ok_cnt = 0U;
volatile uint32_t g_uart_dma_restart_fail_cnt = 0U;
volatile uint32_t g_uart_rcv_deal_call_cnt = 0U;
uint8_t g_uart_rx_shadow_buf[64] = {0U};
volatile uint8_t g_uart_rx_shadow_ready = 0U;
volatile uint8_t g_uart_last_frame[8] = {0U};
volatile uint8_t g_uart_last_cmd_frame[8] = {0U};
volatile uint32_t g_uart_last_cmd_ok_cnt = 0U;
volatile uint16_t g_uart_last_rx_len = 0U;
volatile uint16_t g_uart_last_cmd_pos = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
void App_RtosRunTimeStatsInit(void);
static void App_IMU_ResetOnBoot(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_IMU_ResetOnBoot(void)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_Delay(20U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  HAL_Delay(100U);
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
  App_IMU_ResetOnBoot();
#if (APP_CAN_ENABLE != 0U)
  MX_FDCAN2_Init();
#endif
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  MagEncoder_Init(1, &hspi1, GPIOA, GPIO_PIN_4);
  MagEncoder_Init(2, &hspi2, GPIOB, GPIO_PIN_12);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  App_RtosRunTimeStatsInit();

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();
	
  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    (void)Rcv_DealData();
    MessageApp_Process();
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 108;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void Rcv_IdleCallback(void)
{
  uint8_t i;
  uint16_t rx_len;

  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) == SET)
  {
    g_uart_idle_irq_cnt++;
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);

    if ((huart1.RxXferSize != 0U) && (huart1.RxXferCount <= huart1.RxXferSize))
    {
      rx_len = (uint16_t)(huart1.RxXferSize - huart1.RxXferCount);
    }
    else
    {
      rx_len = 0U;
    }

    if (rx_len > (uint16_t)sizeof(rcv_buf))
    {
      rx_len = (uint16_t)sizeof(rcv_buf);
    }

    g_uart_last_rx_len = rx_len;
    for (i = 0U; i < (uint8_t)sizeof(g_uart_rx_shadow_buf); i++)
    {
      if (i < rx_len)
      {
        g_uart_rx_shadow_buf[i] = rcv_buf[i];
      }
      else
      {
        g_uart_rx_shadow_buf[i] = 0U;
      }
    }

    for (i = 0U; i < 8U; i++)
    {
      if (i < rx_len)
      {
        g_uart_last_frame[i] = g_uart_rx_shadow_buf[i];
      }
      else
      {
        g_uart_last_frame[i] = 0U;
      }
    }

    g_uart_rx_shadow_ready = 1U;
    rcv_flag = (rx_len > 0U) ? 1 : 0;

    if (HAL_UART_Receive_IT(&huart1, rcv_buf, sizeof(rcv_buf)) == HAL_OK)
    {
      g_uart_dma_restart_ok_cnt++;
    }
    else
    {
      g_uart_dma_restart_fail_cnt++;
    }
  }
}

int Rcv_DealData(void)
{
  uint8_t local_buf[64];
  uint8_t i;
  uint16_t local_len;
  uint8_t cmd_found = 0U;

  g_uart_rcv_deal_call_cnt++;

  if ((rcv_flag == 1) && (g_uart_rx_shadow_ready == 1U))
  {
    g_uart_rx_deal_cnt++;
    local_len = g_uart_last_rx_len;
    if (local_len > (uint16_t)sizeof(local_buf))
    {
      local_len = (uint16_t)sizeof(local_buf);
    }

    for (i = 0U; i < local_len; i++)
    {
      local_buf[i] = g_uart_rx_shadow_buf[i];
    }
    for (i = local_len; i < (uint16_t)sizeof(local_buf); i++)
    {
      local_buf[i] = 0U;
    }

    g_uart_rx_shadow_ready = 0U;
    rcv_flag = 0;

    if (local_len >= 8U)
    {
      uint16_t pos;
      for (pos = 0U; pos <= (uint16_t)(local_len - 8U); pos++)
      {
        if ((local_buf[pos] == 0x0FU) &&
            (local_buf[pos + 1U] == 0xA5U) &&
            (local_buf[pos + 7U] == 0xAAU))
        {
          for (i = 0U; i < 8U; i++)
          {
            g_uart_last_cmd_frame[i] = local_buf[pos + i];
          }
          g_uart_last_cmd_pos = pos;
          g_uart_last_cmd_ok_cnt++;
          MessageApp_OnUartRx(&local_buf[pos], 8U);
          cmd_found = 1U;
        }
      }
    }

    if ((cmd_found == 0U) && (local_len > 0U))
    {
      MessageApp_OnUartRx(local_buf, local_len);
    }

    for (i = 0U; i < (uint16_t)sizeof(rcv_buf); i++)
    {
      rcv_buf[i] = 0U;
    }
    for (i = 0U; i < (uint16_t)sizeof(g_uart_rx_shadow_buf); i++)
    {
      g_uart_rx_shadow_buf[i] = 0U;
    }
    g_uart_last_rx_len = 0U;
    return 0;
  }

  return -1;
}

void Uart1_RxStart(void)
{
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
  (void)HAL_UART_Receive_IT(&huart1, rcv_buf, sizeof(rcv_buf));
}

void ClearUARTErrors(USART_TypeDef *instance)
{
  (void)instance;
  __HAL_UART_CLEAR_PEFLAG(&huart1);
  __HAL_UART_CLEAR_FEFLAG(&huart1);
  __HAL_UART_CLEAR_NEFLAG(&huart1);
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  __HAL_UART_CLEAR_IDLEFLAG(&huart1);
  (void)HAL_UART_AbortReceive(&huart1);
  (void)HAL_UART_Receive_IT(&huart1, rcv_buf, sizeof(rcv_buf));
}

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM17 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17) {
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

#ifdef  USE_FULL_ASSERT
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
