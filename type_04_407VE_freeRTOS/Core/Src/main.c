/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "dm_imu.h"
#include "arm_math.h"
#include "IM_TEST.h"
#include "stdio.h"
#include "AS5048.h"
#include "bsp_can.h"
#include "TOF050C.h"
#include "message_app.h"
#include "app_build_config.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define USART_CR3_RXFTIE ((uint32_t)0x00008000)

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint8_t receive_buff[8] = {0}; // init  
int receivefactor[2];
// header x_low x_high y y yaw yaw footer
uint8_t tx_buff[255];

extern AS5048 AS5048s[AS5048_NUMBER];
float i = 0;
extern float ACCX,ACCY,ACCZ;
//float tt_x = 0;
//float tt_y = 0;
//float tt_x_real = 0;
//float tt_y_real = 0;

int add = 0;
int times = 0;


int fputc(int ch, FILE *f){
	//HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&ch, 1);
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
  return ch;
}

typedef struct struct_message
{
  uint8_t header;
  uint8_t parity;
  uint8_t data[6];
  uint8_t footer;
} DataPacket;

DataPacket DataRe;
uint8_t USART_FLAG = 0;


uint8_t USART1_RX_BUF[100]; 
uint16_t USART1_RX_STA = 0; 
uint8_t aRxBuffer1[1];		  
UART_HandleTypeDef UART1_Handler; 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t rcv_buf[64] = {0};
int rcv_err = 3;
char mpu_buff[64];
uint16_t rxclear = 0;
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
int rst_temp = 0;
volatile uint32_t g_main_boot_stage = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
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
  g_main_boot_stage = 1U;

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_TIM11_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_CAN2_Init();
  #if (APP_I2C2_INIT_ENABLE != 0U)
  MX_I2C2_Init();
  #endif
  g_main_boot_stage = 2U;
  /* USER CODE BEGIN 2 */
  /* UART1 RX DMA + IDLE is started in message task after scheduler starts. */
	#if (APP_EARLY_SENSOR_INIT_ENABLE != 0U)
    AS5048_init(1,&hspi1,GPIOA,GPIO_PIN_4);
    AS5048_init(2,&hspi2,GPIOB,GPIO_PIN_12);
    
    imu_init(0x01, 0x00, &hcan1);
    imu_change_to_request();
    
    VL6180X_Init();
    VL6180X_ConfigureDefault();
    
    can_filter_init();
#endif
	/* Legacy timer-driven IM_TEST path is disabled in RTOS architecture.
	   RTOS task threads now handle IMU/encoder/lidar/fusion processing. */

		
//	SelfCalibration();
	
//	HAL_Delay(100);
	

//  mpu_data[0].PITCH_ANGLE_BEG = mpu_data[0].PITCH_ANGLE;
//  mpu_data[0].YAW_ANGLE_BEG =   mpu_data[0].YAW_ANGLE;
//  mpu_data[0].ROLL_ANGLE_BEG =  mpu_data[0].ROLL_ANGLE;
//  
  /* USER CODE END 2 */

  /* Init scheduler */
  g_main_boot_stage = 30U;
  osKernelInitialize();  /* Call init function for freertos objects (in freertos.c) */
  g_main_boot_stage = 31U;
  g_main_boot_stage = 32U;
  MX_FREERTOS_Init();
  g_main_boot_stage = 33U;

  /* Start scheduler */
  g_main_boot_stage = 34U;
  osKernelStart();
  g_main_boot_stage = 35U;
  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

	
	while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Fallback service loop when scheduler does not take over.
       In normal RTOS run this block is unreachable. */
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
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) //已弃�?
//{
//			while  (huart->Instance == USART1)
//		{
//				USART1_RX_BUF[USART1_RX_STA] = aRxBuffer1[0];
//				if (USART1_RX_STA == 0 && USART1_RX_BUF[USART1_RX_STA] != 0x0F) 	
//				{			
//					HAL_UART_Receive_DMA(&huart1,aRxBuffer1,1);	
//					break; //
//				}
//				USART1_RX_STA++;
//			HAL_UART_Receive_DMA(&huart1,aRxBuffer1,1);
//			if (USART1_RX_STA > 100) USART1_RX_STA = 0;  //
//			if (USART1_RX_BUF[0] == 0x0F && USART1_RX_BUF[7] == 0xAA && USART1_RX_STA == 8)	//�?测包头包尾以及数据包长度
//			{
//				DATARELOAD(USART1_RX_BUF);
//				receivefactor[1]=1;
//				USART1_RX_STA = 0;
//			}
//			else if(!(USART1_RX_BUF[0] == 0x0F && USART1_RX_BUF[7] == 0xAA) && USART1_RX_STA == 8){
//				for(int i=0;i<8;i++)
//					USART1_RX_BUF[i] = 0;
//				USART1_RX_STA = 0;
//			}
//			break;
//		}
//}

//接收函数v2 0602更新后不再使�?
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
//	if(huart->Instance == USART1){
//		if(0x0F==rcv_buf[0]&&0xAA==rcv_buf[7]){
//			DATARELOAD(rcv_buf);
//			if(rcv_err>0) rcv_err --;
//		}
//		for(int i=0;i<8;i++){
//			rcv_buf[i]=0;
//		}
//	}
//}

//0602更新 DMA+空闲中断
void Rcv_IdleCallback(void){
	HAL_StatusTypeDef restart_st;
	uint8_t i;
	uint16_t rx_len;

	/* Count UART idle IRQ events for debug watch. */
	g_uart_idle_irq_cnt++;

	if(__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) == SET){
		/* Clear idle flag and stop current DMA reception window. */
		__HAL_UART_CLEAR_IDLEFLAG(&huart1);
		HAL_UART_DMAStop(&huart1);

		if (huart1.hdmarx != NULL){
			rx_len = (uint16_t)(sizeof(rcv_buf) - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
		}else{
			rx_len = 0U;
		}
		g_uart_last_rx_len = rx_len;

		/* Copy current DMA window to shadow buffer before restarting DMA. */
		for (i = 0U; i < (uint8_t)sizeof(g_uart_rx_shadow_buf); i++){
			if (i < rx_len){
				g_uart_rx_shadow_buf[i] = rcv_buf[i];
			}else{
				g_uart_rx_shadow_buf[i] = 0U;
			}
		}

		/* Mirror first 8 bytes for watch window. */
		for (i = 0U; i < 8U; i++){
			if (i < rx_len){
				g_uart_last_frame[i] = g_uart_rx_shadow_buf[i];
			}else{
				g_uart_last_frame[i] = 0U;
			}
        }

		g_uart_rx_shadow_ready = 1U;
		rcv_flag = (rx_len > 0U) ? 1 : 0;

		/* Re-arm full software RX buffer. */
		restart_st = HAL_UART_Receive_DMA(&huart1, rcv_buf, sizeof(rcv_buf));
		if (restart_st == HAL_OK){
			g_uart_dma_restart_ok_cnt++;
		}else{
			g_uart_dma_restart_fail_cnt++;
		}
	}
}
int Rcv_DealData(void){
	g_uart_rcv_deal_call_cnt++;
	uint8_t local_buf[64];
	uint8_t i;
	uint16_t local_len;
	uint8_t cmd_found = 0U;

	if((1==rcv_flag) && (g_uart_rx_shadow_ready == 1U)){
		/* Count parser-consume events for debug watch. */
		g_uart_rx_deal_cnt++;

		local_len = g_uart_last_rx_len;
		if (local_len > (uint16_t)sizeof(local_buf)){
			local_len = (uint16_t)sizeof(local_buf);
		}

		for(i = 0U; i < local_len; i++){
			local_buf[i] = g_uart_rx_shadow_buf[i];
		}
		for(i = local_len; i < (uint16_t)sizeof(local_buf); i++){
			local_buf[i] = 0U;
		}

		g_uart_rx_shadow_ready = 0U;
		rcv_flag = 0;


		/* Scan payload for one or more binary command frames:
		   0F A5 cmd p0 p1 p2 p3 AA */
		if (local_len >= 8U){
			uint16_t pos;
			for (pos = 0U; pos <= (uint16_t)(local_len - 8U); pos++){
				if ((local_buf[pos] == 0x0FU) &&
					(local_buf[pos + 1U] == 0xA5U) &&
					(local_buf[pos + 7U] == 0xAAU)){
					for(i = 0U; i < 8U; i++){
						g_uart_last_cmd_frame[i] = local_buf[pos + i];
					}
					g_uart_last_cmd_pos = pos;
					g_uart_last_cmd_ok_cnt++;
					MessageApp_OnUartRx(&local_buf[pos], 8U);
					cmd_found = 1U;
				}
			}
		}

		/* Legacy reset frame compatibility. */
		if((local_len >= 8U) && (0xBB==local_buf[0])&&(0xCC==local_buf[7])){
			HAL_GPIO_WritePin(RST_CTRL_GPIO_Port,RST_CTRL_Pin,GPIO_PIN_SET);
			HAL_Delay(500);
			HAL_GPIO_WritePin(RST_CTRL_GPIO_Port,RST_CTRL_Pin,GPIO_PIN_RESET);
		}

		/* If no binary frame matched, pass raw payload to text parser. */
		if ((cmd_found == 0U) && (local_len > 0U)){
			MessageApp_OnUartRx(local_buf, local_len);
		}

		for(i = 0U; i < (uint16_t)sizeof(rcv_buf); i++){
			rcv_buf[i]=0;
		}
		for(i = 0U; i < (uint16_t)sizeof(g_uart_rx_shadow_buf); i++){
			g_uart_rx_shadow_buf[i]=0;
		}
		g_uart_last_rx_len = 0U;

		return 0;
	}else{
		return -1;
	}
}

void Uart1_RxStart(void)
{
  /* Start UART1 RX DMA + IDLE after RTOS scheduler starts.
     This prevents pre-scheduler UART IRQ storm from starving PendSV. */
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
  (void)HAL_UART_Receive_DMA(&huart1, rcv_buf, sizeof(rcv_buf));
}

void ClearUARTErrors(USART_TypeDef *USARTx) {
    // 清除奇偶校验错误
    if (USARTx->SR & USART_SR_PE) {
        (void)USARTx->DR;
    }
    // 清除帧错�?
    if (USARTx->SR & USART_SR_FE) {
        (void)USARTx->DR;
    }
    // 清除 noise error
    if (USARTx->SR & USART_SR_NE) {
        (void)USARTx->DR;
    }
    // 清除 overrun error
    if (USARTx->SR & USART_SR_ORE) {
        (void)USARTx->DR;
    }
    // 重新使能串口
    USARTx->CR1 |= USART_CR1_UE;
    // 重新使能错误中断
    USARTx->CR3 |= USART_CR3_EIE;
    // 重新使能接收超过FIFO阈�?�中�?
    USARTx->CR3 |= USART_CR3_RXFTIE;
		// 重新打开串口接收
		HAL_UART_Receive_DMA(&huart1,rcv_buf,sizeof(rcv_buf));
}


/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM12 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM12) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  /* Keep callback minimal for RTOS scheduling fairness.
     Avoid heavy sensor/computation work in timer ISR context. */
  (void)htim;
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






























