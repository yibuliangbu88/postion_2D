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
#include "VL53L0X_BSP.h"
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
volatile uint32_t g_as5048_isr_10k_cnt = 0U;
volatile uint32_t g_as5048_isr_spi1_read_cnt = 0U;
volatile uint32_t g_as5048_isr_spi2_read_cnt = 0U;
volatile uint8_t g_as5048_isr_timer_started = 0U;
volatile uint32_t g_as5048_isr_timer_start_fail_cnt = 0U;
volatile uint32_t g_clk_diag_stage = 0U;
volatile uint32_t g_clk_diag_osc_status = 0U;
volatile uint32_t g_clk_diag_clk_status = 0U;
volatile uint32_t g_clk_diag_hse_ready = 0U;
volatile uint32_t g_clk_diag_pll_ready = 0U;
volatile uint32_t g_clk_diag_sysclk_src = 0U;
volatile uint32_t g_clk_diag_fallback_used = 0U;
volatile uint32_t g_clk_diag_hse_mode = 0U;
volatile uint32_t g_usb_clock_ready = 0U;
volatile uint32_t g_usb_init_call_cnt = 0U;
volatile uint32_t g_usb_init_done = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
#if ((APP_EARLY_SENSOR_INIT_ENABLE != 0U) && (APP_AS5048_ISR_DIAG_ENABLE != 0U))
static void App_StartAs5048DiagTimer(void);
#endif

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
  MX_CAN1_Init();
  MX_TIM11_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_CAN2_Init();
  MX_I2C2_Init();

  /* USER CODE BEGIN 2 */
  /* UART1 RX DMA + IDLE is started in message task after scheduler starts. */
  /*
   * USB 设备初始化放在 RTOS 启动前执行。
   * 如果时钟条件满足，则在这里直接拉起 USB 设备栈；
   * 否则保持关闭，避免异常时钟下出现 USB 枚举失败。
   */
  if ((g_usb_clock_ready != 0U) && (APP_CLOCK_FORCE_HSI == 0U))
  {
    HAL_Delay(20);
    g_usb_init_call_cnt++;
    MX_USB_DEVICE_Init();
    g_usb_init_done = 1U;
  }
  else
  {
    g_usb_init_done = 0U;
  }
  printf("BOOT CLK=%s USB=%s HSE_MODE=%lu FBACK=%lu SYSCLK=0x%08lX\r\n",
         (APP_CLOCK_FORCE_HSI != 0U) ? "HSI" : "AUTO",
         (g_usb_init_done != 0U) ? "ON" : "OFF",
         (unsigned long)g_clk_diag_hse_mode,
         (unsigned long)g_clk_diag_fallback_used,
         (unsigned long)g_clk_diag_sysclk_src);
	#if (APP_EARLY_SENSOR_INIT_ENABLE != 0U)
#if (APP_AS5048_SPI1_ENABLE != 0U)
    AS5048_init(1,&hspi1,GPIOA,GPIO_PIN_4);
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
    AS5048_init(2,&hspi2,GPIOB,GPIO_PIN_12);
#endif
#if (APP_AS5048_BOOT_SELF_TEST_ENABLE != 0U)
    AS5048_Debug_RunBootSelfTest();
#endif
#if (APP_VIRTUAL_SENSOR_ENABLE == 0U)
    imu_init(0x01, 0x11, &hcan1);

    can_filter_init();
#endif
#endif

#if ((APP_EARLY_SENSOR_INIT_ENABLE != 0U) && (APP_AS5048_ISR_DIAG_ENABLE != 0U))
    App_StartAs5048DiagTimer();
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
  osKernelInitialize();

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
  HAL_StatusTypeDef osc_status;
  HAL_StatusTypeDef clk_status;

  g_clk_diag_stage = 1U;
  g_clk_diag_osc_status = 0U;
  g_clk_diag_clk_status = 0U;
  g_clk_diag_hse_ready = 0U;
  g_clk_diag_pll_ready = 0U;
  g_clk_diag_sysclk_src = 0U;
  g_clk_diag_fallback_used = 0U;
  g_clk_diag_hse_mode = 0U;
  g_usb_clock_ready = 0U;

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* 路径 1：优先尝试 25MHz 外部晶振 HSE + PLL，确保 USB 48MHz 时钟可用。 */
  g_clk_diag_stage = 2U;
  /* 路径 1：优先尝试 25MHz 外部晶振 HSE + PLL，确保 USB 48MHz 时钟可用。 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_OFF;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;

  osc_status = HAL_RCC_OscConfig(&RCC_OscInitStruct);
  g_clk_diag_osc_status = (uint32_t)osc_status;
  g_clk_diag_hse_ready = ((RCC->CR & RCC_CR_HSERDY) != 0U) ? 1U : 0U;
  g_clk_diag_pll_ready = ((RCC->CR & RCC_CR_PLLRDY) != 0U) ? 1U : 0U;

  if (osc_status != HAL_OK)
  {
    /* 路径 2：若外部时钟工作在旁路模式，则尝试 HSE_BYPASS + PLL。 */
    g_clk_diag_stage = 3U;
    /* 路径 2：若外部时钟工作在旁路模式，则尝试 HSE_BYPASS + PLL。 */

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
    RCC_OscInitStruct.HSIState = RCC_HSI_OFF;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 25;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;

    osc_status = HAL_RCC_OscConfig(&RCC_OscInitStruct);
    g_clk_diag_osc_status = (uint32_t)osc_status;
    g_clk_diag_hse_ready = ((RCC->CR & RCC_CR_HSERDY) != 0U) ? 1U : 0U;
    g_clk_diag_pll_ready = ((RCC->CR & RCC_CR_PLLRDY) != 0U) ? 1U : 0U;

    if (osc_status == HAL_OK)
    {
      g_clk_diag_hse_mode = 2U;
      g_usb_clock_ready = 1U;
    }
    else
    {
      /* HSI+PLL fallback keeps USB available when PLLQ still provides 48MHz. */
      g_clk_diag_stage = 0x31U;
      g_clk_diag_fallback_used = 1U;
      HAL_RCC_DeInit();

      RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
      RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
      RCC_OscInitStruct.HSIState = RCC_HSI_ON;
      RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
      RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
      RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
      RCC_OscInitStruct.PLL.PLLM = 16;
      RCC_OscInitStruct.PLL.PLLN = 336;
      RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
      RCC_OscInitStruct.PLL.PLLQ = 7;

      osc_status = HAL_RCC_OscConfig(&RCC_OscInitStruct);
      g_clk_diag_osc_status = (uint32_t)osc_status;
      g_clk_diag_hse_ready = ((RCC->CR & RCC_CR_HSERDY) != 0U) ? 1U : 0U;
      g_clk_diag_pll_ready = ((RCC->CR & RCC_CR_PLLRDY) != 0U) ? 1U : 0U;

      if (osc_status != HAL_OK)
      {
        g_clk_diag_stage = 0xE1U;
        Error_Handler();
      }

      g_usb_clock_ready = 1U;
    }
  }
  else
  {
    g_clk_diag_hse_mode = 1U;
    g_usb_clock_ready = 1U;
  }

  g_clk_diag_stage = 4U;
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  clk_status = HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
  g_clk_diag_clk_status = (uint32_t)clk_status;
  g_clk_diag_sysclk_src = __HAL_RCC_GET_SYSCLK_SOURCE();

  if (clk_status != HAL_OK)
  {
    g_clk_diag_stage = 0xE2U;
    Error_Handler();
  }

  if ((g_clk_diag_hse_mode == 0U) && (g_clk_diag_fallback_used == 0U))
  {
    g_usb_clock_ready = 0U;
  }

  SystemCoreClockUpdate();
  g_clk_diag_stage = 5U;
}
/* USER CODE BEGIN 4 */
#if ((APP_EARLY_SENSOR_INIT_ENABLE != 0U) && (APP_AS5048_ISR_DIAG_ENABLE != 0U))
static void App_StartAs5048DiagTimer(void)
{
  uint32_t tim_clk_hz;
  uint32_t pclk2_hz;
  uint32_t counter_clk_hz = 1000000U;
  uint32_t prescaler;
  uint32_t period;

  pclk2_hz = HAL_RCC_GetPCLK2Freq();
  tim_clk_hz = pclk2_hz;
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_HCLK_DIV1)
  {
    tim_clk_hz = pclk2_hz * 2U;
  }

  if ((APP_AS5048_ISR_DIAG_FREQ_HZ == 0U) ||
      (tim_clk_hz < counter_clk_hz) ||
      (counter_clk_hz < APP_AS5048_ISR_DIAG_FREQ_HZ))
  {
    g_as5048_isr_timer_start_fail_cnt++;
    return;
  }

  prescaler = (tim_clk_hz / counter_clk_hz) - 1U;
  period = (counter_clk_hz / APP_AS5048_ISR_DIAG_FREQ_HZ) - 1U;

  __HAL_TIM_DISABLE(&htim11);
  __HAL_TIM_SET_PRESCALER(&htim11, prescaler);
  __HAL_TIM_SET_AUTORELOAD(&htim11, period);
  __HAL_TIM_SET_COUNTER(&htim11, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);

  if (HAL_TIM_Base_Start_IT(&htim11) == HAL_OK)
  {
    g_as5048_isr_timer_started = 1U;
  }
  else
  {
    g_as5048_isr_timer_start_fail_cnt++;
  }
}
#endif
// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // 早期逐字节串口接收方案
//{
// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // 旧版 DMA 接收回调保留作对照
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
//      if (USART1_RX_BUF[0] == 0x0F && USART1_RX_BUF[7] == 0xAA && USART1_RX_STA == 8) // 旧版固定 8 字节命令帧判定
//			{
//          if (USART1_RX_BUF[0] == 0x0F && USART1_RX_BUF[7] == 0xAA && USART1_RX_STA == 8) // 命中完整命令帧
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

// 旧版 v2 协议串口接收实现
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
// 旧版 v2/0602 兼容接收逻辑
//		if(0x0F==rcv_buf[0]&&0xAA==rcv_buf[7]){
//			DATARELOAD(rcv_buf);
//			if(rcv_err>0) rcv_err --;
//		}
//		for(int i=0;i<8;i++){
//			rcv_buf[i]=0;
//		}
//	}
//}

// 0602 版本切换到 DMA + 空闲中断接收
void Rcv_IdleCallback(void){
// 0602 版本 DMA + IDLE 收包入口
	uint8_t i;
	HAL_StatusTypeDef restart_st;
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
    // 清除奇偶校验错误标志
    if (USARTx->SR & USART_SR_PE) {
    // 只需通过读 SR/DR 的流程清标志
    }
    // 清除帧错误标志
    if (USARTx->SR & USART_SR_FE) {
    // 等待后续读寄存器完成清除
    }
    // 清除噪声错误标志
    if (USARTx->SR & USART_SR_NE) {
    // 维持接收器工作状态
    }
    // 清除溢出错误标志
    if (USARTx->SR & USART_SR_ORE) {
    // 避免 DMA 接收被异常打断
    }
    // 重新打开 USART 外设
    USARTx->CR1 |= USART_CR1_UE;
    // 打开 USART 错误中断
    USARTx->CR3 |= USART_CR3_EIE;
    // 重新使能接收相关中断
    USARTx->CR3 |= USART_CR3_RXFTIE;
    // 重新拉起 DMA 接收缓冲区
		HAL_UART_Receive_DMA(&huart1,rcv_buf,sizeof(rcv_buf));
}
        // 至此 DMA 接收链路恢复完成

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
#if (APP_AS5048_ISR_DIAG_ENABLE != 0U)
  if (htim->Instance == TIM11)
  {
    /* Diagnostic path: high-rate direct sensor read in ISR. */
#if (APP_AS5048_SPI1_ENABLE != 0U)
    AS5048_getREGValue(1);
    g_as5048_isr_spi1_read_cnt++;
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
    AS5048_getREGValue(2);
    g_as5048_isr_spi2_read_cnt++;
#endif
    g_as5048_isr_10k_cnt++;
    return;
  }
#endif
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


