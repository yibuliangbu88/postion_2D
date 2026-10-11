#include "debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board_native.h"
#include "mag_encoder.h"
#include "IMU_app.h"
#include "encode_app.h"
#include "fusion_app.h"
#include "lidar_app.h"
#include "message_app.h"
#include "led_status.h"
#include <stdio.h>

volatile uint32_t g_app_create_tasks_enter = 0U;
volatile uint32_t g_app_create_tasks_exit = 0U;
volatile int32_t g_task_create_ret_imu = 0;
volatile int32_t g_task_create_ret_encode = 0;
volatile int32_t g_task_create_ret_fusion = 0;
volatile int32_t g_task_create_ret_message = 0;
volatile int32_t g_task_create_ret_background = 0;
volatile uint32_t g_background_task_entry_cnt = 0U;
volatile uint32_t g_background_task_loop_cnt = 0U;
volatile uint32_t g_reset_flag_pinrst = 0U;
volatile uint32_t g_reset_flag_porrst = 0U;
volatile uint32_t g_reset_flag_sftrst = 0U;
volatile uint32_t g_reset_flag_iwdgrst = 0U;
volatile uint32_t g_reset_flag_wwdgrst = 0U;
volatile uint32_t g_reset_flag_lpwrst = 0U;
volatile uint32_t g_flash_obr_raw = 0U;
volatile uint32_t g_flash_ram_code_mode = 0U;
TaskHandle_t g_task_handle_imu = NULL;
TaskHandle_t g_task_handle_encode = NULL;
TaskHandle_t g_task_handle_fusion = NULL;
TaskHandle_t g_task_handle_message = NULL;
TaskHandle_t g_task_handle_background = NULL;
TaskHandle_t g_task_handle_led = NULL;

static void App_BackgroundTask(void *argument)
{
  (void)argument;
  g_background_task_entry_cnt++;
  for (;;)
  {
    g_background_task_loop_cnt++;
    vTaskDelay(pdMS_TO_TICKS(1000U));
  }
}

static void App_CreateTasks(void)
{
  BaseType_t ret;

  g_app_create_tasks_enter++;

  ret = xTaskCreate(MessageApp_Task, "message", 2560U, NULL, 3U, &g_task_handle_message);
  g_task_create_ret_message = (int32_t)ret;
  if (ret == pdPASS)
  {
    g_message_task_create_ok = 1U;
  }
  else
  {
    Hardware_Uart1RawWrite("TASK FAIL message\r\n");
  }

  ret = xTaskCreate(IMU_App_Task, "imu", 768U, NULL, 3U, &g_task_handle_imu);
  g_task_create_ret_imu = (int32_t)ret;
  if (ret != pdPASS)
  {
    Hardware_Uart1RawWrite("TASK FAIL imu\r\n");
  }

  ret = xTaskCreate(Fusion_App_Task, "fusion", 768U, NULL, 3U, &g_task_handle_fusion);
  g_task_create_ret_fusion = (int32_t)ret;
  if (ret != pdPASS)
  {
    Hardware_Uart1RawWrite("TASK FAIL fusion\r\n");
  }

  ret = xTaskCreate(Encode_App_Task, "encode", 768U, NULL, 3U, &g_task_handle_encode);
  g_task_create_ret_encode = (int32_t)ret;
  if (ret != pdPASS)
  {
    Hardware_Uart1RawWrite("TASK FAIL encode\r\n");
  }

  ret = xTaskCreate(App_BackgroundTask, "background", 256U, NULL, 1U, &g_task_handle_background);
  g_task_create_ret_background = (int32_t)ret;
  if (ret != pdPASS)
  {
    Hardware_Uart1RawWrite("TASK FAIL background\r\n");
  }

  ret = xTaskCreate(LedStatus_Task, "led", 256U, NULL, 1U, &g_task_handle_led);
  if (ret != pdPASS)
  {
    Hardware_Uart1RawWrite("TASK FAIL led\r\n");
  }

  g_app_create_tasks_exit++;
}

int main(void)
{
  char reset_text[96];
  char memory_text[64];

  SystemCoreClockUpdate();
  Delay_Init();
  USART_Printf_Init(115200U);

  g_reset_flag_pinrst = (RCC_GetFlagStatus(RCC_FLAG_PINRST) != RESET) ? 1U : 0U;
  g_reset_flag_porrst = (RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET) ? 1U : 0U;
  g_reset_flag_sftrst = (RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET) ? 1U : 0U;
  g_reset_flag_iwdgrst = (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) ? 1U : 0U;
  g_reset_flag_wwdgrst = (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) ? 1U : 0U;
  g_reset_flag_lpwrst = (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) ? 1U : 0U;
  g_flash_obr_raw = FLASH->OBR;
  g_flash_ram_code_mode = (g_flash_obr_raw & FLASH_OBR_RAM_CODE_MOD) >> 8U;

  Board_GpioInit();
  LedStatus_Init();
  Board_Spi1Init();
  Board_Spi2Init();
  Board_Usart1Init();
  Board_Usart2Init();
  snprintf(reset_text,
           sizeof(reset_text),
           "RST PIN=%lu POR=%lu SFT=%lu IWDG=%lu WWDG=%lu LPW=%lu\r\n",
           (unsigned long)g_reset_flag_pinrst,
           (unsigned long)g_reset_flag_porrst,
           (unsigned long)g_reset_flag_sftrst,
           (unsigned long)g_reset_flag_iwdgrst,
           (unsigned long)g_reset_flag_wwdgrst,
           (unsigned long)g_reset_flag_lpwrst);
  Hardware_Uart1RawWrite(reset_text);
  snprintf(memory_text,
           sizeof(memory_text),
           "MEM OBR=0x%08lX MODE=%lu LINK=256K/64K\r\n",
           (unsigned long)g_flash_obr_raw,
           (unsigned long)g_flash_ram_code_mode);
  Hardware_Uart1RawWrite(memory_text);
  RCC_ClearFlag();
  Hardware_Uart1RawWrite("USART1 BOOT A\r\n");

  MagEncoder_Init(1, SPI1, GPIOA, GPIO_Pin_4);
  MagEncoder_Init(2, SPI2, GPIOB, GPIO_Pin_12);
  Hardware_Uart1RawWrite("USART1 BOOT B\r\n");

  IMU_App_Init();
  Encode_App_Init();
  Fusion_App_Init();
  Lidar_App_Init();
  Hardware_Uart1RawWrite("USART1 BOOT C\r\n");

  printf("CH32V307 FreeRTOS odometry start, clk=%lu\r\n",
         (unsigned long)SystemCoreClock);

  App_CreateTasks();
  LedStatus_Start();
  vTaskStartScheduler();

  while (1)
  {
    
  }
}

void vApplicationMallocFailedHook(void)
{
  g_rtos_malloc_fail_cnt++;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  g_rtos_stack_overflow_cnt++;
  g_rtos_stack_overflow_task = (uint32_t)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

