/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include <string.h>

#include "portable.h"
#include "can.h"
#include "message_app.h"
#include "IMU_app.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "fusion_app.h"
#include "app_build_config.h"

void App_RtosRunTimeStatsInit(void);
uint32_t App_RtosGetRunTimeCounterValue(void);

/* USER CODE END Includes */

/* USER CODE BEGIN Variables */
osThreadId_t IMUTaskHandle;
osThreadId_t Mesage_TaskHandle;
osThreadId_t ENCODETaskHandle;
osThreadId_t LIDARTaskHandle;
osThreadId_t FUSIONTaskHandle;
volatile uint8_t g_default_task_create_ok = 0U;
volatile uint8_t g_imu_task_create_ok = 0U;
volatile uint8_t g_encode_task_create_ok = 0U;
volatile uint8_t g_fusion_task_create_ok = 0U;
volatile uint32_t g_freertos_heap_free_after_create = 0U;
static volatile uint32_t g_rtos_idle_runtime_accum = 0U;
static uint32_t g_rtos_idle_enter_cycle = 0U;
static uint8_t g_rtos_current_task_is_idle = 0U;
/* USER CODE END Variables */

osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 1024,
  .priority = (osPriority_t)osPriorityNormal,
};

/* USER CODE BEGIN FunctionPrototypes */
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMU_Task",
  .stack_size = 3072,
  .priority = (osPriority_t)osPriorityRealtime,
};

const osThreadAttr_t Mesage_Task_attributes = {
  .name = "Mesage_Task",
  .stack_size = 4096,
  .priority = (osPriority_t)osPriorityHigh,
};

const osThreadAttr_t ENCODETask_attributes = {
  .name = "ENCODE_Task",
  .stack_size = 1536,
  .priority = (osPriority_t)osPriorityHigh,
};

const osThreadAttr_t LIDARTask_attributes = {
  .name = "LIDAR_Task",
  .stack_size = 2048,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

const osThreadAttr_t FUSIONTask_attributes = {
  .name = "FUSION_Task",
  .stack_size = 3072,
  .priority = (osPriority_t)osPriorityRealtime,
};

/* USER CODE END FunctionPrototypes */

void MX_FREERTOS_Init(void);

void MX_FREERTOS_Init(void)
{
  defaultTaskHandle = osThreadNew(MessageApp_DefaultTask, NULL, &defaultTask_attributes);
  g_default_task_create_ok = (defaultTaskHandle != NULL) ? 1U : 0U;

  /* USER CODE BEGIN RTOS_THREADS */
#if (APP_IMU_TASK_ENABLE != 0U)
  IMUTaskHandle = osThreadNew(IMU_App_Task, NULL, &IMUTask_attributes);
  g_imu_task_create_ok = (IMUTaskHandle != NULL) ? 1U : 0U;
#else
  IMUTaskHandle = NULL;
  g_imu_task_create_ok = 0U;
  IMU_App_Init();
#endif

  Mesage_TaskHandle = osThreadNew(MessageApp_Task, NULL, &Mesage_Task_attributes);
  g_message_task_create_ok = (Mesage_TaskHandle != NULL) ? 1U : 0U;

  ENCODETaskHandle = osThreadNew(Encode_App_Task, NULL, &ENCODETask_attributes);
  g_encode_task_create_ok = (ENCODETaskHandle != NULL) ? 1U : 0U;

#if (APP_LIDAR_TASK_ENABLE != 0U)
  LIDARTaskHandle = osThreadNew(Lidar_App_Task, NULL, &LIDARTask_attributes);
  g_lidar_task_create_ok = (LIDARTaskHandle != NULL) ? 1U : 0U;
#else
  LIDARTaskHandle = NULL;
#endif

  FUSIONTaskHandle = osThreadNew(Fusion_App_Task, NULL, &FUSIONTask_attributes);
  g_fusion_task_create_ok = (FUSIONTaskHandle != NULL) ? 1U : 0U;
  g_freertos_heap_free_after_create = (uint32_t)xPortGetFreeHeapSize();
  /* USER CODE END RTOS_THREADS */
}

/* USER CODE BEGIN Application */

void App_RtosRunTimeStatsInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(DWT_LAR)
  DWT->LAR = 0xC5ACCE55U;
#endif
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  g_rtos_idle_runtime_accum = 0U;
  g_rtos_idle_enter_cycle = 0U;
  g_rtos_current_task_is_idle = 0U;
}

uint32_t App_RtosGetRunTimeCounterValue(void)
{
  return DWT->CYCCNT;
}

uint32_t ulTaskGetIdleRunTimeCounter(void)
{
  uint32_t idle_runtime = g_rtos_idle_runtime_accum;

  if (g_rtos_current_task_is_idle != 0U)
  {
    idle_runtime += DWT->CYCCNT - g_rtos_idle_enter_cycle;
  }

  return idle_runtime;
}

void App_RtosTraceTaskSwitchedIn(void)
{
  TaskHandle_t current_task = xTaskGetCurrentTaskHandle();

  if ((current_task != NULL) && (current_task == xTaskGetIdleTaskHandle()))
  {
    g_rtos_current_task_is_idle = 1U;
    g_rtos_idle_enter_cycle = DWT->CYCCNT;
  }
  else
  {
    g_rtos_current_task_is_idle = 0U;
  }
}

void App_RtosTraceTaskSwitchedOut(void)
{
  if (g_rtos_current_task_is_idle != 0U)
  {
    g_rtos_idle_runtime_accum += DWT->CYCCNT - g_rtos_idle_enter_cycle;
    g_rtos_current_task_is_idle = 0U;
  }
}
/* USER CODE END Application */

void vApplicationMallocFailedHook(void)
{
  g_rtos_malloc_fail_cnt++;
  g_rtos_heap_free_bytes = (uint32_t)xPortGetFreeHeapSize();
  g_rtos_heap_min_ever_free_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)pcTaskName;
  g_rtos_stack_overflow_cnt++;
  g_rtos_stack_overflow_task = (uint32_t)xTask;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
