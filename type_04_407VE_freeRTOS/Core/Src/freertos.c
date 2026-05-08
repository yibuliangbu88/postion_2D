/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "portable.h"
#include "message_app.h"
#include "IMU_app.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "fusion_app.h"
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
/* USER CODE BEGIN Variables */
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMU_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityRealtime,
};

osThreadId_t Mesage_TaskHandle;
const osThreadAttr_t Mesage_Task_attributes = {
  .name = "Mesage_Task",
  .stack_size = 8192,
  .priority = (osPriority_t)osPriorityHigh,
};

osThreadId_t ENCODETaskHandle;
const osThreadAttr_t ENCODETask_attributes = {
  .name = "ENCODE_Task",
  .stack_size = 2048,
  .priority = (osPriority_t)osPriorityHigh,
};

osThreadId_t LIDARTaskHandle;
const osThreadAttr_t LIDARTask_attributes = {
  .name = "LIDAR_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

osThreadId_t FUSIONTaskHandle;
const osThreadAttr_t FUSIONTask_attributes = {
  .name = "FUSION_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityRealtime,
};
void App_RtosRunTimeStatsInit(void);
uint32_t App_RtosGetRunTimeCounterValue(void);
/* USER CODE END FunctionPrototypes */

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  defaultTaskHandle = osThreadNew(MessageApp_DefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  IMUTaskHandle = osThreadNew(IMU_App_Task, NULL, &IMUTask_attributes);

  Mesage_TaskHandle = osThreadNew(MessageApp_Task, NULL, &Mesage_Task_attributes);
  g_message_task_create_ok = (Mesage_TaskHandle != NULL) ? 1U : 0U;

  ENCODETaskHandle = osThreadNew(Encode_App_Task, NULL, &ENCODETask_attributes);

#if (APP_LIDAR_TASK_ENABLE != 0U)
  LIDARTaskHandle = osThreadNew(Lidar_App_Task, NULL, &LIDARTask_attributes);
  g_lidar_task_create_ok = (LIDARTaskHandle != NULL) ? 1U : 0U;
#else
  LIDARTaskHandle = NULL;
#endif

  FUSIONTaskHandle = osThreadNew(Fusion_App_Task, NULL, &FUSIONTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */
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
}

uint32_t App_RtosGetRunTimeCounterValue(void)
{
  return DWT->CYCCNT;
}
/* USER CODE END Application */

void vApplicationMallocFailedHook(void)
{
  g_rtos_malloc_fail_cnt++;
  g_rtos_heap_free_bytes = (uint32_t)xPortGetFreeHeapSize();
  g_rtos_heap_min_ever_free_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
  taskDISABLE_INTERRUPTS();
  for(;;)
  {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)pcTaskName;
  g_rtos_stack_overflow_cnt++;
  g_rtos_stack_overflow_task = (uint32_t)xTask;
  taskDISABLE_INTERRUPTS();
  for(;;)
  {
  }
}
