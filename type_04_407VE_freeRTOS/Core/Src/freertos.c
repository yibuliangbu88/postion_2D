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
#include <stdio.h>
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
/* Synthetic pose increment steps used by POSE_TEST mode.
   Unit mapping follows telemetry packing:
   x/y are in cm, yaw is in centi-degree. */
#define MESSAGE_TASK_POSE_TEST_X_STEP_CM      (5)
#define MESSAGE_TASK_POSE_TEST_Y_STEP_CM      (3)
#define MESSAGE_TASK_POSE_TEST_YAW_STEP_CDEG  (50)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* Debug heartbeat counters for message task liveness observation.
   用于观察message任务存活状�?�的心跳计数器�??*/
volatile uint32_t g_message_task_heartbeat = 0U;
volatile uint32_t g_message_task_last_tick = 0U;
volatile uint32_t g_message_task_create_ok = 0U;
volatile uint32_t g_message_task_entry_cnt = 0U;
volatile uint32_t g_message_task_init_done = 0U;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* IMU task object.
   IMU任务对象�?*/
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMU_Task",
  .stack_size = 1024,
  .priority = (osPriority_t)osPriorityRealtime,
};

/* Message task object.
   消息任务对象�?*/
osThreadId_t Mesage_TaskHandle;
const osThreadAttr_t Mesage_Task_attributes = {
  .name = "Mesage_Task",
  /* Message task calls protocol parser + snprintf + HAL TX paths.
     Keep enough stack headroom to avoid overflow in long command handling. */
  .stack_size = 2048,
  .priority = (osPriority_t)osPriorityHigh,
};

/* Encoder task object.
   编码器任务对象�??*/
osThreadId_t ENCODETaskHandle;
const osThreadAttr_t ENCODETask_attributes = {
  .name = "ENCODE_Task",
  .stack_size = 512,
  .priority = (osPriority_t)osPriorityHigh,
};

/* LiDAR(ToF) task object.
   LiDAR(ToF)任务对象�?*/
osThreadId_t LIDARTaskHandle;
const osThreadAttr_t LIDARTask_attributes = {
  .name = "LIDAR_Task",
  .stack_size = 512,
  .priority = (osPriority_t)osPriorityLow,
};

/* Fusion task object.
   融合任务对象�?*/
osThreadId_t FUSIONTaskHandle;
const osThreadAttr_t FUSIONTask_attributes = {
  .name = "FUSION_Task",
  .stack_size = 1024,
  .priority = (osPriority_t)osPriorityRealtime,
};

/* Task entry prototypes.
   任务入口函数声明�?*/
void imu_Task(void *argument);
void message_Task(void *argument);
void encode_Task(void *argument);
void lidar_Task(void *argument);
void fusion_Task(void *argument);

/* UART DMA idle-frame handler implemented in main.c.
   main.c中的UART DMA空闲帧处理函数�??*/
extern int Rcv_DealData(void);
extern void Uart1_RxStart(void);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Step 2/6: create IMU task (500Hz) for attitude/slip data.
     �?步：创建IMU任务�?00Hz），输出姿�?�与打滑信息�?*/
  IMUTaskHandle = osThreadNew(imu_Task, NULL, &IMUTask_attributes);

  /* Step 3/6: create message task for mode/config/periodic send.
     �?步：创建消息任务，处理模式切�?配置/周期发�?��??*/
  Mesage_TaskHandle = osThreadNew(message_Task, NULL, &Mesage_Task_attributes);
  g_message_task_create_ok = (Mesage_TaskHandle != NULL) ? 1U : 0U;

  /* Step 4/6: create encoder task (500Hz) for odometry increments.
     �?步：创建编码器任务（500Hz），输出里程增量�?*/
  ENCODETaskHandle = osThreadNew(encode_Task, NULL, &ENCODETask_attributes);

  /* Step 5/6: create LiDAR(ToF) task (500Hz) for ground distance.
     �?步：创建LiDAR(ToF)任务�?00Hz），输出地距信息�?*/
  #if (APP_LIDAR_TASK_ENABLE != 0U)
  LIDARTaskHandle = osThreadNew(lidar_Task, NULL, &LIDARTask_attributes);
#else
  LIDARTaskHandle = NULL;
#endif

  /* Step 6/6: create fusion task (500Hz) to combine IMU/encoder/ToF.
     �?步：创建融合任务�?00Hz），融合IMU/编码�?ToF数据�?*/
  FUSIONTaskHandle = osThreadNew(fusion_Task, NULL, &FUSIONTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  uint32_t last_hb = g_message_task_heartbeat;
  uint32_t stagnant_ticks = 0U;

  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Fallback watchdog state for message-task heartbeat.
     message task heartbeat fallback state variables. */

  /* Step 2: keep task alive with minimal CPU usage.
     �?步：保持任务存活并降低CPU占用�?*/
  for (;;)
  {
    /*
     * Fallback service window:
     * if message task heartbeat is not moving for a while,
     * do one lightweight UART parse + message process here.
     * 兜底机制：若message任务心跳长时间不变化�?     * 则在defaultTask中执行一次轻量级串口解析与消息处理�??     */
    if (g_message_task_heartbeat == last_hb)
    {
      stagnant_ticks++;
    }
    else
    {
      last_hb = g_message_task_heartbeat;
      stagnant_ticks = 0U;
    }

    if (stagnant_ticks >= 100U)
    {
      (void)Rcv_DealData();
      MessageApp_Process();
      stagnant_ticks = 0U;
    }

    /* Delay one tick to avoid busy loop.
       延时1个tick，避免空转�??*/
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void imu_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     �?步：当前任务不使用入参�??*/
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     �?步：初始化周期调度锚点tick�?*/
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize IMU app in task context.
     �?步：在任务上下文初始化IMU应用层�??*/
  IMU_App_Init();

  /* Step 4: run at fixed 500Hz.
     �?步：以固�?00Hz运行�?*/
  for (;;)
  {
    /* 4.1 Execute one IMU processing step.
       4.1 执行�?次IMU处理�?*/
    IMU_App_TaskStep();

    /* 4.2 Move target wake tick by one task period.
       4.2 将目标唤醒tick推进�?个周期�??*/
    next_wake_tick += IMU_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick for deterministic rate.
       4.3 睡眠到目标tick，保证固定频率�??*/
    (void)osDelayUntil(next_wake_tick);
  }
}

void message_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     �?步：当前任务不使用入参�??*/
  (void)argument;

  /* Step 2: define runtime variables for periodic communication.
     �?步：定义周期通信相关运行变量�?*/
  uint32_t send_time_ms;
  uint32_t last_send_tick = 0U;
  uint8_t fusion_payload[8] = {0U};
  fusion_app_state_t fusion_state;
  int32_t pose_test_x_cm = 0;
  int32_t pose_test_y_cm = 0;
  int32_t pose_test_yaw_cdeg = 0;

  /* Step 3: initialize message app (queue + boot config + peripheral mode).
     �?步：初始化消息应用（队列+上电配置+外设模式）�??*/
  g_message_task_entry_cnt++;
  MessageApp_Init();
  /* Start UART RX after scheduler start to avoid IRQ storm at boot. */
  Uart1_RxStart();
  g_message_task_init_done = 1U;

  /* Step 4: read persisted SEND_TIME effective in this boot.
     �?步：读取本次上电生效的SEND_TIME�?*/
  send_time_ms = MessageApp_GetSendTimeMs();

  /* Step 5: protect against invalid SEND_TIME value.
     �?步：对非法SEND_TIME进行保护回�??�?*/
  if ((send_time_ms < MESSAGE_APP_SEND_TIME_MIN_MS) ||
      (send_time_ms > MESSAGE_APP_SEND_TIME_MAX_MS))
  {
    send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  }

  /* Step 6: main service loop.
     �?步：消息任务主循环�??*/
  for (;;)
  {
    g_message_task_heartbeat++;
    g_message_task_last_tick = osKernelGetTickCount();

    /* 6.1 Read current kernel tick.
       6.1 读取当前内核tick�?*/
    uint32_t now_tick = osKernelGetTickCount();

    /* 6.2 Poll UART DMA idle-frame parser in thread context.
       6.2 在线程上下文轮询UART DMA空闲帧解析�??*/
    (void)Rcv_DealData();

    /* 6.3 Process pending mode/config requests.
       6.3 处理挂起的模�?配置请求�?*/
    MessageApp_Process();

    /* 6.4 Send periodic fusion data frame when period elapsed.
       6.4 到达发�?�周期后，发送心�?数据帧�??*/
    if ((now_tick - last_send_tick) >= send_time_ms)
    {
      /* 6.4.1 Build one fused telemetry payload (X/Y/yaw/slip/state).
         6.4.1 CAN测试计数字节自增�?*/
      if (MessageApp_GetTxEnable() != 0U)
      {
        int32_t x_cm;
        int32_t y_cm;
        int32_t yaw_cdeg;
        int32_t x_mm;
        int32_t y_mm;
        int32_t yaw_mrad;
        int32_t yaw_abs_mrad;
        int32_t yaw_rad_i;
        int32_t yaw_rad_f;
        char yaw_sign;
        uint8_t uart1_force_tx;
        uint8_t pose_test_enable;
        message_comm_mode_t active_mode;
        char fusion_text[96];
        int32_t fusion_text_len;

      /* 6.4.2 Read current fusion snapshot from fusion module.
         6.4.2 使用协议固定ID发�?�CAN帧�??*/
        Fusion_App_GetState(&fusion_state);

        x_mm = (int32_t)(fusion_state.pos_world_x_mm);
        y_mm = (int32_t)(fusion_state.pos_world_y_mm);
        yaw_cdeg = (int32_t)(fusion_state.yaw_deg * 100.0f);
        yaw_mrad = (int32_t)(fusion_state.yaw_deg * 17.45329252f);

        x_cm = x_mm / 10;
        y_cm = y_mm / 10;

        if (x_cm > 32767)
        {
          x_cm = 32767;
        }
        else if (x_cm < -32768)
        {
          x_cm = -32768;
        }

        if (y_cm > 32767)
        {
          y_cm = 32767;
        }
        else if (y_cm < -32768)
        {
          y_cm = -32768;
        }

        if (yaw_cdeg > 32767)
        {
          yaw_cdeg = 32767;
        }
        else if (yaw_cdeg < -32768)
        {
          yaw_cdeg = -32768;
        }

        pose_test_enable = MessageApp_GetPoseTestEnable();
        if (pose_test_enable != 0U)
        {
          /* Test mode: generate deterministic incremental X/Y/Yaw values. */
          pose_test_x_cm += MESSAGE_TASK_POSE_TEST_X_STEP_CM;
          pose_test_y_cm += MESSAGE_TASK_POSE_TEST_Y_STEP_CM;
          pose_test_yaw_cdeg += MESSAGE_TASK_POSE_TEST_YAW_STEP_CDEG;

          if (pose_test_x_cm > 32767)
          {
            pose_test_x_cm = -32768;
          }
          if (pose_test_y_cm > 32767)
          {
            pose_test_y_cm = -32768;
          }
          if (pose_test_yaw_cdeg > 32767)
          {
            pose_test_yaw_cdeg = -32768;
          }

          x_cm = pose_test_x_cm;
          y_cm = pose_test_y_cm;
          yaw_cdeg = pose_test_yaw_cdeg;
          x_mm = x_cm * 10;
          y_mm = y_cm * 10;
          yaw_mrad = (int32_t)(((int64_t)yaw_cdeg * 31416) / 180000);
          fusion_payload[6] = 0U;
          fusion_payload[7] = 0U;
        }
        else
        {
          fusion_payload[6] = fusion_state.slip_flag;
          fusion_payload[7] = (uint8_t)fusion_state.motion_state;
        }

        fusion_payload[0] = (uint8_t)((uint16_t)x_cm & 0xFFU);
        fusion_payload[1] = (uint8_t)(((uint16_t)x_cm >> 8) & 0xFFU);
        fusion_payload[2] = (uint8_t)((uint16_t)y_cm & 0xFFU);
        fusion_payload[3] = (uint8_t)(((uint16_t)y_cm >> 8) & 0xFFU);
        fusion_payload[4] = (uint8_t)((uint16_t)yaw_cdeg & 0xFFU);
        fusion_payload[5] = (uint8_t)(((uint16_t)yaw_cdeg >> 8) & 0xFFU);

        yaw_abs_mrad = (yaw_mrad < 0) ? (-yaw_mrad) : yaw_mrad;
        yaw_sign = (yaw_mrad < 0) ? '-' : '+';
        yaw_rad_i = yaw_abs_mrad / 1000;
        yaw_rad_f = yaw_abs_mrad % 1000;

        fusion_text_len = snprintf(fusion_text,
                                   sizeof(fusion_text),
                                   "X_MM=%ld,Y_MM=%ld,YAW_RAD=%c%ld.%03ld,SLIP=%u,STATE=%u\r\n",
                                   (long)x_mm,
                                   (long)y_mm,
                                   yaw_sign,
                                   (long)yaw_rad_i,
                                   (long)yaw_rad_f,
                                   (unsigned int)fusion_payload[6],
                                   (unsigned int)fusion_payload[7]);
        if (fusion_text_len < 0)
        {
          fusion_text_len = 0;
        }
        else if (fusion_text_len > (int32_t)(sizeof(fusion_text) - 1U))
        {
          fusion_text_len = (int32_t)(sizeof(fusion_text) - 1U);
        }

        active_mode = MessageApp_GetActiveMode();

      /* 6.4.3 Send CAN as binary payload, UART as numeric text.
         6.4.3 CAN keeps binary payload; UART sends readable numbers. */
      /* 6.4.4 USB channel is resident and sends numeric text telemetry.
         6.4.4 USB always sends readable numbers for easy debugging. */
        if (active_mode == MESSAGE_COMM_CAN)
        {
          (void)MessageApp_SendCurrentFrame(MESSAGE_APP_CAN_DATA_STDID,
                                            fusion_payload,
                                            sizeof(fusion_payload),
                                            5U);
        }
        else
        {
          (void)MessageApp_SendCurrentFrame(0U,
                                            (const uint8_t *)fusion_text,
                                            (uint16_t)fusion_text_len,
                                            5U);
        }

        (void)MessageApp_SendFrame(MESSAGE_COMM_USB,
                                   0U,
                                   (const uint8_t *)fusion_text,
                                   (uint16_t)fusion_text_len,
                                   5U);

        uart1_force_tx = MessageApp_GetUart1AlwaysTxEnable();
        if ((uart1_force_tx != 0U) &&
            (active_mode != MESSAGE_COMM_UART))
        {
          (void)MessageApp_SendFrame(MESSAGE_COMM_UART,
                                     0U,
                                     (const uint8_t *)fusion_text,
                                     (uint16_t)fusion_text_len,
                                     5U);
        }
      }

      /* 6.4.6 Update timestamp of latest transmission.
         6.4.6 更新�?新发送时间戳�?*/
      last_send_tick = now_tick;
    }

    /* 6.5 Short delay to release CPU.
       6.5 短延时释放CPU�?*/
    osDelay(1);
  }
}

void encode_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     �?步：当前任务不使用入参�??*/
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     �?步：初始化周期调度锚点tick�?*/
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize encoder app.
     �?步：初始化编码器应用层�??*/
  Encode_App_Init();

  /* Step 4: run encoder update at fixed 500Hz.
     �?步：以固�?00Hz运行编码器更新�??*/
  for (;;)
  {
    /* 4.1 Execute one encoder update step.
       4.1 执行�?次编码器更新�?*/
    Encode_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 将目标唤醒tick推进�?个周期�??*/
    next_wake_tick += ENCODE_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 睡眠到目标tick�?*/
    (void)osDelayUntil(next_wake_tick);
  }
}

void lidar_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     �?步：当前任务不使用入参�??*/
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     �?步：初始化周期调度锚点tick�?*/
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize LiDAR/ToF app.
     �?步：初始化LiDAR/ToF应用层�??*/
  Lidar_App_Init();

  /* Step 4: run ground-distance acquisition at fixed 500Hz.
     �?步：以固�?00Hz采集地距�?*/
  for (;;)
  {
    /* 4.1 Execute one ToF measurement/update step.
       4.1 执行�?次ToF测距/状�?�更新�??*/
    Lidar_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 将目标唤醒tick推进�?个周期�??*/
    next_wake_tick += LIDAR_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 睡眠到目标tick�?*/
    (void)osDelayUntil(next_wake_tick);
  }
}

void fusion_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     �?步：当前任务不使用入参�??*/
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     �?步：初始化周期调度锚点tick�?*/
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize fusion app.
     �?步：初始化融合应用层�?*/
  Fusion_App_Init();

  /* Step 4: run multi-sensor fusion at fixed 500Hz.
     �?步：以固�?00Hz执行多传感器融合�?*/
  for (;;)
  {
    /* 4.1 Execute one fusion cycle (IMU + encoder + ToF).
       4.1 执行�?次融合周期（IMU + 编码�?+ ToF）�??*/
    Fusion_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 将目标唤醒tick推进�?个周期�??*/
    next_wake_tick += FUSION_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 睡眠到目标tick�?*/
    (void)osDelayUntil(next_wake_tick);
  }
}
/* USER CODE END Application */

