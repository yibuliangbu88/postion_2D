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
#include <string.h>
#include "message_app.h"
#include "IMU_app.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "fusion_app.h"
#include "AS5048.h"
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
   鐢ㄤ簬瑙傚療 message 浠诲姟鏄惁姝ｅ父鍒涘缓銆佽繘鍏ュ拰鎸佺画杩愯銆 */
volatile uint32_t g_message_task_heartbeat = 0U;
volatile uint32_t g_message_task_last_tick = 0U;
volatile uint32_t g_message_task_create_ok = 0U;
volatile uint32_t g_message_task_entry_cnt = 0U;
volatile uint32_t g_message_task_init_done = 0U;
volatile uint32_t g_lidar_task_create_ok = 0U;
volatile uint32_t g_lidar_task_entry_cnt = 0U;
volatile uint32_t g_lidar_task_heartbeat = 0U;
volatile uint32_t g_lidar_task_last_tick = 0U;
volatile uint32_t g_rtos_malloc_fail_cnt = 0U;
volatile uint32_t g_rtos_stack_overflow_cnt = 0U;
volatile uint32_t g_rtos_stack_overflow_task = 0U;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 6144,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* IMU task object.
   IMU 浠诲姟瀵硅薄銆 */
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMU_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityRealtime,
};

/* Message task object.
   娑堟伅浠诲姟瀵硅薄銆 */
osThreadId_t Mesage_TaskHandle;
const osThreadAttr_t Mesage_Task_attributes = {
  .name = "Mesage_Task",
  /* Message task calls protocol parser + snprintf + HAL TX paths.
     Keep enough stack headroom to avoid overflow in long command handling. */
  .stack_size = 8192,
  .priority = (osPriority_t)osPriorityHigh,
};

/* Encoder task object.
   缂栫爜鍣ㄤ换鍔″璞°€ */
osThreadId_t ENCODETaskHandle;
const osThreadAttr_t ENCODETask_attributes = {
  .name = "ENCODE_Task",
  .stack_size = 2048,
  .priority = (osPriority_t)osPriorityHigh,
};

/* LiDAR(ToF) task object.
   LiDAR(ToF) 浠诲姟瀵硅薄銆 */
osThreadId_t LIDARTaskHandle;
const osThreadAttr_t LIDARTask_attributes = {
  .name = "LIDAR_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

/* Fusion task object.
   铻嶅悎浠诲姟瀵硅薄銆 */
osThreadId_t FUSIONTaskHandle;
const osThreadAttr_t FUSIONTask_attributes = {
  .name = "FUSION_Task",
  .stack_size = 6144,
  .priority = (osPriority_t)osPriorityRealtime,
};

/* Task entry prototypes.
   鍚勪换鍔″叆鍙ｅ嚱鏁板０鏄庛€ */
void imu_Task(void *argument);
void message_Task(void *argument);
void encode_Task(void *argument);
void lidar_Task(void *argument);
void fusion_Task(void *argument);

/* UART DMA idle-frame handler implemented in main.c.
   `main.c` 涓疄鐜扮殑 UART DMA 绌洪棽甯у鐞嗗嚱鏁般€ */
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
     绗?2 姝ワ細鍒涘缓 IMU 浠诲姟锛?00Hz 閲囬泦濮挎€佷笌鎵撴粦杈呭姪淇℃伅銆 */
  IMUTaskHandle = osThreadNew(imu_Task, NULL, &IMUTask_attributes);

  /* Step 3/6: create message task for mode/config/periodic send.
     绗?3 姝ワ細鍒涘缓娑堟伅浠诲姟锛岃礋璐ｅ懡浠よВ鏋愩€侀厤缃鐞嗗拰鍛ㄦ湡鍙戦€併€ */
  Mesage_TaskHandle = osThreadNew(message_Task, NULL, &Mesage_Task_attributes);
  g_message_task_create_ok = (Mesage_TaskHandle != NULL) ? 1U : 0U;

  /* Step 4/6: create encoder task (500Hz) for odometry increments.
     绗?4 姝ワ細鍒涘缓缂栫爜鍣ㄤ换鍔★紝500Hz 鏇存柊閲岀▼澧為噺銆 */
  ENCODETaskHandle = osThreadNew(encode_Task, NULL, &ENCODETask_attributes);

  /* Step 5/6: create LiDAR(ToF) task (500Hz) for ground distance.
     绗?5 姝ワ細鍒涘缓 LiDAR/ToF 浠诲姟锛?00Hz 鏇存柊绂诲湴楂樺害銆 */
  #if (APP_LIDAR_TASK_ENABLE != 0U)
  LIDARTaskHandle = osThreadNew(lidar_Task, NULL, &LIDARTask_attributes);
  g_lidar_task_create_ok = (LIDARTaskHandle != NULL) ? 1U : 0U;
#else
  LIDARTaskHandle = NULL;
#endif

  /* Step 6/6: create fusion task (500Hz) to combine IMU/encoder/ToF.
     绗?6 姝ワ細鍒涘缓铻嶅悎浠诲姟锛?00Hz 姹囨€?IMU銆佺紪鐮佸櫒鍜?ToF 鐘舵€併€ */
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
#if (APP_LIDAR_TASK_ENABLE != 0U)
  uint32_t last_lidar_create_retry_tick = 0U;
  uint32_t last_lidar_heartbeat = g_lidar_task_heartbeat;
  uint32_t lidar_stagnant_ticks = 0U;
  osThreadState_t lidar_state;
#endif
  /* USER CODE BEGIN StartDefaultTask */
  /* Fallback watchdog state for message-task heartbeat.
     message task heartbeat fallback state variables. */

  (void)argument;

  for (;;)
  {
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

#if (APP_LIDAR_TASK_ENABLE != 0U)
    if (g_lidar_task_heartbeat == last_lidar_heartbeat)
    {
      if (g_lidar_task_entry_cnt != 0U)
      {
        lidar_stagnant_ticks++;
      }
    }
    else
    {
      last_lidar_heartbeat = g_lidar_task_heartbeat;
      lidar_stagnant_ticks = 0U;
    }

    if (LIDARTaskHandle != NULL)
    {
      lidar_state = osThreadGetState(LIDARTaskHandle);
      if ((lidar_state == osThreadTerminated) ||
          (lidar_state == osThreadInactive) ||
          (lidar_state == osThreadError) ||
          ((g_lidar_task_entry_cnt != 0U) && (lidar_stagnant_ticks >= 200U)))
      {
        LIDARTaskHandle = NULL;
      }
    }

    if ((LIDARTaskHandle == NULL) &&
        ((last_lidar_create_retry_tick == 0U) ||
         ((osKernelGetTickCount() - last_lidar_create_retry_tick) >= 100U)))
    {
      LIDARTaskHandle = osThreadNew(lidar_Task, NULL, &LIDARTask_attributes);
      g_lidar_task_create_ok = (LIDARTaskHandle != NULL) ? 1U : 0U;
      last_lidar_create_retry_tick = osKernelGetTickCount();
      last_lidar_heartbeat = g_lidar_task_heartbeat;
      lidar_stagnant_ticks = 0U;
    }
#endif

    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}
/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void imu_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     褰撳墠璁捐涓嶄娇鐢ㄤ换鍔″叆鍙傘€ */
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     鍒濆鍖栧懆鏈熻皟搴﹂敋鐐?tick銆 */
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize IMU app in task context.
     鍦ㄤ换鍔′笂涓嬫枃涓垵濮嬪寲 IMU 搴旂敤灞傘€ */
  IMU_App_Init();

  /* Step 4: run at fixed 500Hz.
     浠ュ浐瀹?500Hz 鍛ㄦ湡杩愯銆 */
  for (;;)
  {
    /* 4.1 Execute one IMU processing step.
       4.1 鎵ц涓€娆?IMU 鏁版嵁澶勭悊銆 */
    IMU_App_TaskStep();

    /* 4.2 Move target wake tick by one task period.
       4.2 鎺ㄨ繘涓嬩竴娆″敜閱?tick銆 */
    next_wake_tick += IMU_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick for deterministic rate.
       4.3 浼戠湢鍒扮洰鏍?tick锛屼繚璇佸懆鏈熺ǔ瀹氥€ */
    (void)osDelayUntil(next_wake_tick);
  }
}

void message_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     褰撳墠璁捐涓嶄娇鐢ㄤ换鍔″叆鍙傘€ */
  (void)argument;

  /* Step 2: define runtime variables for periodic communication.
     瀹氫箟鍛ㄦ湡閫氫俊鎵€闇€鐨勮繍琛屾椂鍙橀噺銆 */
  uint32_t send_time_ms;
  uint32_t last_send_tick = 0U;
  uint32_t telemetry_enable_tick = 0U;
  uint8_t telemetry_started = 0U;
  uint8_t fusion_payload[8] = {0U};
  fusion_app_state_t fusion_state;
  encode_app_state_t encode_state;
  lidar_app_state_t lidar_state;
  imu_app_state_t imu_state;
  int32_t pose_test_x_cm = 0;
  int32_t pose_test_y_cm = 0;
  int32_t pose_test_yaw_cdeg = 0;

  /* Step 3: initialize message app (queue + boot config + peripheral mode).
     鍒濆鍖栨秷鎭簲鐢ㄣ€佽姹傞槦鍒楀拰鍚姩閰嶇疆銆 */
  g_message_task_entry_cnt++;
  MessageApp_Init();
  /* Start UART RX after scheduler start to avoid IRQ storm at boot. */
  Uart1_RxStart();
  g_message_task_init_done = 1U;

  /* Step 4: read persisted SEND_TIME effective in this boot.
     璇诲彇鏈涓婄數鐢熸晥鐨?SEND_TIME銆 */
  send_time_ms = MessageApp_GetSendTimeMs();

  /* Step 5: protect against invalid SEND_TIME value.
     闃叉 SEND_TIME 瓒婄晫瀵艰嚧鍙戦€佽妭鎷嶅紓甯搞€ */
  if ((send_time_ms < MESSAGE_APP_SEND_TIME_MIN_MS) ||
      (send_time_ms > MESSAGE_APP_SEND_TIME_MAX_MS))
  {
    send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  }

  telemetry_enable_tick = osKernelGetTickCount() + 1000U;

  /* Step 6: main service loop.
     杩涘叆娑堟伅浠诲姟涓诲惊鐜€ */
  for (;;)
  {
    g_message_task_heartbeat++;
    g_message_task_last_tick = osKernelGetTickCount();

    /* 6.1 Read current kernel tick.
       6.1 璇诲彇褰撳墠鍐呮牳 tick銆 */
    uint32_t now_tick = osKernelGetTickCount();

    /* 6.2 Poll UART DMA idle-frame parser in thread context.
       6.2 鍦ㄧ嚎绋嬩笂涓嬫枃杞 UART DMA 绌洪棽甯цВ鏋愩€ */
    (void)Rcv_DealData();

    /* 6.3 Process pending mode/config requests.
       6.3 澶勭悊鎸傝捣鐨勬ā寮忓拰閰嶇疆璇锋眰銆 */
    MessageApp_Process();

    /* 6.4 Send periodic fusion data frame when period elapsed.
       6.4 鍒拌揪鍙戦€佸懆鏈熷悗杈撳嚭瀹氫綅鏁版嵁甯с€ */
    if ((telemetry_started == 0U) && ((int32_t)(now_tick - telemetry_enable_tick) >= 0))
    {
      telemetry_started = 1U;
      last_send_tick = now_tick - send_time_ms;
    }

    if ((telemetry_started != 0U) && ((now_tick - last_send_tick) >= send_time_ms))
    {
      /* 6.4.1 Build one fused telemetry payload (X/Y/yaw/slip/state).
         6.4.1 缁勮涓€甯ц瀺鍚堢粨鏋滀笌鐘舵€佹暟鎹€ */
      if (MessageApp_GetTxEnable() != 0U)
      {
        int32_t x_cm;
        int32_t y_cm;
        int32_t yaw_cdeg;
        int32_t x_mm;
        int32_t y_mm;
        uint8_t uart1_force_tx;
        uint8_t pose_test_enable;
        message_comm_mode_t active_mode;
        float yaw_rad_f32;
        float vofa_x_mm;
        float vofa_y_mm;
        float vofa_h_mm;
        float vofa_status_f32;
        float vofa_ax_mps2;
        float vofa_ay_mps2;
        float vofa_az_mps2;
        float vofa_tof_raw_mm;
        float vofa_tof_valid_f32;
        float vofa_slip_x_f32;
        float vofa_slip_y_f32;
        float vofa_enc_vx_mms;
        float vofa_enc_vy_mms;
        float vofa_imu_vx_mms;
        float vofa_imu_vy_mms;
        uint8_t vofa_frame[68];
#if (APP_ENCODER_TEXT_DEBUG_ENABLE != 0U)
        char encoder_debug_text[640];
        int32_t encoder_debug_text_len;
#endif

      /* 6.4.2 Read current fusion snapshot from fusion module.
         6.4.2 璇诲彇铻嶅悎銆佺紪鐮佸櫒銆乀oF銆両MU 褰撳墠蹇収銆 */
        Fusion_App_GetState(&fusion_state);
        Encode_App_GetState(&encode_state);
        Lidar_App_GetState(&lidar_state);
        IMU_App_GetState(&imu_state);
        x_mm = (int32_t)(fusion_state.pos_world_x_mm);
        y_mm = (int32_t)(fusion_state.pos_world_y_mm);
        yaw_cdeg = (int32_t)(fusion_state.yaw_deg * 100.0f);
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

        yaw_rad_f32 = fusion_state.yaw_deg * 0.01745329252f;
        while (yaw_rad_f32 < 0.0f)
        {
          yaw_rad_f32 += 6.28318530718f;
        }
        while (yaw_rad_f32 >= 6.28318530718f)
        {
          yaw_rad_f32 -= 6.28318530718f;
        }
        vofa_x_mm = fusion_state.pos_world_x_mm;
        vofa_y_mm = fusion_state.pos_world_y_mm;
        vofa_h_mm = fusion_state.ground_distance_mm;
        vofa_status_f32 = 0.0f;
        if (lidar_state.hold_update_active != 0U)
        {
          vofa_status_f32 += 1.0f;
        }
        if (fusion_state.slip_flag != 0U)
        {
          vofa_status_f32 += 2.0f;
        }
        vofa_ax_mps2 = imu_state.accel_x_mps2;
        vofa_ay_mps2 = imu_state.accel_y_mps2;
        vofa_az_mps2 = imu_state.accel_z_mps2;
        vofa_tof_raw_mm = (float)lidar_state.raw_distance_mm;
        vofa_tof_valid_f32 = (float)lidar_state.valid;
        vofa_slip_x_f32 = (float)fusion_state.slip_x_active;
        vofa_slip_y_f32 = (float)fusion_state.slip_y_active;
        vofa_enc_vx_mms = fusion_state.vel_world_x_enc_mms;
        vofa_enc_vy_mms = fusion_state.vel_world_y_enc_mms;
        vofa_imu_vx_mms = fusion_state.vel_world_x_imu_mms;
        vofa_imu_vy_mms = fusion_state.vel_world_y_imu_mms;
        (void)memcpy(&vofa_frame[0], &vofa_x_mm, sizeof(float));
        (void)memcpy(&vofa_frame[4], &vofa_y_mm, sizeof(float));
        (void)memcpy(&vofa_frame[8], &yaw_rad_f32, sizeof(float));
        (void)memcpy(&vofa_frame[12], &vofa_h_mm, sizeof(float));
        (void)memcpy(&vofa_frame[16], &vofa_status_f32, sizeof(float));
        (void)memcpy(&vofa_frame[20], &vofa_ax_mps2, sizeof(float));
        (void)memcpy(&vofa_frame[24], &vofa_ay_mps2, sizeof(float));
        (void)memcpy(&vofa_frame[28], &vofa_az_mps2, sizeof(float));
        (void)memcpy(&vofa_frame[32], &vofa_tof_raw_mm, sizeof(float));
        (void)memcpy(&vofa_frame[36], &vofa_tof_valid_f32, sizeof(float));
        (void)memcpy(&vofa_frame[40], &vofa_slip_x_f32, sizeof(float));
        (void)memcpy(&vofa_frame[44], &vofa_slip_y_f32, sizeof(float));
        (void)memcpy(&vofa_frame[48], &vofa_enc_vx_mms, sizeof(float));
        (void)memcpy(&vofa_frame[52], &vofa_enc_vy_mms, sizeof(float));
        (void)memcpy(&vofa_frame[56], &vofa_imu_vx_mms, sizeof(float));
        (void)memcpy(&vofa_frame[60], &vofa_imu_vy_mms, sizeof(float));
        vofa_frame[64] = 0x00U;
        vofa_frame[65] = 0x00U;
        vofa_frame[66] = 0x80U;
        vofa_frame[67] = 0x7FU;
        active_mode = MessageApp_GetActiveMode();


      /* 6.4.3 CAN keeps the legacy binary payload, USB/UART switch to VOFA+ JustFloat. */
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
                                            vofa_frame,
                                            (uint16_t)sizeof(vofa_frame),
                                            5U);
        }

#if (APP_CLOCK_FORCE_HSI == 0U)
        if (active_mode != MESSAGE_COMM_USB)
        {
          (void)MessageApp_SendFrame(MESSAGE_COMM_USB,
                                     0U,
                                     vofa_frame,
                                     (uint16_t)sizeof(vofa_frame),
                                     5U);
        }
#endif

#if (APP_ENCODER_TEXT_DEBUG_ENABLE != 0U)
        encoder_debug_text_len = snprintf(
                                   encoder_debug_text,
                                   sizeof(encoder_debug_text),
                                   "ENC1_ANG=%u,ENC2_ANG=%u,TOT1=%ld,TOT2=%ld,CIR1=%ld,CIR2=%ld,D1=%ld,D2=%ld,DR1=%ld,DR2=%ld,RJ1=%lu,RJ2=%lu,EPX=%ld,EPY=%ld,RAW1=0x%04X,RAW2=0x%04X,VAL1=%u,VAL2=%u,AGC1=%u,AGC2=%u,MAG1=%u,MAG2=%u,LOCK=%u,LCNT=%lu,UCNT=%lu,TOF_RAW=%u,TOF_FIL=%.1f,TOF_OK=%u,TOF_CNT=%lu,TOF_RDY=%u,TOF_INIT=%u,TOF_ID=0x%04X,TOF_ST=0x%02X,TOF_RST=%lu,I2C_N=%u,I2C_A=0x%02X,AX=%.3f,AY=%.3f,AZ=%.3f\r\n",
                                   (unsigned int)AS5048s[0].angle,
                                   (unsigned int)AS5048s[1].angle,
                                   (long)AS5048s[0].total_angle,
                                   (long)AS5048s[1].total_angle,
                                   (long)AS5048s[0].cirle,
                                   (long)AS5048s[1].cirle,
                                   (long)encode_state.raw_delta_cnt_id1,
                                   (long)encode_state.raw_delta_cnt_id2,
                                   (long)as5048Diag[0].last_delta_raw,
                                   (long)as5048Diag[1].last_delta_raw,
                                   (unsigned long)as5048Diag[0].delta_reject_count,
                                   (unsigned long)as5048Diag[1].delta_reject_count,
                                   (long)encode_state.pos_world_x_mm,
                                   (long)encode_state.pos_world_y_mm,
                                   (unsigned int)as5048Diag[0].last_angle_raw_word,
                                   (unsigned int)as5048Diag[1].last_angle_raw_word,
                                   (unsigned int)as5048Diag[0].angle_valid,
                                   (unsigned int)as5048Diag[1].angle_valid,
                                   (unsigned int)as5048Diag[0].agc_value,
                                   (unsigned int)as5048Diag[1].agc_value,
                                   (unsigned int)as5048Diag[0].mag_value,
                                   (unsigned int)as5048Diag[1].mag_value,
                                   (unsigned int)encode_state.static_lock_active,
                                   (unsigned long)encode_state.static_lock_count,
                                   (unsigned long)encode_state.static_unlock_count,
                                   (unsigned int)lidar_state.raw_distance_mm,
                                   (double)lidar_state.filtered_distance_mm,
                                   (unsigned int)lidar_state.valid,
                                   (unsigned long)lidar_state.sample_count,
                                   (unsigned int)lidar_state.device_ready,
                                   (unsigned int)lidar_state.init_ok,
                                   (unsigned int)lidar_state.model_id,
                                   (unsigned int)lidar_state.int_status_gpio,
                                   (unsigned long)lidar_state.restart_count,
                                   (unsigned int)lidar_state.scan_found_count,
                                   (unsigned int)lidar_state.scan_first_addr,
                                   (double)imu_state.accel_x_mps2,
                                   (double)imu_state.accel_y_mps2,
                                   (double)imu_state.accel_z_mps2);
        if (encoder_debug_text_len < 0)
        {
          encoder_debug_text_len = 0;
        }
        else if (encoder_debug_text_len > (int32_t)(sizeof(encoder_debug_text) - 1U))
        {
          encoder_debug_text_len = (int32_t)(sizeof(encoder_debug_text) - 1U);
        }

        (void)MessageApp_SendFrame(MESSAGE_COMM_USB,
                                   0U,
                                   (const uint8_t *)encoder_debug_text,
                                   (uint16_t)encoder_debug_text_len,
                                   5U);
#endif
        uart1_force_tx = MessageApp_GetUart1AlwaysTxEnable();
#if (APP_CLOCK_FORCE_HSI != 0U)
        uart1_force_tx = 1U;
#endif
        if ((uart1_force_tx != 0U) &&
            (active_mode != MESSAGE_COMM_UART))
        {
          (void)MessageApp_SendFrame(MESSAGE_COMM_UART,
                                     0U,
                                     vofa_frame,
                                     (uint16_t)sizeof(vofa_frame),
                                     5U);
#if (APP_ENCODER_TEXT_DEBUG_ENABLE != 0U)
          (void)MessageApp_SendFrame(MESSAGE_COMM_UART,
                                     0U,
                                     (const uint8_t *)encoder_debug_text,
                                     (uint16_t)encoder_debug_text_len,
                                     5U);
#endif
        }
      }

      /* 6.4.6 Update timestamp of latest transmission.
         6.4.6 鍒锋柊鏈€杩戜竴娆″彂閫佹椂闂存埑銆 */
      last_send_tick = now_tick;
    }

    /* 6.5 Short delay to release CPU.
       6.5 璁╁嚭 CPU锛岄伩鍏嶇┖杞€ */
    osDelay(1);
  }
}

void encode_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     褰撳墠璁捐涓嶄娇鐢ㄤ换鍔″叆鍙傘€ */
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     鍒濆鍖栧懆鏈熻皟搴﹂敋鐐?tick銆 */
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize encoder app.
     鍒濆鍖栫紪鐮佸櫒搴旂敤灞傘€ */
  Encode_App_Init();

  /* Step 4: run encoder update at fixed 500Hz.
     浠ュ浐瀹?500Hz 鍛ㄦ湡鎵ц缂栫爜鍣ㄦ洿鏂般€ */
  for (;;)
  {
    /* 4.1 Execute one encoder update step.
       4.1 鎵ц涓€娆＄紪鐮佸櫒閲囨牱涓庣Н鍒嗐€ */
    Encode_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 鎺ㄨ繘涓嬩竴娆″敜閱?tick銆 */
    next_wake_tick += ENCODE_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 浼戠湢鍒扮洰鏍?tick銆 */
    (void)osDelayUntil(next_wake_tick);
  }
}

void lidar_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     褰撳墠璁捐涓嶄娇鐢ㄤ换鍔″叆鍙傘€ */
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     鍒濆鍖栧懆鏈熻皟搴﹂敋鐐?tick銆 */
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize LiDAR/ToF app.
     鍒濆鍖?LiDAR/ToF 搴旂敤灞傘€ */
  g_lidar_task_entry_cnt++;
  g_lidar_task_last_tick = osKernelGetTickCount();
  g_lidar_task_heartbeat++;
  Lidar_App_Init();

  /* Step 4: run ground-distance acquisition at fixed 500Hz.
     浠ュ浐瀹?500Hz 鍛ㄦ湡鎵ц绂诲湴楂樺害閲囨牱銆 */
  for (;;)
  {
    /* 4.1 Execute one ToF measurement/update step.
       4.1 鎵ц涓€娆?ToF 閲囨牱涓庣姸鎬佹洿鏂般€ */
    g_lidar_task_heartbeat++;
    g_lidar_task_last_tick = osKernelGetTickCount();
    Lidar_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 鎺ㄨ繘涓嬩竴娆″敜閱?tick銆 */
    next_wake_tick += LIDAR_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 浼戠湢鍒扮洰鏍?tick銆 */
    (void)osDelayUntil(next_wake_tick);
  }
}

void fusion_Task(void *argument)
{
  /* Step 1: current design does not use task argument.
     褰撳墠璁捐涓嶄娇鐢ㄤ换鍔″叆鍙傘€ */
  (void)argument;

  /* Step 2: initialize periodic scheduling anchor tick.
     鍒濆鍖栧懆鏈熻皟搴﹂敋鐐?tick銆 */
  uint32_t next_wake_tick = osKernelGetTickCount();

  /* Step 3: initialize fusion app.
     鍒濆鍖栬瀺鍚堝簲鐢ㄥ眰銆 */
  Fusion_App_Init();

  /* Step 4: run multi-sensor fusion at fixed 500Hz.
     浠ュ浐瀹?500Hz 鍛ㄦ湡鎵ц澶氫紶鎰熷櫒铻嶅悎銆 */
  for (;;)
  {
    /* 4.1 Execute one fusion cycle (IMU + encoder + ToF).
       4.1 鎵ц涓€娆?IMU銆佺紪鐮佸櫒銆乀oF 铻嶅悎鍛ㄦ湡銆 */
    Fusion_App_TaskStep();

    /* 4.2 Move target wake tick by one period.
       4.2 鎺ㄨ繘涓嬩竴娆″敜閱?tick銆 */
    next_wake_tick += FUSION_APP_TASK_PERIOD_MS;

    /* 4.3 Sleep until target tick.
       4.3 浼戠湢鍒扮洰鏍?tick銆 */
    (void)osDelayUntil(next_wake_tick);
  }
}
/* USER CODE END Application */


void vApplicationMallocFailedHook(void)
{
  g_rtos_malloc_fail_cnt++;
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













