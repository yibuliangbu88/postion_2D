#include "message_app.h"
#include "cmsis_os.h"
#include "can.h"
#include "usart.h"
#include "bsp_can.h"
#include "usbd_cdc_if.h"
#include "IMU_app.h"
#include "fusion_app.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "dm_imu.h"
#include "bsp_flash.h"
#include "main.h"
#include "portable.h"
#include "mag_encoder.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

uint32_t App_RtosGetRunTimeCounterValue(void);

#define MESSAGE_TASK_POSE_TEST_X_STEP_CM      (5)
#define MESSAGE_TASK_POSE_TEST_Y_STEP_CM      (3)
#define MESSAGE_TASK_POSE_TEST_YAW_STEP_CDEG  (50)

volatile uint32_t g_message_task_heartbeat = 0U;
volatile uint32_t g_message_task_last_tick = 0U;
volatile uint32_t g_message_task_create_ok = 0U;
volatile uint32_t g_message_task_entry_cnt = 0U;
volatile uint32_t g_message_task_init_done = 0U;
volatile uint32_t g_rtos_malloc_fail_cnt = 0U;
volatile uint32_t g_rtos_stack_overflow_cnt = 0U;
volatile uint32_t g_rtos_stack_overflow_task = 0U;
volatile uint32_t g_rtos_heap_free_bytes = 0U;
volatile uint32_t g_rtos_heap_min_ever_free_bytes = 0U;
volatile uint32_t g_rtos_cpu_idle_permille = 0U;
volatile uint32_t g_rtos_cpu_load_permille = 0U;
volatile uint32_t g_rtos_idle_runtime_counter = 0U;
volatile uint32_t g_rtos_total_runtime_counter = 0U;
volatile uint32_t g_rtos_runtime_sample_tick = 0U;

extern int Rcv_DealData(void);
extern void Uart1_RxStart(void);

/*
  * ???????????????????
 *
  * ???????????????????
 * 1. 统一解析 USB / UART / CAN 收到的控制命令；
 * 2. 把通信参数、温控参数等配置写入 Flash，保证掉电不丢；
  * ???????????????????
 */

/* ??????????????????? */
#define MESSAGE_APP_CFG_ADDR_START      (0x0807F000U)
#define MESSAGE_APP_CFG_ADDR_END        (0x08080000U)

/* ??????????????????? */
#define MESSAGE_APP_CFG_FLASH_SECTOR    (FLASH_SECTOR_7)

/* ??????????????????? */
#define MESSAGE_APP_CFG_MAGIC           (0x4D534750U) /* "MSGP" */

/* ??????????????????? */
#define MESSAGE_APP_REQ_QUEUE_LEN       (8U)

/* ??????????????????? */
#define MESSAGE_APP_USB_TX_RETRY_MS     (2U)

/* ??????????????????? */
#define MESSAGE_APP_CFG_TAG_SEND_TIME   (0x5A5AU << 16)

/* ??????????????????? */
#define MESSAGE_APP_CFG_TAG_TX_ENABLE   (0x5A5BU << 16)

/* ??????????????????? */
#define MESSAGE_APP_CFG_TAG_IMU_TEMP    (0x5A5CU << 16)
#define MESSAGE_APP_CFG_TAG_ENC_DIAM    (0x5A5DU << 16)
#define MESSAGE_APP_CFG_TAG_TOF_HMAX    (0x5A5EU << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL_VALID (0x5A5FU << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN (0x5A60U << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL1_COS (0x5A61U << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN (0x5A62U << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL2_COS (0x5A63U << 16)
#define MESSAGE_APP_CFG_TAG_ENC_CAL_USE  (0x5A64U << 16)
#define MESSAGE_APP_CFG_TAG_MASK        (0xFFFF0000U)
#define MESSAGE_APP_CFG_VALUE_MASK      (0x0000FFFFU)

/*
  * ???????????????????
 * [0]=0x0F [1]=0xA5 [2]=cmd [3..6]=payload [7]=0xAA
 */
#define MESSAGE_APP_CMD_HEAD0                 (0x0FU)
#define MESSAGE_APP_CMD_HEAD1                 (0xA5U)
#define MESSAGE_APP_CMD_TAIL                  (0xAAU)

/* ??????????????????? */
#define MESSAGE_APP_CMD_COMM_ENABLE           (0x01U)
#define MESSAGE_APP_CMD_MODE_SWITCH           (0x02U)
#define MESSAGE_APP_CMD_SEND_TIME             (0x03U)
#define MESSAGE_APP_CMD_IMU_TEMP_CTRL         (0x04U)
#define MESSAGE_APP_CMD_GET_STATUS            (0x05U)
#define MESSAGE_APP_CMD_IMU_CALIB             (0x06U)
#define MESSAGE_APP_CMD_IMU_REBOOT            (0x07U)
#define MESSAGE_APP_CMD_IMU_SAVE_PARAM        (0x08U)
#define MESSAGE_APP_CMD_MCU_REBOOT            (0x09U)
#define MESSAGE_APP_CMD_UART1_FORCE_TX        (0x0AU)
#define MESSAGE_APP_CMD_POSE_TEST             (0x0BU)
#define MESSAGE_APP_CMD_RECORD_START          (0x0CU)
#define MESSAGE_APP_CMD_RECORD_STOP           (0x0DU)
#define MESSAGE_APP_CMD_POS_CLEAR             (0x0EU)
#define MESSAGE_APP_CMD_ENC_WHEEL_DIAMETER    (0x0FU)
#define MESSAGE_APP_CMD_TOF_MAX_HOLD_HEIGHT   (0x10U)
#define MESSAGE_APP_CMD_PLANE_DETECT_ENABLE   (0x11U)
#define MESSAGE_APP_CMD_PLANE_IGNORE          (0x12U)
#define MESSAGE_APP_CMD_ENC_CALIB             (0x13U)
#define MESSAGE_APP_CMD_ENC_CAL_USE           (0x14U)
#define MESSAGE_APP_CMD_DEBUG_TX              (0x15U)

/* ??????????????????? */
#define MESSAGE_APP_IMU_CALIB_ACCEL           (0x01U)
#define MESSAGE_APP_IMU_CALIB_GYRO            (0x02U)
#define MESSAGE_APP_ENC_CALIB_START           (0x01U)
#define MESSAGE_APP_ENC_CALIB_CLEAR           (0x02U)
#define MESSAGE_APP_ENC_CAL_USE_OFF           (0x00U)
#define MESSAGE_APP_ENC_CAL_USE_ON            (0x01U)

/* ??????????????????? */
#define MESSAGE_APP_REQ_OP_SET_MODE           (0x01U)
#define MESSAGE_APP_REQ_OP_SET_SEND_TIME      (0x02U)
#define MESSAGE_APP_REQ_OP_SET_COMM_ENABLE    (0x03U)
#define MESSAGE_APP_REQ_OP_SET_IMU_TEMP       (0x04U)
#define MESSAGE_APP_REQ_OP_GET_STATUS         (0x05U)
#define MESSAGE_APP_REQ_OP_IMU_CALIB          (0x06U)
#define MESSAGE_APP_REQ_OP_IMU_REBOOT         (0x07U)
#define MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM     (0x08U)
#define MESSAGE_APP_REQ_OP_MCU_REBOOT         (0x09U)
#define MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX (0x0AU)
#define MESSAGE_APP_REQ_OP_SET_POSE_TEST      (0x0BU)
#define MESSAGE_APP_REQ_OP_CLEAR_POSITION     (0x0CU)
#define MESSAGE_APP_REQ_OP_SET_RECORD_STREAM  (0x0DU)
#define MESSAGE_APP_REQ_OP_SET_ENC_DIAMETER   (0x0EU)
#define MESSAGE_APP_REQ_OP_SET_TOF_MAX_HEIGHT (0x0FU)
#define MESSAGE_APP_REQ_OP_SET_PLANE_DETECT   (0x10U)
#define MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE   (0x11U)
#define MESSAGE_APP_REQ_OP_SET_ENC_CALIB      (0x12U)
#define MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE    (0x13U)
#define MESSAGE_APP_REQ_OP_SET_DEBUG_TX       (0x14U)

#define MESSAGE_APP_ALERT_CAN_TAG             (0xE0U)
#define MESSAGE_APP_ALERT_ID_PLANE_UNEVEN     (0x01U)
#define MESSAGE_APP_ALERT_ID_TOF_OVERHEIGHT   (0x02U)

#define MESSAGE_APP_INSTALL_PLANE_WARN_DEG    (APP_INSTALL_PLANE_WARN_DEG)
#define MESSAGE_APP_INSTALL_PLANE_RELEASE_DEG (APP_INSTALL_PLANE_RELEASE_DEG)

/* ??????????????????? */
#define MESSAGE_APP_MCU_REBOOT_DELAY_MS       (20U)

/* ??????????????????? */
#define MESSAGE_APP_BOOT_CAN_TAG_CORE         (0xB0U)
#define MESSAGE_APP_BOOT_CAN_TAG_IMU          (0xB1U)
#define MESSAGE_APP_BOOT_CAN_TAG_VERSION      (0xB2U)

/* ??????????????????? */
#define MESSAGE_APP_ACK_OK                    (0x00U)
#define MESSAGE_APP_ACK_INVALID_PARAM         (0x01U)
#define MESSAGE_APP_ACK_UNSUPPORTED           (0x02U)
#define MESSAGE_APP_ACK_EXEC_FAIL             (0x03U)

/**
  * ???????????????????
 *
  * ???????????????????
  * ???????????????????
  * ???????????????????
  * ???????????????????
  * ???????????????????
 */
typedef struct
{
  uint32_t cfg_word;
  uint32_t cfg_word_inv;
  uint32_t seq;
  uint32_t magic;
} message_app_cfg_record_t;

/**
  * ???????????????????
 *
  * ???????????????????
  * ???????????????????
 */
typedef struct
{
  uint8_t op;
  uint8_t source;
  uint8_t cmd;
  uint8_t arg0;
  uint32_t value;
} message_app_req_t;

/* ??????????????????? */
static osMessageQueueId_t g_req_queue = NULL;

/* ??????????????????? */
static uint8_t g_boot_mode_loaded = 0U;
static message_comm_mode_t g_boot_mode = MESSAGE_COMM_CAN;
static message_comm_mode_t g_active_mode = MESSAGE_COMM_CAN;

/* ??????????????????? */
static uint32_t g_send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
static uint32_t g_send_time_next_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
static uint8_t g_tx_enable = 1U;
static uint8_t g_tx_enable_runtime = 1U;
static uint8_t g_uart1_always_tx_enable = 0U;
static uint8_t g_pose_test_enable = 0U;
static uint8_t g_debug_tx_enable = 0U;
static uint8_t g_install_plane_detect_enable = APP_INSTALL_PLANE_DETECT_ENABLE;
static uint8_t g_install_plane_ignore = 0U;
static uint8_t g_imu_temp_enable_cfg = 0U;
static uint16_t g_imu_temp_target_cdeg_cfg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
static uint16_t g_enc_wheel_diameter_mm_cfg = (uint16_t)ENCODE_APP_WHEEL_DIAMETER_MM;
static uint16_t g_tof_max_hold_height_mm_cfg = 150U;
static uint8_t g_enc_cal_valid_mask_cfg = 0U;
static int16_t g_enc_cal_sin_cnt_cfg[2] = {0, 0};
static int16_t g_enc_cal_cos_cnt_cfg[2] = {0, 0};
static uint8_t g_enc_cal_use_enable_cfg = 1U;

/*
  * ???????????????????
 * 这些变量主要用于在调试器里确认：
 * 1. 是否真的尝试过发 ACK 或遥测；
  * ???????????????????
  * ???????????????????
 */
volatile uint32_t g_message_uart_tx_try_cnt = 0U;
volatile uint32_t g_message_uart_tx_ok_cnt = 0U;
volatile uint32_t g_message_uart_tx_fail_cnt = 0U;
volatile int32_t g_message_uart_tx_last_ret = 0;
volatile uint16_t g_message_uart_tx_last_len = 0U;

/* ??????????????????? */
volatile uint32_t g_message_cfg_save_try_cnt = 0U;
volatile uint32_t g_message_cfg_save_direct_ok_cnt = 0U;
volatile uint32_t g_message_cfg_rebuild_try_cnt = 0U;
volatile uint32_t g_message_cfg_rebuild_ok_cnt = 0U;
volatile uint32_t g_message_cfg_save_fail_cnt = 0U;

/* ??????????????????? */
static uint32_t g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
static uint32_t g_cfg_seq = 0U;
static uint8_t g_cfg_writable = 1U;

/* ??????????????????? */
static volatile uint8_t g_early_req_valid = 0U;
static volatile message_app_req_t g_early_req = {0};
static volatile uint8_t g_usb_req_valid = 0U;
static volatile message_app_req_t g_usb_req = {0};
static uint8_t g_plane_alert_latched = 0U;
static uint8_t g_tof_overheight_alert_latched = 0U;
static uint8_t g_enc_cal_last_active = 0U;
static uint8_t g_enc_cal_last_state = ENCODE_APP_CAL_STATE_IDLE;

/* ??????????????????? */
static void MessageApp_LoadBootModeInternal(void);
static uint8_t MessageApp_AppendCfgWordNoReload(uint32_t cfg_word);
static uint8_t MessageApp_RebuildCfgLogAndAppend(uint32_t cfg_word);
static HAL_StatusTypeDef MessageApp_SendBootCfgText(message_comm_mode_t mode);
static HAL_StatusTypeDef MessageApp_SendBootCfgCan(void);
static void MessageApp_TryBroadcastBootCfg(void);
static uint8_t MessageApp_SaveEncCalibrationCfg(uint8_t valid_mask,
                                                int16_t sin1_cnt,
                                                int16_t cos1_cnt,
                                                int16_t sin2_cnt,
                                                int16_t cos2_cnt);
static uint8_t MessageApp_SaveEncCalibrationUseCfg(uint8_t enable);

static CAN_HandleTypeDef *MessageApp_GetCommCanHandle(void)
{
#if (MESSAGE_APP_CAN_PORT_COMM == MESSAGE_APP_CAN_PORT_CAN2)
  return &hcan2;
#else
  return &hcan1;
#endif
}

static CAN_HandleTypeDef *MessageApp_GetImuCanHandle(void)
{
#if (MESSAGE_APP_CAN_PORT_IMU == MESSAGE_APP_CAN_PORT_CAN2)
  return &hcan2;
#else
  return &hcan1;
#endif
}

/* ===== Validation Helpers / 参数校验辅助 ===== */

/* ??????????????????? */
static uint8_t MessageApp_IsModeValid(uint8_t mode)
{
  return ((mode == (uint8_t)MESSAGE_COMM_UART) ||
          (mode == (uint8_t)MESSAGE_COMM_CAN)  ||
          (mode == (uint8_t)MESSAGE_COMM_USB));
}

/* ??????????????????? */
static uint8_t MessageApp_IsSwitchModeValid(uint8_t mode)
{
  return ((mode == (uint8_t)MESSAGE_COMM_UART) ||
          (mode == (uint8_t)MESSAGE_COMM_CAN));
}

/* ??????????????????? */
static uint8_t MessageApp_IsSourceValid(uint8_t source)
{
  return ((source == (uint8_t)MESSAGE_SRC_UART) ||
          (source == (uint8_t)MESSAGE_SRC_CAN)  ||
          (source == (uint8_t)MESSAGE_SRC_USB));
}

/* ??????????????????? */

static uint8_t MessageApp_IsSwitchSourceValid(uint8_t source)
{
  return ((source == (uint8_t)MESSAGE_SRC_UART) ||
          (source == (uint8_t)MESSAGE_SRC_CAN)  ||
          (source == (uint8_t)MESSAGE_SRC_USB));
}

/* ??????????????????? */
static uint8_t MessageApp_IsSendTimeValid(uint32_t send_time_ms)
{
  return ((send_time_ms >= MESSAGE_APP_SEND_TIME_MIN_MS) &&
          (send_time_ms <= MESSAGE_APP_SEND_TIME_MAX_MS));
}

/* ??????????????????? */
static uint8_t MessageApp_IsTxEnableValid(uint8_t tx_enable)
{
  return ((tx_enable == 0U) || (tx_enable == 1U));
}
static uint8_t MessageApp_IsEncWheelDiameterValid(uint32_t diameter_mm)
{
  return ((diameter_mm >= 1U) && (diameter_mm <= 1000U));
}

static uint8_t MessageApp_IsTofMaxHoldHeightValid(uint32_t height_mm)
{
  return (height_mm <= LIDAR_APP_RANGE_MAX_MM);
}

static float MessageApp_GetInstallPlaneTiltDeg(const imu_app_state_t *imu_state)
{
  if (imu_state == NULL)
  {
    return 0.0f;
  }

  return sqrtf((imu_state->pitch_deg * imu_state->pitch_deg) +
               (imu_state->roll_deg * imu_state->roll_deg));
}

static HAL_StatusTypeDef MessageApp_SendRuntimeAlertCan(uint8_t alert_id,
                                                        uint16_t value0,
                                                        uint16_t value1,
                                                        uint8_t flags)
{
  uint8_t frame[8];

  frame[0] = MESSAGE_APP_ALERT_CAN_TAG;
  frame[1] = alert_id;
  frame[2] = (uint8_t)(value0 & 0xFFU);
  frame[3] = (uint8_t)((value0 >> 8) & 0xFFU);
  frame[4] = (uint8_t)(value1 & 0xFFU);
  frame[5] = (uint8_t)((value1 >> 8) & 0xFFU);
  frame[6] = flags;
  frame[7] = 0U;

  return MessageApp_SendFrame(MESSAGE_COMM_CAN,
                              MESSAGE_APP_CAN_DATA_STDID,
                              frame,
                              sizeof(frame),
                              10U);
}

static void MessageApp_SendRuntimeAlertText(const char *text)
{
  uint16_t len;

  if (text == NULL)
  {
    return;
  }

  len = (uint16_t)strlen(text);
  if (len == 0U)
  {
    return;
  }

  if (g_active_mode == MESSAGE_COMM_UART)
  {
    (void)MessageApp_SendFrame(MESSAGE_COMM_UART, 0U, (const uint8_t *)text, len, 30U);
  }
  else if (g_active_mode == MESSAGE_COMM_USB)
  {
    (void)MessageApp_SendFrame(MESSAGE_COMM_USB, 0U, (const uint8_t *)text, len, 30U);
  }

  if ((g_active_mode != MESSAGE_COMM_UART) && (g_uart1_always_tx_enable != 0U))
  {
    (void)MessageApp_SendFrame(MESSAGE_COMM_UART, 0U, (const uint8_t *)text, len, 30U);
  }
}

static void MessageApp_SendPlaneAlert(float tilt_deg)
{
  char text[128];
  int len;
  uint16_t tilt_cdeg = (uint16_t)(tilt_deg * 100.0f);
  uint16_t threshold_cdeg = (uint16_t)(MESSAGE_APP_INSTALL_PLANE_WARN_DEG * 100.0f);

  if (g_active_mode == MESSAGE_COMM_CAN)
  {
    (void)MessageApp_SendRuntimeAlertCan(MESSAGE_APP_ALERT_ID_PLANE_UNEVEN,
                                         tilt_cdeg,
                                         threshold_cdeg,
                                         g_install_plane_ignore);
  }

  len = snprintf(text,
                 sizeof(text),
                 "ALERT INSTALL_PLANE_UNEVEN TILT=%.2f TH=%.2f IGN_CMD=PLANE_IGNORE=ON\r\n",
                 (double)tilt_deg,
                 (double)MESSAGE_APP_INSTALL_PLANE_WARN_DEG);
  if (len > 0)
  {
    if ((uint16_t)len >= (uint16_t)sizeof(text))
    {
      len = (int)(sizeof(text) - 1U);
    }
    text[len] = '\0';
    MessageApp_SendRuntimeAlertText(text);
  }
}

static void MessageApp_SendTofOverheightAlert(uint16_t height_mm, uint16_t threshold_mm)
{
  char text[128];
  int len;

  if (g_active_mode == MESSAGE_COMM_CAN)
  {
    (void)MessageApp_SendRuntimeAlertCan(MESSAGE_APP_ALERT_ID_TOF_OVERHEIGHT,
                                         height_mm,
                                         threshold_mm,
                                         1U);
  }

  len = snprintf(text,
                 sizeof(text),
                 "ALERT TOF_OVERHEIGHT H=%u TH=%u HOLD=1\r\n",
                 (unsigned int)height_mm,
                 (unsigned int)threshold_mm);
  if (len > 0)
  {
    if ((uint16_t)len >= (uint16_t)sizeof(text))
    {
      len = (int)(sizeof(text) - 1U);
    }
    text[len] = '\0';
    MessageApp_SendRuntimeAlertText(text);
  }
}

static void MessageApp_ProcessRuntimeAlerts(void)
{
  imu_app_state_t imu_state;
  lidar_app_state_t lidar_state;
  encode_app_calib_state_t cal_state;
  uint8_t cal_was_active;
  uint8_t cal_prev_state;
  float tilt_deg = 0.0f;

  IMU_App_GetState(&imu_state);
  Lidar_App_GetState(&lidar_state);
  Encode_App_GetCalibrationState(&cal_state);
  cal_was_active = g_enc_cal_last_active;
  cal_prev_state = g_enc_cal_last_state;
  g_enc_cal_last_active = cal_state.active;
  g_enc_cal_last_state = cal_state.state;

  if ((cal_prev_state != ENCODE_APP_CAL_STATE_RUNNING) &&
      (cal_state.state == ENCODE_APP_CAL_STATE_RUNNING))
  {
    char cal_text[96];
    int cal_len = snprintf(cal_text,
                           sizeof(cal_text),
                           "ALERT ENC_CAL_RUNNING USE=%u PEND=%u\r\n",
                           (unsigned int)cal_state.use_enable,
                           (unsigned int)cal_state.pending_mask);
    if (cal_len > 0)
    {
      if ((uint16_t)cal_len >= (uint16_t)sizeof(cal_text))
      {
        cal_len = (int)(sizeof(cal_text) - 1U);
      }
      cal_text[cal_len] = '\0';
      MessageApp_SendRuntimeAlertText(cal_text);
    }
  }

  if (((cal_was_active != 0U) || (cal_prev_state == ENCODE_APP_CAL_STATE_RUNNING)) &&
      (cal_state.state == ENCODE_APP_CAL_STATE_DONE))
  {
    char cal_text[160];
    int cal_len;

    if (MessageApp_SaveEncCalibrationCfg(cal_state.valid_mask,
                                         cal_state.sin_corr_cnt_id1,
                                         cal_state.cos_corr_cnt_id1,
                                         cal_state.sin_corr_cnt_id2,
                                         cal_state.cos_corr_cnt_id2) != 0U)
    {
      cal_len = snprintf(cal_text,
                         sizeof(cal_text),
                         "ALERT ENC_CAL_DONE VMASK=%u K1=(%d,%d) K2=(%d,%d)\r\n",
                         (unsigned int)cal_state.valid_mask,
                         (int)cal_state.sin_corr_cnt_id1,
                         (int)cal_state.cos_corr_cnt_id1,
                         (int)cal_state.sin_corr_cnt_id2,
                         (int)cal_state.cos_corr_cnt_id2);
    }
    else
    {
      cal_len = snprintf(cal_text,
                         sizeof(cal_text),
                         "ALERT ENC_CAL_SAVE_FAIL VMASK=%u\r\n",
                         (unsigned int)cal_state.valid_mask);
    }

    if (cal_len > 0)
    {
      if ((uint16_t)cal_len >= (uint16_t)sizeof(cal_text))
      {
        cal_len = (int)(sizeof(cal_text) - 1U);
      }
      cal_text[cal_len] = '\0';
      MessageApp_SendRuntimeAlertText(cal_text);
    }
  }
  else if (((cal_was_active != 0U) || (cal_prev_state == ENCODE_APP_CAL_STATE_RUNNING)) &&
           (cal_state.state == ENCODE_APP_CAL_STATE_FAILED))
  {
    char cal_text[128];
    int cal_len = snprintf(cal_text,
                           sizeof(cal_text),
                           "ALERT ENC_CAL_FAIL REASON=%u PEND=%u DONE=%u VMASK=%u\r\n",
                           (unsigned int)cal_state.fail_reason,
                           (unsigned int)cal_state.pending_mask,
                           (unsigned int)cal_state.done_mask,
                           (unsigned int)cal_state.valid_mask);
    if (cal_len > 0)
    {
      if ((uint16_t)cal_len >= (uint16_t)sizeof(cal_text))
      {
        cal_len = (int)(sizeof(cal_text) - 1U);
      }
      cal_text[cal_len] = '\0';
      MessageApp_SendRuntimeAlertText(cal_text);
    }
  }

  if ((g_install_plane_detect_enable != 0U) &&
      (g_install_plane_ignore == 0U) &&
      (imu_state.data_valid != 0U))
  {
    tilt_deg = MessageApp_GetInstallPlaneTiltDeg(&imu_state);
    if ((tilt_deg >= MESSAGE_APP_INSTALL_PLANE_WARN_DEG) &&
        (g_plane_alert_latched == 0U))
    {
      MessageApp_SendPlaneAlert(tilt_deg);
      g_plane_alert_latched = 1U;
    }
    else if (tilt_deg <= MESSAGE_APP_INSTALL_PLANE_RELEASE_DEG)
    {
      g_plane_alert_latched = 0U;
    }
  }
  else
  {
    g_plane_alert_latched = 0U;
  }

  if ((lidar_state.hold_update_active != 0U) &&
      (lidar_state.max_hold_height_mm != 0U) &&
      (g_tof_overheight_alert_latched == 0U))
  {
    MessageApp_SendTofOverheightAlert((uint16_t)lidar_state.filtered_distance_mm,
                                      lidar_state.max_hold_height_mm);
    g_tof_overheight_alert_latched = 1U;
  }
  else if (lidar_state.hold_update_active == 0U)
  {
    g_tof_overheight_alert_latched = 0U;
  }
}
/* ===== Config Word Encoding/Decoding / 配置字编解码 ===== */

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_IsModeCfgWord(uint32_t cfg_word)
{
  if ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != 0U)
  {
    return 0U;
  }

  return MessageApp_IsModeValid((uint8_t)cfg_word);
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_IsSendTimeCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_SEND_TIME);
}

/**
  * ???????????????????
  * ???????????????????
  * ???????????????????
 */
static uint8_t MessageApp_DecodeSendTimeCfgWord(uint32_t cfg_word, uint32_t *send_time_ms)
{
  uint32_t value;

  if ((send_time_ms == NULL) || (MessageApp_IsSendTimeCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if (MessageApp_IsSendTimeValid(value) == 0U)
  {
    return 0U;
  }

  *send_time_ms = value;
  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint32_t MessageApp_EncodeSendTimeCfgWord(uint32_t send_time_ms)
{
  return (MESSAGE_APP_CFG_TAG_SEND_TIME | (send_time_ms & MESSAGE_APP_CFG_VALUE_MASK));
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_IsTxEnableCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_TX_ENABLE);
}

/**
  * ???????????????????
  * ???????????????????
 */
static uint8_t MessageApp_DecodeTxEnableCfgWord(uint32_t cfg_word, uint8_t *tx_enable)
{
  uint32_t value;

  if ((tx_enable == NULL) || (MessageApp_IsTxEnableCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if ((value != 0U) && (value != 1U))
  {
    return 0U;
  }

  *tx_enable = (uint8_t)value;
  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint32_t MessageApp_EncodeTxEnableCfgWord(uint8_t tx_enable)
{
  return (MESSAGE_APP_CFG_TAG_TX_ENABLE | ((uint32_t)tx_enable & MESSAGE_APP_CFG_VALUE_MASK));
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_IsImuTempCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_IMU_TEMP);
}

/**
  * ???????????????????
 * Low 16-bit packing:
 * - bit0   : enable (0/1)
 * - bit1-15: target_cdeg
  * ???????????????????
  * ???????????????????
  * ???????????????????
 */
static uint8_t MessageApp_DecodeImuTempCfgWord(uint32_t cfg_word,
                                               uint8_t *enable,
                                               uint16_t *target_cdeg)
{
  uint16_t raw_value;
  uint8_t decoded_enable;
  uint16_t decoded_target;

  if ((enable == NULL) ||
      (target_cdeg == NULL) ||
      (MessageApp_IsImuTempCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  raw_value = (uint16_t)(cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  decoded_enable = (uint8_t)(raw_value & 0x0001U);
  decoded_target = (uint16_t)(raw_value >> 1);

  if ((MessageApp_IsTxEnableValid(decoded_enable) == 0U) ||
      (decoded_target > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return 0U;
  }

  *enable = decoded_enable;
  *target_cdeg = decoded_target;
  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint32_t MessageApp_EncodeImuTempCfgWord(uint8_t enable, uint16_t target_cdeg)
{
  uint16_t packed = (uint16_t)((((uint16_t)target_cdeg) << 1) | (uint16_t)(enable & 0x01U));
  return (MESSAGE_APP_CFG_TAG_IMU_TEMP | (uint32_t)packed);
}

static uint8_t MessageApp_IsEncDiameterCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_ENC_DIAM);
}

static uint8_t MessageApp_DecodeEncDiameterCfgWord(uint32_t cfg_word, uint16_t *diameter_mm)
{
  uint32_t value;

  if ((diameter_mm == NULL) || (MessageApp_IsEncDiameterCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if (MessageApp_IsEncWheelDiameterValid(value) == 0U)
  {
    return 0U;
  }

  *diameter_mm = (uint16_t)value;
  return 1U;
}

static uint32_t MessageApp_EncodeEncDiameterCfgWord(uint16_t diameter_mm)
{
  return (MESSAGE_APP_CFG_TAG_ENC_DIAM | ((uint32_t)diameter_mm & MESSAGE_APP_CFG_VALUE_MASK));
}

static uint8_t MessageApp_IsTofMaxHeightCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_TOF_HMAX);
}

static uint8_t MessageApp_DecodeTofMaxHeightCfgWord(uint32_t cfg_word, uint16_t *height_mm)
{
  uint32_t value;

  if ((height_mm == NULL) || (MessageApp_IsTofMaxHeightCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if (MessageApp_IsTofMaxHoldHeightValid(value) == 0U)
  {
    return 0U;
  }

  *height_mm = (uint16_t)value;
  return 1U;
}

static uint32_t MessageApp_EncodeTofMaxHeightCfgWord(uint16_t height_mm)
{
  return (MESSAGE_APP_CFG_TAG_TOF_HMAX | ((uint32_t)height_mm & MESSAGE_APP_CFG_VALUE_MASK));
}

static uint8_t MessageApp_IsEncCalValidCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_ENC_CAL_VALID);
}

static uint8_t MessageApp_DecodeEncCalValidCfgWord(uint32_t cfg_word, uint8_t *valid_mask)
{
  if ((valid_mask == NULL) || (MessageApp_IsEncCalValidCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  *valid_mask = (uint8_t)(cfg_word & 0x0003U);
  return 1U;
}

static uint8_t MessageApp_DecodeEncCalCoeffCfgWord(uint32_t cfg_word,
                                                   uint32_t tag,
                                                   int16_t *coeff_cnt)
{
  if ((coeff_cnt == NULL) || ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != tag))
  {
    return 0U;
  }

  *coeff_cnt = (int16_t)(cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  return 1U;
}

static uint32_t MessageApp_EncodeEncCalValidCfgWord(uint8_t valid_mask)
{
  return (MESSAGE_APP_CFG_TAG_ENC_CAL_VALID | ((uint32_t)valid_mask & 0x0003U));
}

static uint32_t MessageApp_EncodeEncCalCoeffCfgWord(uint32_t tag, int16_t coeff_cnt)
{
  return (tag | (uint16_t)coeff_cnt);
}

static uint8_t MessageApp_IsEncCalUseCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_ENC_CAL_USE);
}

static uint8_t MessageApp_DecodeEncCalUseCfgWord(uint32_t cfg_word, uint8_t *enable)
{
  uint32_t value;

  if ((enable == NULL) || (MessageApp_IsEncCalUseCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if ((value != 0U) && (value != 1U))
  {
    return 0U;
  }

  *enable = (uint8_t)value;
  return 1U;
}

static uint32_t MessageApp_EncodeEncCalUseCfgWord(uint8_t enable)
{
  return (MESSAGE_APP_CFG_TAG_ENC_CAL_USE | ((uint32_t)(enable != 0U) & 0x0001U));
}

/* ===== Parsing Helpers / 解析辅助 ===== */

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_ToUpper(uint8_t ch)
{
  if ((ch >= (uint8_t)'a') && (ch <= (uint8_t)'z'))
  {
    return (uint8_t)(ch - ((uint8_t)'a' - (uint8_t)'A'));
  }
  return ch;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_FindTokenIgnoreCase(const uint8_t *data, uint16_t len, const char *token)
{
  uint16_t i;
  uint16_t j;
  uint16_t token_len = 0U;

  while (token[token_len] != '\0')
  {
    token_len++;
  }

  if ((data == NULL) || (len == 0U) || (token_len == 0U) || (len < token_len))
  {
    return 0U;
  }

  for (i = 0U; i <= (uint16_t)(len - token_len); i++)
  {
    uint8_t matched = 1U;

    for (j = 0U; j < token_len; j++)
    {
      if (MessageApp_ToUpper(data[i + j]) != MessageApp_ToUpper((uint8_t)token[j]))
      {
        matched = 0U;
        break;
      }
    }

    if (matched != 0U)
    {
      return 1U;
    }
  }

  return 0U;
}

/**
  * ???????????????????
  * ???????????????????
 * 1) Binary frame / 二进制帧: 0x0F 0x4D mode xx xx xx xx 0xAA
  * ???????????????????
 * 2) Text command / 鏂囨湰鍛戒护: MODE=UART or MODE=CAN
 */
static message_comm_mode_t MessageApp_ParseSwitchModeFromPayload(const uint8_t *data, uint16_t len)
{
  if ((data == NULL) || (len == 0U))
  {
    return (message_comm_mode_t)0U;
  }

  if ((len >= 8U) && (data[0] == 0x0FU) && (data[1] == 0x4DU) && (data[7] == 0xAAU))
  {
    if (MessageApp_IsSwitchModeValid(data[2]) != 0U)
    {
      return (message_comm_mode_t)data[2];
    }
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "MODE=UART") != 0U)
  {
    return MESSAGE_COMM_UART;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "MODE=CAN") != 0U)
  {
    return MESSAGE_COMM_CAN;
  }

  return (message_comm_mode_t)0U;
}

/**
  * ???????????????????
  * ???????????????????
 */
static uint8_t MessageApp_ParseU32AfterToken(const uint8_t *data,
                                             uint16_t len,
                                             const char *token,
                                             uint32_t *out_value)
{
  uint16_t i;
  uint16_t j;
  uint16_t token_len = 0U;

  if ((data == NULL) || (token == NULL) || (out_value == NULL) || (len == 0U))
  {
    return 0U;
  }

  while (token[token_len] != '\0')
  {
    token_len++;
  }

  if ((token_len == 0U) || (len < token_len))
  {
    return 0U;
  }

  for (i = 0U; i <= (uint16_t)(len - token_len); i++)
  {
    uint8_t matched = 1U;
    uint32_t value = 0U;
    uint8_t digit_found = 0U;

    for (j = 0U; j < token_len; j++)
    {
      if (MessageApp_ToUpper(data[i + j]) != MessageApp_ToUpper((uint8_t)token[j]))
      {
        matched = 0U;
        break;
      }
    }

    if (matched == 0U)
    {
      continue;
    }

    j = (uint16_t)(i + token_len);
    while ((j < len) && ((data[j] == (uint8_t)' ') || (data[j] == (uint8_t)'\t')))
    {
      j++;
    }

    while ((j < len) && (data[j] >= (uint8_t)'0') && (data[j] <= (uint8_t)'9'))
    {
      value = (value * 10U) + (uint32_t)(data[j] - (uint8_t)'0');
      digit_found = 1U;
      j++;
    }

    if (digit_found != 0U)
    {
      *out_value = value;
      return 1U;
    }
  }

  return 0U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_ParseControlCommand(const uint8_t *data,
                                              uint16_t len,
                                              message_comm_src_t source,
                                              message_app_req_t *out_req)
{
  uint32_t value;
  uint16_t temp_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  message_comm_mode_t mode;

  if ((data == NULL) || (len == 0U) || (out_req == NULL))
  {
    return 0U;
  }

  out_req->op = 0U;
  out_req->source = (uint8_t)source;
  out_req->cmd = 0U;
  out_req->arg0 = 0U;
  out_req->value = 0U;

  /* ??????????????????? */

  if ((len >= 8U) &&
      (data[0] == MESSAGE_APP_CMD_HEAD0) &&
      (data[1] == MESSAGE_APP_CMD_HEAD1) &&
      (data[7] == MESSAGE_APP_CMD_TAIL))
  {
    out_req->cmd = data[2];

    switch (data[2])
    {
      case MESSAGE_APP_CMD_COMM_ENABLE:
        out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        return 1U;

      case MESSAGE_APP_CMD_MODE_SWITCH:
        out_req->op = MESSAGE_APP_REQ_OP_SET_MODE;
        out_req->arg0 = data[3];
        return 1U;

      case MESSAGE_APP_CMD_SEND_TIME:
        out_req->op = MESSAGE_APP_REQ_OP_SET_SEND_TIME;
        out_req->value = ((uint32_t)data[3]) |
                         ((uint32_t)data[4] << 8) |
                         ((uint32_t)data[5] << 16) |
                         ((uint32_t)data[6] << 24);
        return 1U;

      case MESSAGE_APP_CMD_IMU_TEMP_CTRL:
        out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = ((uint32_t)data[4]) | ((uint32_t)data[5] << 8);
        return 1U;

      case MESSAGE_APP_CMD_GET_STATUS:
        out_req->op = MESSAGE_APP_REQ_OP_GET_STATUS;
        return 1U;

      case MESSAGE_APP_CMD_IMU_CALIB:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
        out_req->arg0 = data[3];
        return 1U;

      case MESSAGE_APP_CMD_IMU_REBOOT:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_REBOOT;
        return 1U;

      case MESSAGE_APP_CMD_IMU_SAVE_PARAM:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM;
        return 1U;

      case MESSAGE_APP_CMD_MCU_REBOOT:
        out_req->op = MESSAGE_APP_REQ_OP_MCU_REBOOT;
        return 1U;

      case MESSAGE_APP_CMD_UART1_FORCE_TX:
        out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_POSE_TEST:
        out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_RECORD_START:
        out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
        out_req->arg0 = 1U;
        out_req->value = 1U;
        return 1U;

      case MESSAGE_APP_CMD_RECORD_STOP:
        out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
        out_req->arg0 = 0U;
        out_req->value = 0U;
        return 1U;

      case MESSAGE_APP_CMD_POS_CLEAR:
        out_req->op = MESSAGE_APP_REQ_OP_CLEAR_POSITION;
        out_req->value = 0U;
        return 1U;

      case MESSAGE_APP_CMD_ENC_WHEEL_DIAMETER:
        out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_DIAMETER;
        out_req->value = ((uint32_t)data[3]) |
                         ((uint32_t)data[4] << 8) |
                         ((uint32_t)data[5] << 16) |
                         ((uint32_t)data[6] << 24);
        return 1U;

      case MESSAGE_APP_CMD_TOF_MAX_HOLD_HEIGHT:
        out_req->op = MESSAGE_APP_REQ_OP_SET_TOF_MAX_HEIGHT;
        out_req->value = ((uint32_t)data[3]) |
                         ((uint32_t)data[4] << 8) |
                         ((uint32_t)data[5] << 16) |
                         ((uint32_t)data[6] << 24);
        return 1U;

      case MESSAGE_APP_CMD_PLANE_DETECT_ENABLE:
        out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_DETECT;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_PLANE_IGNORE:
        out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_ENC_CALIB:
        if ((data[3] != MESSAGE_APP_ENC_CALIB_START) &&
            (data[3] != MESSAGE_APP_ENC_CALIB_CLEAR))
        {
          return 0U;
        }
        out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CALIB;
        out_req->arg0 = data[3];
        out_req->value = (uint32_t)data[3];
        return 1U;

      case MESSAGE_APP_CMD_ENC_CAL_USE:
        if ((data[3] != MESSAGE_APP_ENC_CAL_USE_OFF) &&
            (data[3] != MESSAGE_APP_ENC_CAL_USE_ON))
        {
          return 0U;
        }
        out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_DEBUG_TX:
        out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      default:
        return 0U;
    }
  }

  /* ??????????????????? */

  if (MessageApp_FindTokenIgnoreCase(data, len, "COMM=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
    out_req->cmd = MESSAGE_APP_CMD_COMM_ENABLE;
    out_req->arg0 = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "COMM=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
    out_req->cmd = MESSAGE_APP_CMD_COMM_ENABLE;
    out_req->arg0 = 0U;
    return 1U;
  }

  mode = MessageApp_ParseSwitchModeFromPayload(data, len);
  if (mode != (message_comm_mode_t)0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_MODE;
    out_req->cmd = MESSAGE_APP_CMD_MODE_SWITCH;
    out_req->arg0 = (uint8_t)mode;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "SEND_TIME=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_SEND_TIME;
    out_req->cmd = MESSAGE_APP_CMD_SEND_TIME;
    out_req->value = value;
    return 1U;
  }

  if ((MessageApp_ParseU32AfterToken(data, len, "ENC_D_MM=", &value) != 0U) ||
      (MessageApp_ParseU32AfterToken(data, len, "WHEEL_D_MM=", &value) != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_DIAMETER;
    out_req->cmd = MESSAGE_APP_CMD_ENC_WHEEL_DIAMETER;
    out_req->value = value;
    return 1U;
  }

  if ((MessageApp_ParseU32AfterToken(data, len, "H_MAX_MM=", &value) != 0U) ||
      (MessageApp_ParseU32AfterToken(data, len, "TOF_MAX_H_MM=", &value) != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_TOF_MAX_HEIGHT;
    out_req->cmd = MESSAGE_APP_CMD_TOF_MAX_HOLD_HEIGHT;
    out_req->value = value;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "IMU_TEMP_EN=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
    out_req->cmd = MESSAGE_APP_CMD_IMU_TEMP_CTRL;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    MessageApp_LoadBootModeInternal();
    temp_target_cdeg = g_imu_temp_target_cdeg_cfg;
    out_req->value = temp_target_cdeg;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "IMU_TEMP_SET=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
    out_req->cmd = MESSAGE_APP_CMD_IMU_TEMP_CTRL;
    out_req->arg0 = 1U;
    out_req->value = value;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "GET=STATUS") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "STATUS?") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_GET_STATUS;
    out_req->cmd = MESSAGE_APP_CMD_GET_STATUS;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_CALI=ACC") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_IMU_CALIB;
    out_req->arg0 = MESSAGE_APP_IMU_CALIB_ACCEL;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_CALI=GYRO") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_IMU_CALIB;
    out_req->arg0 = MESSAGE_APP_IMU_CALIB_GYRO;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_REBOOT") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_REBOOT;
    out_req->cmd = MESSAGE_APP_CMD_IMU_REBOOT;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_SAVE") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM;
    out_req->cmd = MESSAGE_APP_CMD_IMU_SAVE_PARAM;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "MCU_REBOOT") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "SYS_REBOOT") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_MCU_REBOOT;
    out_req->cmd = MESSAGE_APP_CMD_MCU_REBOOT;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "UART1_TX=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "UART1_TX=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "UART1_TX=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "PLANE_DET=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_DETECT;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_DETECT_ENABLE;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "PLANE_DET=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_DETECT;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_DETECT_ENABLE;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "PLANE_DET=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_DETECT;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_DETECT_ENABLE;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "PLANE_IGNORE=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_IGNORE;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "PLANE_IGNORE=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_IGNORE;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "PLANE_IGNORE=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE;
    out_req->cmd = MESSAGE_APP_CMD_PLANE_IGNORE;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "POSE_TEST=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "POSE_TEST=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "POSE_TEST=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "DEBUG_TX=ON") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "DEBUG=ON") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
    out_req->cmd = MESSAGE_APP_CMD_DEBUG_TX;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "DEBUG_TX=OFF") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "DEBUG=OFF") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
    out_req->cmd = MESSAGE_APP_CMD_DEBUG_TX;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "DEBUG_TX=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
    out_req->cmd = MESSAGE_APP_CMD_DEBUG_TX;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "DEBUG=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
    out_req->cmd = MESSAGE_APP_CMD_DEBUG_TX;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }
  if ((MessageApp_FindTokenIgnoreCase(data, len, "RECORD_START") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "REC_START") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "START_RECORD") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
    out_req->cmd = MESSAGE_APP_CMD_RECORD_START;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "RECORD_STOP") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "REC_STOP") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "STOP_RECORD") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
    out_req->cmd = MESSAGE_APP_CMD_RECORD_STOP;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "ENC_CALI=START") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "ENC_CAL=START") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_ENC_CALIB;
    out_req->arg0 = MESSAGE_APP_ENC_CALIB_START;
    out_req->value = MESSAGE_APP_ENC_CALIB_START;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "ENC_CALI=CLEAR") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "ENC_CAL=CLEAR") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_ENC_CALIB;
    out_req->arg0 = MESSAGE_APP_ENC_CALIB_CLEAR;
    out_req->value = MESSAGE_APP_ENC_CALIB_CLEAR;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "ENC_CAL_USE=ON") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "ENC_CALI_USE=ON") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE;
    out_req->cmd = MESSAGE_APP_CMD_ENC_CAL_USE;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "ENC_CAL_USE=OFF") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "ENC_CALI_USE=OFF") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE;
    out_req->cmd = MESSAGE_APP_CMD_ENC_CAL_USE;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if ((MessageApp_ParseU32AfterToken(data, len, "ENC_CAL_USE=", &value) != 0U) ||
      (MessageApp_ParseU32AfterToken(data, len, "ENC_CALI_USE=", &value) != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE;
    out_req->cmd = MESSAGE_APP_CMD_ENC_CAL_USE;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "POS_CLEAR") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "POS_ZERO") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "CLEAR_DATA") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "CLEAR_XY") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "RESET_XY") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "XY_CLEAR") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_CLEAR_POSITION;
    out_req->cmd = MESSAGE_APP_CMD_POS_CLEAR;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  return 0U;
}

/**
  * ???????????????????
 *
 */
static void MessageApp_EnqueueRequest(const message_app_req_t *req)
{
  if (req == NULL)
  {
    return;
  }

  if (g_req_queue == NULL)
  {
    g_early_req.op = req->op;
    g_early_req.source = req->source;
    g_early_req.cmd = req->cmd;
    g_early_req.arg0 = req->arg0;
    g_early_req.value = req->value;
    g_early_req_valid = 1U;
    return;
  }

  (void)osMessageQueuePut(g_req_queue, req, 0U, 0U);
}

static void MessageApp_StoreUsbRequest(const message_app_req_t *req)
{
  if (req == NULL)
  {
    return;
  }

  g_usb_req.op = req->op;
  g_usb_req.source = req->source;
  g_usb_req.cmd = req->cmd;
  g_usb_req.arg0 = req->arg0;
  g_usb_req.value = req->value;
  g_usb_req_valid = 1U;
}


/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_RecordIsErased(const message_app_cfg_record_t *record)
{
  return ((record->cfg_word == 0xFFFFFFFFU) &&
          (record->cfg_word_inv == 0xFFFFFFFFU) &&
          (record->seq == 0xFFFFFFFFU) &&
          (record->magic == 0xFFFFFFFFU));
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_RecordIsValid(const message_app_cfg_record_t *record)
{
  uint32_t send_time_tmp;
  uint8_t tx_enable_tmp;
  uint8_t imu_temp_enable_tmp;
  uint16_t imu_temp_target_tmp;
  uint16_t enc_diameter_tmp;
  uint16_t tof_max_height_tmp;
  uint8_t enc_cal_mask_tmp;
  uint8_t enc_cal_use_tmp;
  int16_t enc_cal_coeff_tmp;

  if (record->magic != MESSAGE_APP_CFG_MAGIC)
  {
    return 0U;
  }

  if ((record->cfg_word ^ record->cfg_word_inv) != 0xFFFFFFFFU)
  {
    return 0U;
  }

  if (MessageApp_IsModeCfgWord(record->cfg_word) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeSendTimeCfgWord(record->cfg_word, &send_time_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeTxEnableCfgWord(record->cfg_word, &tx_enable_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeImuTempCfgWord(record->cfg_word,
                                      &imu_temp_enable_tmp,
                                      &imu_temp_target_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeEncDiameterCfgWord(record->cfg_word, &enc_diameter_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeTofMaxHeightCfgWord(record->cfg_word, &tof_max_height_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeEncCalValidCfgWord(record->cfg_word, &enc_cal_mask_tmp) != 0U)
  {
    return 1U;
  }

  if ((MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN, &enc_cal_coeff_tmp) != 0U) ||
      (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL1_COS, &enc_cal_coeff_tmp) != 0U) ||
      (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN, &enc_cal_coeff_tmp) != 0U) ||
      (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL2_COS, &enc_cal_coeff_tmp) != 0U))
  {
    return 1U;
  }

  if (MessageApp_DecodeEncCalUseCfgWord(record->cfg_word, &enc_cal_use_tmp) != 0U)
  {
    return 1U;
  }

  return 0U;
}

/**
  * ???????????????????
 *
 */
static message_comm_mode_t MessageApp_NormalizeBootMode(uint8_t raw_mode)
{
  if (raw_mode == (uint8_t)MESSAGE_COMM_UART)
  {
    return MESSAGE_COMM_UART;
  }

  /* ??????????????????? */

  return MESSAGE_COMM_CAN;
}

/**
  * ???????????????????
  * ???????????????????
 * - Reads append-only records and keeps latest valid values.
  * ???????????????????
 *
 */
static void MessageApp_LoadBootModeInternal(void)
{
  uint32_t addr;
  uint8_t found_empty = 0U;
  uint8_t last_mode_raw = (uint8_t)MESSAGE_COMM_CAN;
  uint32_t last_send_time = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  uint8_t last_tx_enable = 1U;
  uint8_t last_imu_temp_enable = 0U;
  uint16_t last_imu_temp_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  uint16_t last_enc_wheel_diameter_mm = (uint16_t)ENCODE_APP_WHEEL_DIAMETER_MM;
  uint16_t last_tof_max_hold_height_mm = 150U;
  uint8_t last_enc_cal_valid_mask = 0U;
  int16_t last_enc_cal_sin_cnt[2] = {0, 0};
  int16_t last_enc_cal_cos_cnt[2] = {0, 0};
  uint8_t last_enc_cal_use_enable = 1U;

  if (g_boot_mode_loaded != 0U)
  {
    return;
  }

  g_boot_mode = MESSAGE_COMM_CAN;
  g_active_mode = MESSAGE_COMM_CAN;
#if (APP_CLOCK_FORCE_HSI != 0U)
  g_boot_mode = MESSAGE_COMM_UART;
  g_active_mode = MESSAGE_COMM_UART;
#endif
  g_send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  g_send_time_next_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  g_tx_enable = 1U;
  g_uart1_always_tx_enable = 0U;
  g_imu_temp_enable_cfg = 0U;
  g_imu_temp_target_cdeg_cfg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  g_enc_wheel_diameter_mm_cfg = (uint16_t)ENCODE_APP_WHEEL_DIAMETER_MM;
  g_tof_max_hold_height_mm_cfg = 150U;
  g_enc_cal_valid_mask_cfg = 0U;
  g_enc_cal_sin_cnt_cfg[0] = 0;
  g_enc_cal_sin_cnt_cfg[1] = 0;
  g_enc_cal_cos_cnt_cfg[0] = 0;
  g_enc_cal_cos_cnt_cfg[1] = 0;
  g_enc_cal_use_enable_cfg = 1U;
  g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
  g_cfg_seq = 0U;
  g_cfg_writable = 1U;

  for (addr = MESSAGE_APP_CFG_ADDR_START;
       addr < MESSAGE_APP_CFG_ADDR_END;
       addr += (uint32_t)sizeof(message_app_cfg_record_t))
  {
    const message_app_cfg_record_t *record = (const message_app_cfg_record_t *)addr;

    if (MessageApp_RecordIsErased(record) != 0U)
    {
      g_cfg_next_addr = addr;
      found_empty = 1U;
      break;
    }

    if (MessageApp_RecordIsValid(record) == 0U)
    {
      g_cfg_writable = 0U;
      g_cfg_next_addr = addr;
      break;
    }

    if (MessageApp_IsModeCfgWord(record->cfg_word) != 0U)
    {
      last_mode_raw = (uint8_t)record->cfg_word;
    }
    else if (MessageApp_DecodeSendTimeCfgWord(record->cfg_word, &last_send_time) != 0U)
    {
      /* ??????????????????? */

    }
    else if (MessageApp_DecodeTxEnableCfgWord(record->cfg_word, &last_tx_enable) != 0U)
    {
      /* ??????????????????? */

    }
    else if (MessageApp_DecodeImuTempCfgWord(record->cfg_word,
                                             &last_imu_temp_enable,
                                             &last_imu_temp_target_cdeg) != 0U)
    {
      /* ??????????????????? */

    }
    else if (MessageApp_DecodeEncDiameterCfgWord(record->cfg_word, &last_enc_wheel_diameter_mm) != 0U)
    {
    }
    else if (MessageApp_DecodeTofMaxHeightCfgWord(record->cfg_word, &last_tof_max_hold_height_mm) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalValidCfgWord(record->cfg_word, &last_enc_cal_valid_mask) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN, &last_enc_cal_sin_cnt[0]) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL1_COS, &last_enc_cal_cos_cnt[0]) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN, &last_enc_cal_sin_cnt[1]) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalCoeffCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_ENC_CAL2_COS, &last_enc_cal_cos_cnt[1]) != 0U)
    {
    }
    else if (MessageApp_DecodeEncCalUseCfgWord(record->cfg_word, &last_enc_cal_use_enable) != 0U)
    {
    }

    g_cfg_seq = record->seq;
    g_cfg_next_addr = addr + (uint32_t)sizeof(message_app_cfg_record_t);
  }

  if ((found_empty == 0U) && (g_cfg_next_addr >= MESSAGE_APP_CFG_ADDR_END))
  {
    g_cfg_writable = 0U;
  }

  g_boot_mode = MessageApp_NormalizeBootMode(last_mode_raw);
  g_active_mode = g_boot_mode;
#if (APP_CLOCK_FORCE_HSI != 0U)
  g_boot_mode = MESSAGE_COMM_UART;
  g_active_mode = MESSAGE_COMM_UART;
#endif
  g_send_time_ms = last_send_time;
  g_send_time_next_ms = last_send_time;
  g_tx_enable = last_tx_enable;
  g_tx_enable_runtime = last_tx_enable;
  g_imu_temp_enable_cfg = last_imu_temp_enable;
  g_imu_temp_target_cdeg_cfg = last_imu_temp_target_cdeg;
  g_enc_wheel_diameter_mm_cfg = last_enc_wheel_diameter_mm;
  g_tof_max_hold_height_mm_cfg = last_tof_max_hold_height_mm;
  g_enc_cal_valid_mask_cfg = last_enc_cal_valid_mask;
  g_enc_cal_sin_cnt_cfg[0] = last_enc_cal_sin_cnt[0];
  g_enc_cal_sin_cnt_cfg[1] = last_enc_cal_sin_cnt[1];
  g_enc_cal_cos_cnt_cfg[0] = last_enc_cal_cos_cnt[0];
  g_enc_cal_cos_cnt_cfg[1] = last_enc_cal_cos_cnt[1];
  g_enc_cal_use_enable_cfg = last_enc_cal_use_enable;
  g_boot_mode_loaded = 1U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_WriteWord(uint32_t addr, uint32_t data)
{
  if (BSP_FLASH_WriteWord(addr, data) != HAL_OK)
  {
    return 0U;
  }

  if (BSP_FLASH_ReadWord(addr) != data)
  {
    return 0U;
  }

  return 1U;
}

/**
  * ???????????????????
 *
*/
static uint8_t MessageApp_AppendCfgWordNoReload(uint32_t cfg_word)
{
  message_app_cfg_record_t new_record;

  if (g_cfg_writable == 0U)
  {
    return 0U;
  }

  if ((g_cfg_next_addr + (uint32_t)sizeof(message_app_cfg_record_t)) > MESSAGE_APP_CFG_ADDR_END)
  {
    g_cfg_writable = 0U;
    return 0U;
  }

  if ((*((volatile uint32_t *)(g_cfg_next_addr + 0U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 4U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 8U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 12U)) != 0xFFFFFFFFU))
  {
    g_cfg_writable = 0U;
    return 0U;
  }

  new_record.cfg_word = cfg_word;
  new_record.cfg_word_inv = ~cfg_word;
  new_record.seq = g_cfg_seq + 1U;
  new_record.magic = MESSAGE_APP_CFG_MAGIC;

  if (MessageApp_WriteWord(g_cfg_next_addr + 0U, new_record.cfg_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 4U, new_record.cfg_word_inv) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 8U, new_record.seq) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 12U, new_record.magic) == 0U)
  {
    return 0U;
  }

  g_cfg_seq = new_record.seq;
  g_cfg_next_addr += (uint32_t)sizeof(message_app_cfg_record_t);
  if (g_cfg_next_addr >= MESSAGE_APP_CFG_ADDR_END)
  {
    g_cfg_writable = 0U;
  }

  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_EraseCfgSector(void)
{
  if (BSP_FLASH_EraseByAddr(MESSAGE_APP_CFG_ADDR_START, MESSAGE_APP_CFG_ADDR_END - 1U) != HAL_OK)
  {
    return 0U;
  }

  if (BSP_FLASH_ReadWord(MESSAGE_APP_CFG_ADDR_START) != 0xFFFFFFFFU)
  {
    return 0U;
  }

  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_RebuildCfgLogAndAppend(uint32_t cfg_word)
{
  uint32_t cached_mode_word = (uint32_t)g_boot_mode;
  uint32_t cached_send_time_word = MessageApp_EncodeSendTimeCfgWord(g_send_time_next_ms);
  uint32_t cached_tx_enable_word = MessageApp_EncodeTxEnableCfgWord(g_tx_enable);
  uint32_t cached_imu_temp_word = MessageApp_EncodeImuTempCfgWord(g_imu_temp_enable_cfg,
                                                                   g_imu_temp_target_cdeg_cfg);
  uint32_t cached_enc_diam_word = MessageApp_EncodeEncDiameterCfgWord(g_enc_wheel_diameter_mm_cfg);
  uint32_t cached_tof_hmax_word = MessageApp_EncodeTofMaxHeightCfgWord(g_tof_max_hold_height_mm_cfg);
  uint32_t cached_enc_cal_valid_word = MessageApp_EncodeEncCalValidCfgWord(g_enc_cal_valid_mask_cfg);
  uint32_t cached_enc_cal1_sin_word = MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN, g_enc_cal_sin_cnt_cfg[0]);
  uint32_t cached_enc_cal1_cos_word = MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_COS, g_enc_cal_cos_cnt_cfg[0]);
  uint32_t cached_enc_cal2_sin_word = MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN, g_enc_cal_sin_cnt_cfg[1]);
  uint32_t cached_enc_cal2_cos_word = MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_COS, g_enc_cal_cos_cnt_cfg[1]);
  uint32_t cached_enc_cal_use_word = MessageApp_EncodeEncCalUseCfgWord(g_enc_cal_use_enable_cfg);

  if (MessageApp_EraseCfgSector() == 0U)
  {
    return 0U;
  }

  g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
  g_cfg_seq = 0U;
  g_cfg_writable = 1U;

  if (MessageApp_AppendCfgWordNoReload(cached_mode_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_send_time_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_tx_enable_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_imu_temp_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_diam_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_tof_hmax_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal_valid_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal1_sin_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal1_cos_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal2_sin_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal2_cos_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal_use_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cfg_word) == 0U)
  {
    return 0U;
  }

  return 1U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_SaveCfgWord(uint32_t cfg_word)
{
  g_message_cfg_save_try_cnt++;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_AppendCfgWordNoReload(cfg_word) != 0U)
  {
    g_message_cfg_save_direct_ok_cnt++;
    return 1U;
  }

  g_message_cfg_rebuild_try_cnt++;
  if (MessageApp_RebuildCfgLogAndAppend(cfg_word) != 0U)
  {
    g_message_cfg_rebuild_ok_cnt++;
    return 1U;
  }

  g_message_cfg_save_fail_cnt++;
  return 0U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_SaveBootMode(message_comm_mode_t mode)
{
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSwitchModeValid((uint8_t)mode) == 0U)
  {
    return 0U;
  }

  if (mode == g_boot_mode)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord((uint32_t)mode);
  if (ok != 0U)
  {
    /* ??????????????????? */

    g_boot_mode = mode;
  }

  return ok;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_SaveTxEnable(uint8_t enable)
{
  uint8_t normalized = (enable != 0U) ? 1U : 0U;
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsTxEnableValid(normalized) == 0U)
  {
    return 0U;
  }

  if (normalized == g_tx_enable)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeTxEnableCfgWord(normalized));
  if (ok != 0U)
  {
    g_tx_enable = normalized;
  }

  return ok;
}

static HAL_StatusTypeDef MessageApp_SetRecordStreamEnable(uint8_t enable)
{
  g_tx_enable_runtime = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

static HAL_StatusTypeDef MessageApp_SetDebugTxEnable(uint8_t enable)
{
  g_debug_tx_enable = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

static uint8_t MessageApp_SaveEncWheelDiameterCfg(uint16_t diameter_mm)
{
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsEncWheelDiameterValid(diameter_mm) == 0U)
  {
    return 0U;
  }

  if (diameter_mm == g_enc_wheel_diameter_mm_cfg)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeEncDiameterCfgWord(diameter_mm));
  if (ok != 0U)
  {
    g_enc_wheel_diameter_mm_cfg = diameter_mm;
  }

  return ok;
}

static uint8_t MessageApp_SaveTofMaxHoldHeightCfg(uint16_t height_mm)
{
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsTofMaxHoldHeightValid(height_mm) == 0U)
  {
    return 0U;
  }

  if (height_mm == g_tof_max_hold_height_mm_cfg)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeTofMaxHeightCfgWord(height_mm));
  if (ok != 0U)
  {
    g_tof_max_hold_height_mm_cfg = height_mm;
  }

  return ok;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_SaveEncCalibrationCfg(uint8_t valid_mask,
                                            int16_t sin1_cnt,
                                            int16_t cos1_cnt,
                                            int16_t sin2_cnt,
                                            int16_t cos2_cnt)
{
  uint8_t normalized_mask = (uint8_t)(valid_mask & 0x03U);

  MessageApp_LoadBootModeInternal();

  if ((normalized_mask == g_enc_cal_valid_mask_cfg) &&
      (sin1_cnt == g_enc_cal_sin_cnt_cfg[0]) &&
      (cos1_cnt == g_enc_cal_cos_cnt_cfg[0]) &&
      (sin2_cnt == g_enc_cal_sin_cnt_cfg[1]) &&
      (cos2_cnt == g_enc_cal_cos_cnt_cfg[1]))
  {
    return 1U;
  }

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalValidCfgWord(normalized_mask)) == 0U)
  {
    return 0U;
  }
  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN, sin1_cnt)) == 0U)
  {
    return 0U;
  }
  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_COS, cos1_cnt)) == 0U)
  {
    return 0U;
  }
  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN, sin2_cnt)) == 0U)
  {
    return 0U;
  }
  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_COS, cos2_cnt)) == 0U)
  {
    return 0U;
  }

  g_enc_cal_valid_mask_cfg = normalized_mask;
  g_enc_cal_sin_cnt_cfg[0] = sin1_cnt;
  g_enc_cal_cos_cnt_cfg[0] = cos1_cnt;
  g_enc_cal_sin_cnt_cfg[1] = sin2_cnt;
  g_enc_cal_cos_cnt_cfg[1] = cos2_cnt;
  return 1U;
}

static uint8_t MessageApp_SaveEncCalibrationUseCfg(uint8_t enable)
{
  uint8_t normalized_enable = (enable != 0U) ? 1U : 0U;

  MessageApp_LoadBootModeInternal();

  if (normalized_enable == g_enc_cal_use_enable_cfg)
  {
    return 1U;
  }

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalUseCfgWord(normalized_enable)) == 0U)
  {
    return 0U;
  }

  g_enc_cal_use_enable_cfg = normalized_enable;
  return 1U;
}

static uint8_t MessageApp_SaveImuTempCfg(uint8_t enable, uint16_t target_cdeg)
{
  uint8_t normalized_enable = (enable != 0U) ? 1U : 0U;
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if ((MessageApp_IsTxEnableValid(normalized_enable) == 0U) ||
      (target_cdeg > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return 0U;
  }

  if ((normalized_enable == g_imu_temp_enable_cfg) &&
      (target_cdeg == g_imu_temp_target_cdeg_cfg))
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeImuTempCfgWord(normalized_enable, target_cdeg));
  if (ok != 0U)
  {
    g_imu_temp_enable_cfg = normalized_enable;
    g_imu_temp_target_cdeg_cfg = target_cdeg;
  }

  return ok;
}

/* ??????????????????? */

/* ??????????????????? */

static void MessageApp_StopCan(void)
{
  CAN_HandleTypeDef *hcan = MessageApp_GetCommCanHandle();
  (void)HAL_CAN_DeactivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
  (void)HAL_CAN_Stop(hcan);
}

/* ??????????????????? */

static void MessageApp_StartCan(void)
{
#if (MESSAGE_APP_CAN_PORT_COMM == MESSAGE_APP_CAN_PORT_CAN2)
  can2_filter_init();
#else
  can_filter_init();
#endif
}

/**
  * ???????????????????
 *
 */
static void MessageApp_ApplyBootMode(message_comm_mode_t mode)
{
  if (mode == MESSAGE_COMM_CAN)
  {
    MessageApp_StartCan();
  }
  else
  {
    MessageApp_StopCan();
  }
}

/**
  * ???????????????????
 *
 */
static message_comm_mode_t MessageApp_SourceToCommMode(message_comm_src_t source)
{
  if (source == MESSAGE_SRC_UART)
  {
    return MESSAGE_COMM_UART;
  }
  if (source == MESSAGE_SRC_USB)
  {
    return MESSAGE_COMM_USB;
  }
  return MESSAGE_COMM_CAN;
}

/**
  * ???????????????????
 *
 */
static void MessageApp_SendAck(message_comm_src_t source,
                               uint8_t cmd,
                               uint8_t status,
                               uint8_t arg0,
                               uint32_t value)
{
  if (source == MESSAGE_SRC_CAN)
  {
    uint8_t tx_data[8];
    tx_data[0] = 0xA5U;
    tx_data[1] = cmd;
    tx_data[2] = status;
    tx_data[3] = arg0;
    tx_data[4] = (uint8_t)(value & 0xFFU);
    tx_data[5] = (uint8_t)((value >> 8) & 0xFFU);
    tx_data[6] = (uint8_t)((value >> 16) & 0xFFU);
    tx_data[7] = 0x5AU;
    (void)MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_SWITCH_STDID, tx_data, 8U, 5U);
    return;
  }

  /* UART source gets one compact binary ACK frame for HEX tools:
     [0]=0x0F [1]=0x5A [2]=cmd [3]=status [4]=arg [5]=valL [6]=valH [7]=0xAA */
  if (source == MESSAGE_SRC_UART)
  {
    uint8_t ack_bin[8];
    ack_bin[0] = 0x0FU;
    ack_bin[1] = 0x5AU;
    ack_bin[2] = cmd;
    ack_bin[3] = status;
    ack_bin[4] = arg0;
    ack_bin[5] = (uint8_t)(value & 0xFFU);
    ack_bin[6] = (uint8_t)((value >> 8) & 0xFFU);
    ack_bin[7] = 0xAAU;
    (void)MessageApp_SendFrame(MESSAGE_COMM_UART, 0U, ack_bin, 8U, 30U);
  }

  {
    char ack_text[96];
    int ack_len = snprintf(ack_text,
                           sizeof(ack_text),
                           "ACK CMD=%u ST=%u ARG=%u VAL=%lu\r\n",
                           (unsigned int)cmd,
                           (unsigned int)status,
                           (unsigned int)arg0,
                           (unsigned long)value);

    if (ack_len > 0)
    {
      message_comm_mode_t tx_mode = MessageApp_SourceToCommMode(source);
      if ((uint16_t)ack_len > (uint16_t)sizeof(ack_text))
      {
        ack_len = (int)(sizeof(ack_text) - 1U);
      }
      (void)MessageApp_SendFrame(tx_mode, 0U, (const uint8_t *)ack_text, (uint16_t)ack_len, 30U);
    }
  }
}

/**
  * ???????????????????
 *
 */
static void MessageApp_SendStatus(message_comm_src_t source)
{
  uint8_t imu_temp_enable = 0U;
  uint16_t imu_temp_target_cdeg = 0U;
  float wheel_radius_id1_mm = 0.0f;
  float wheel_radius_id2_mm = 0.0f;
  uint16_t max_hold_height_mm = 0U;
  float install_plane_tilt_deg = 0.0f;
  imu_app_state_t imu_state;
  encode_app_calib_state_t cal_state;
  uint8_t cal_flash_valid = 0U;

  IMU_App_GetTempControl(&imu_temp_enable, &imu_temp_target_cdeg);
  Encode_App_GetGeometry(&wheel_radius_id1_mm, &wheel_radius_id2_mm, NULL);
  max_hold_height_mm = Lidar_App_GetMaxHoldHeightMm();
  IMU_App_GetState(&imu_state);
  Encode_App_GetCalibrationState(&cal_state);
  cal_flash_valid = (g_enc_cal_valid_mask_cfg != 0U) ? 1U : 0U;
  if (imu_state.data_valid != 0U)
  {
    install_plane_tilt_deg = MessageApp_GetInstallPlaneTiltDeg(&imu_state);
  }

  if (source == MESSAGE_SRC_CAN)
  {
    uint8_t tx_data[8];
    tx_data[0] = 0x5AU;
    tx_data[1] = g_tx_enable;
    tx_data[2] = (uint8_t)g_active_mode;
    tx_data[3] = (uint8_t)g_boot_mode;
    tx_data[4] = (uint8_t)(g_send_time_ms & 0xFFU);
    tx_data[5] = (uint8_t)((g_send_time_ms >> 8) & 0xFFU);
    tx_data[6] = imu_temp_enable;
    tx_data[7] = (uint8_t)((imu_temp_target_cdeg / 100U) & 0xFFU);
    (void)MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_SWITCH_STDID, tx_data, 8U, 5U);
  }
  else
  {
    char status_text[320];
    char enc_cal_text[224];
    int status_len = snprintf(status_text,
                              sizeof(status_text),
                              "STATUS COMM=%u MODE_RUN=%u MODE_BOOT=%u SEND_CUR=%lu SEND_BOOT=%lu "
                              "IMU_TEMP_EN=%u IMU_TEMP_CDEG=%u UART1_TX=%u POSE_TEST=%u REC_TX=%u DEBUG_TX=%u "
                              "PLANE_DET=%u PLANE_IGN=%u PLANE_TILT=%.2f ENC_D_MM=%.1f H_MAX_MM=%u "
                              "CAL_FLASH=%u CAL_USE=%u CAL_VM=%u CAL_ST=%u CAL_FAIL=%u "
                              "CPU_IDLE=%.1f CPU_LOAD=%.1f VER=%s\r\n",
                              (unsigned int)g_tx_enable,
                              (unsigned int)g_active_mode,
                              (unsigned int)g_boot_mode,
                              (unsigned long)g_send_time_ms,
                              (unsigned long)g_send_time_next_ms,
                              (unsigned int)imu_temp_enable,
                              (unsigned int)imu_temp_target_cdeg,
                              (unsigned int)g_uart1_always_tx_enable,
                              (unsigned int)g_pose_test_enable,
                              (unsigned int)g_tx_enable_runtime,
                              (unsigned int)g_debug_tx_enable,
                              (unsigned int)g_install_plane_detect_enable,
                              (unsigned int)g_install_plane_ignore,
                              (double)install_plane_tilt_deg,
                              (double)(wheel_radius_id1_mm + wheel_radius_id2_mm),
                              (unsigned int)max_hold_height_mm,
                              (unsigned int)cal_flash_valid,
                              (unsigned int)cal_state.use_enable,
                              (unsigned int)cal_state.valid_mask,
                              (unsigned int)cal_state.state,
                              (unsigned int)cal_state.fail_reason,
                              (double)((float)g_rtos_cpu_idle_permille * 0.1f),
                              (double)((float)g_rtos_cpu_load_permille * 0.1f),
                              MESSAGE_APP_SW_VERSION_STR);

    if (status_len > 0)
    {
      message_comm_mode_t tx_mode = MessageApp_SourceToCommMode(source);
      if ((uint16_t)status_len > (uint16_t)sizeof(status_text))
      {
        status_len = (int)(sizeof(status_text) - 1U);
      }
      (void)MessageApp_SendFrame(tx_mode, 0U, (const uint8_t *)status_text, (uint16_t)status_len, 30U);

      status_len = snprintf(enc_cal_text,
                            sizeof(enc_cal_text),
                            "ENCCAL FLASH=%u USE=%u ACT=%u ST=%u FAIL=%u PEND=%u DONE=%u VMASK=%u BIN1=%lu BIN2=%lu SUM1=%lu SUM2=%lu K1S=%d K1C=%d K2S=%d K2C=%d\r\n",
                            (unsigned int)cal_flash_valid,
                            (unsigned int)cal_state.use_enable,
                            (unsigned int)cal_state.active,
                            (unsigned int)cal_state.state,
                            (unsigned int)cal_state.fail_reason,
                            (unsigned int)cal_state.pending_mask,
                            (unsigned int)cal_state.done_mask,
                            (unsigned int)cal_state.valid_mask,
                            (unsigned long)cal_state.covered_bins_id1,
                            (unsigned long)cal_state.covered_bins_id2,
                            (unsigned long)cal_state.accumulated_count_id1,
                            (unsigned long)cal_state.accumulated_count_id2,
                            (int)cal_state.sin_corr_cnt_id1,
                            (int)cal_state.cos_corr_cnt_id1,
                            (int)cal_state.sin_corr_cnt_id2,
                            (int)cal_state.cos_corr_cnt_id2);
      if (status_len > 0)
      {
        if ((uint16_t)status_len > (uint16_t)sizeof(enc_cal_text))
        {
          status_len = (int)(sizeof(enc_cal_text) - 1U);
        }
        (void)MessageApp_SendFrame(tx_mode, 0U, (const uint8_t *)enc_cal_text, (uint16_t)status_len, 30U);
      }
    }
  }
}

static HAL_StatusTypeDef MessageApp_SendBootCfgText(message_comm_mode_t mode)
{
  char boot_text[224];
  int len;

  len = snprintf(boot_text,
                 sizeof(boot_text),
                 "BOOTCFG VER=%s COMM=%u MODE_RUN=%u MODE_BOOT=%u SEND_CUR=%lu SEND_BOOT=%lu "
                 "IMU_TEMP_EN=%u IMU_TEMP_CDEG=%u UART1_TX=%u POSE_TEST=%u REC_TX=%u DEBUG_TX=%u PLANE_DET=%u CFG_SEQ=%lu CFG_WR=%u\r\n",
                 MESSAGE_APP_SW_VERSION_STR,
                 (unsigned int)g_tx_enable,
                 (unsigned int)g_active_mode,
                 (unsigned int)g_boot_mode,
                 (unsigned long)g_send_time_ms,
                 (unsigned long)g_send_time_next_ms,
                 (unsigned int)g_imu_temp_enable_cfg,
                 (unsigned int)g_imu_temp_target_cdeg_cfg,
                 (unsigned int)g_uart1_always_tx_enable,
                 (unsigned int)g_pose_test_enable,
                 (unsigned int)g_tx_enable_runtime,
                 (unsigned int)g_debug_tx_enable,
                 (unsigned int)g_install_plane_detect_enable,
                 (unsigned long)g_cfg_seq,
                 (unsigned int)g_cfg_writable);
  if (len <= 0)
  {
    return HAL_ERROR;
  }
  if ((uint16_t)len > (uint16_t)sizeof(boot_text))
  {
    len = (int)(sizeof(boot_text) - 1U);
  }

  return MessageApp_SendFrame(mode, 0U, (const uint8_t *)boot_text, (uint16_t)len, 30U);
}

static HAL_StatusTypeDef MessageApp_SendBootCfgCan(void)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t frame[8] = {0U};
  uint8_t need_restore = 0U;
  uint8_t i;
  const char *version = MESSAGE_APP_SW_VERSION_STR;

  if (g_active_mode != MESSAGE_COMM_CAN)
  {
    MessageApp_StartCan();
    need_restore = 1U;
  }

  frame[0] = MESSAGE_APP_BOOT_CAN_TAG_CORE;
  frame[1] = g_tx_enable_runtime;
  frame[2] = (uint8_t)g_active_mode;
  frame[3] = (uint8_t)g_boot_mode;
  frame[4] = (uint8_t)(g_send_time_ms & 0xFFU);
  frame[5] = (uint8_t)((g_send_time_ms >> 8) & 0xFFU);
  frame[6] = (uint8_t)(g_send_time_next_ms & 0xFFU);
  frame[7] = (uint8_t)((g_send_time_next_ms >> 8) & 0xFFU);
  status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);

  if (status == HAL_OK)
  {
    frame[0] = MESSAGE_APP_BOOT_CAN_TAG_IMU;
    frame[1] = g_imu_temp_enable_cfg;
    frame[2] = (uint8_t)(g_imu_temp_target_cdeg_cfg & 0xFFU);
    frame[3] = (uint8_t)((g_imu_temp_target_cdeg_cfg >> 8) & 0xFFU);
    frame[4] = g_uart1_always_tx_enable;
    frame[5] = g_pose_test_enable;
    frame[6] = (uint8_t)(g_cfg_seq & 0xFFU);
    frame[7] = (uint8_t)((g_cfg_seq >> 8) & 0xFFU);
    status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);
  }

  if (status == HAL_OK)
  {
    frame[0] = MESSAGE_APP_BOOT_CAN_TAG_VERSION;
    for (i = 1U; i < 8U; i++)
    {
      frame[i] = 0U;
    }
    for (i = 0U; (i < 7U) && (version[i] != '\0'); i++)
    {
      frame[i + 1U] = (uint8_t)version[i];
    }
    status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);
  }

  if (need_restore != 0U)
  {
    MessageApp_StopCan();
  }

  return status;
}

static void MessageApp_TryBroadcastBootCfg(void)
{
  (void)MessageApp_SendBootCfgText(MESSAGE_COMM_UART);
#if (APP_CLOCK_FORCE_HSI == 0U)
#if (APP_CLOCK_FORCE_HSI == 0U)
  (void)MessageApp_SendBootCfgText(MESSAGE_COMM_USB);
#endif
#endif
  (void)MessageApp_SendBootCfgCan();
}
/* ===== Public API / 对外接口 ===== */

message_comm_mode_t MessageApp_GetBootMode(void)
{
  MessageApp_LoadBootModeInternal();
  return g_boot_mode;
}

message_comm_mode_t MessageApp_GetActiveMode(void)
{
  MessageApp_LoadBootModeInternal();
  return g_active_mode;
}

uint32_t MessageApp_GetSendTimeMs(void)
{
  MessageApp_LoadBootModeInternal();
  return g_send_time_ms;
}

uint8_t MessageApp_GetTxEnable(void)
{
  MessageApp_LoadBootModeInternal();
  return g_tx_enable_runtime;
}

const char *MessageApp_GetSwVersion(void)
{
  return MESSAGE_APP_SW_VERSION_STR;
}

uint8_t MessageApp_GetUart1AlwaysTxEnable(void)
{
  return g_uart1_always_tx_enable;
}

uint8_t MessageApp_GetPoseTestEnable(void)
{
  return g_pose_test_enable;
}

HAL_StatusTypeDef MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms)
{
  uint8_t ok;
  uint32_t cfg_word;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSendTimeValid(send_time_ms) == 0U)
  {
    return HAL_ERROR;
  }

  /*
    * ???????????????????
    * ???????????????????
   */

  if (send_time_ms == g_send_time_next_ms)
  {
    return HAL_OK;
  }

  cfg_word = MessageApp_EncodeSendTimeCfgWord(send_time_ms);
  ok = MessageApp_SaveCfgWord(cfg_word);
  if (ok == 0U)
  {
    return HAL_ERROR;
  }

  g_send_time_next_ms = send_time_ms;
  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetTxEnable(uint8_t enable)
{
  MessageApp_LoadBootModeInternal();

  if (MessageApp_SaveTxEnable(enable) == 0U)
  {
    return HAL_ERROR;
  }

  g_tx_enable_runtime = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetUart1AlwaysTxEnable(uint8_t enable)
{
  g_uart1_always_tx_enable = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetPoseTestEnable(uint8_t enable)
{
  g_pose_test_enable = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

void MessageApp_Init(void)
{
  message_app_req_t req;

  MessageApp_LoadBootModeInternal();

  /* ??????????????????? */

  if (g_req_queue == NULL)
  {
    g_req_queue = osMessageQueueNew(MESSAGE_APP_REQ_QUEUE_LEN, sizeof(message_app_req_t), NULL);
  }

  MessageApp_ApplyBootMode(g_active_mode);

  /* ??????????????????? */

  (void)IMU_App_SetTempControl(g_imu_temp_enable_cfg, g_imu_temp_target_cdeg_cfg);
  Encode_App_SetGeometry(((float)g_enc_wheel_diameter_mm_cfg) * 0.5f,
                         ((float)g_enc_wheel_diameter_mm_cfg) * 0.5f,
                         ENCODE_APP_WHEEL_ANGLE_DEG);
  Encode_App_SetCalibrationCoeffs(g_enc_cal_valid_mask_cfg,
                                  g_enc_cal_sin_cnt_cfg[0],
                                  g_enc_cal_cos_cnt_cfg[0],
                                  g_enc_cal_sin_cnt_cfg[1],
                                  g_enc_cal_cos_cnt_cfg[1]);
  Encode_App_SetCalibrationUseEnable(g_enc_cal_use_enable_cfg);
  Lidar_App_SetMaxHoldHeightMm(g_tof_max_hold_height_mm_cfg);

  /* ??????????????????? */
  MessageApp_TryBroadcastBootCfg();

  /* ??????????????????? */

  g_enc_cal_last_active = 0U;
  g_enc_cal_last_state = ENCODE_APP_CAL_STATE_IDLE;

  if ((g_early_req_valid != 0U) && (g_req_queue != NULL))
  {
    req.op = g_early_req.op;
    req.source = g_early_req.source;
    req.cmd = g_early_req.cmd;
    req.arg0 = g_early_req.arg0;
    req.value = g_early_req.value;
    (void)osMessageQueuePut(g_req_queue, &req, 0U, 0U);
    g_early_req_valid = 0U;
  }

}

void MessageApp_Process(void)
{
  message_app_req_t req;

  if (g_req_queue == NULL)
  {
    return;
  }

  if (g_usb_req_valid != 0U)
  {
    req.op = g_usb_req.op;
    req.source = g_usb_req.source;
    req.cmd = g_usb_req.cmd;
    req.arg0 = g_usb_req.arg0;
    req.value = g_usb_req.value;
    g_usb_req_valid = 0U;
    (void)osMessageQueuePut(g_req_queue, &req, 0U, 0U);
  }

  /* ??????????????????? */

  while (osMessageQueueGet(g_req_queue, &req, NULL, 0U) == osOK)
  {
    uint8_t ack_status = MESSAGE_APP_ACK_OK;
    uint8_t ack_arg0 = req.arg0;
    uint32_t ack_value = req.value;
    message_comm_src_t source = (message_comm_src_t)req.source;

    if (MessageApp_IsSourceValid(req.source) == 0U)
    {
      continue;
    }

    switch (req.op)
    {
      case MESSAGE_APP_REQ_OP_SET_MODE:
        if ((MessageApp_IsSwitchModeValid(req.arg0) == 0U) ||
            (MessageApp_IsSwitchSourceValid(req.source) == 0U))
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else
        {
          if (MessageApp_SaveBootMode((message_comm_mode_t)req.arg0) == 0U)
          {
            ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          }
          ack_value = (uint32_t)req.arg0;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_SEND_TIME:
        if (MessageApp_IsSendTimeValid(req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SetSendTimeMsNextBoot(req.value) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_COMM_ENABLE:
        if (MessageApp_SetTxEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_IMU_TEMP:
        if ((req.arg0 > 1U) ||
            (req.value > IMU_APP_TEMP_CTRL_MAX_CDEG))
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SaveImuTempCfg(req.arg0, (uint16_t)req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else if (IMU_App_SetTempControl(req.arg0, (uint16_t)req.value) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_GET_STATUS:
        MessageApp_SendStatus(source);
        MessageApp_SendAck(source, req.cmd, MESSAGE_APP_ACK_OK, 0U, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_CALIB:
        if (req.arg0 == MESSAGE_APP_IMU_CALIB_ACCEL)
        {
          imu_accel_calibration();
        }
        else if (req.arg0 == MESSAGE_APP_IMU_CALIB_GYRO)
        {
          imu_gyro_calibration();
        }
        else
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_IMU_REBOOT:
        imu_reboot();
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM:
        imu_save_parameters();
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_MCU_REBOOT:
        /* ??????????????????? */

        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        osDelay(MESSAGE_APP_MCU_REBOOT_DELAY_MS);
        NVIC_SystemReset();
        break;

      case MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX:
        if (MessageApp_SetUart1AlwaysTxEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_POSE_TEST:
        if (MessageApp_SetPoseTestEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_RECORD_STREAM:
        if (MessageApp_SetRecordStreamEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_DEBUG_TX:
        if (MessageApp_SetDebugTxEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_CLEAR_POSITION:
        Fusion_App_ResetPosition();
        ack_value = 0U;
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_ENC_DIAMETER:
        if (MessageApp_IsEncWheelDiameterValid(req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SaveEncWheelDiameterCfg((uint16_t)req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else
        {
          float radius_id1_mm;
          float radius_id2_mm;
          float wheel_angle_deg;
          float wheel_radius_mm;

          Encode_App_GetGeometry(&radius_id1_mm, &radius_id2_mm, &wheel_angle_deg);
          wheel_radius_mm = ((float)req.value) * 0.5f;
          Encode_App_SetGeometry(wheel_radius_mm, wheel_radius_mm, wheel_angle_deg);
          ack_value = req.value;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_TOF_MAX_HEIGHT:
        if (MessageApp_IsTofMaxHoldHeightValid(req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SaveTofMaxHoldHeightCfg((uint16_t)req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else
        {
          Lidar_App_SetMaxHoldHeightMm((uint16_t)req.value);
          ack_value = req.value;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_ENC_CALIB:
        if (req.arg0 == MESSAGE_APP_ENC_CALIB_START)
        {
          if (Encode_App_StartCalibration() == 0U)
          {
            ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          }
          else
          {
            g_enc_cal_last_active = 1U;
            ack_value = (uint32_t)MESSAGE_APP_ENC_CALIB_START;
          }
        }
        else if (req.arg0 == MESSAGE_APP_ENC_CALIB_CLEAR)
        {
          Encode_App_ClearCalibration();
          if (MessageApp_SaveEncCalibrationCfg(0U, 0, 0, 0, 0) == 0U)
          {
            ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          }
          else
          {
            g_enc_cal_last_active = 0U;
            ack_value = (uint32_t)MESSAGE_APP_ENC_CALIB_CLEAR;
          }
        }
        else
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE:
        if (MessageApp_SaveEncCalibrationUseCfg(req.arg0) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else
        {
          Encode_App_SetCalibrationUseEnable(req.arg0);
          ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_PLANE_DETECT:
        g_install_plane_detect_enable = (req.arg0 != 0U) ? 1U : 0U;
        g_plane_alert_latched = 0U;
        ack_value = (uint32_t)g_install_plane_detect_enable;
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE:
        g_install_plane_ignore = (req.arg0 != 0U) ? 1U : 0U;
        g_plane_alert_latched = 0U;
        ack_value = (uint32_t)g_install_plane_ignore;
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      default:
        MessageApp_SendAck(source, req.cmd, MESSAGE_APP_ACK_UNSUPPORTED, ack_arg0, ack_value);
        break;
    }
  }
  MessageApp_ProcessRuntimeAlerts();
}

void MessageApp_RequestMode(message_comm_mode_t target_mode, message_comm_src_t source)
{
  message_app_req_t req;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSwitchModeValid((uint8_t)target_mode) == 0U)
  {
    return;
  }

  if ((MessageApp_IsSourceValid((uint8_t)source) == 0U) ||
      (MessageApp_IsSwitchSourceValid((uint8_t)source) == 0U))
  {
    return;
  }

  req.op = MESSAGE_APP_REQ_OP_SET_MODE;
  req.source = (uint8_t)source;
  req.cmd = MESSAGE_APP_CMD_MODE_SWITCH;
  req.arg0 = (uint8_t)target_mode;
  req.value = (uint32_t)target_mode;

  MessageApp_EnqueueRequest(&req);
}

void MessageApp_OnUartRx(const uint8_t *data, uint16_t len)
{
  message_app_req_t req;

  if (MessageApp_ParseControlCommand(data, len, MESSAGE_SRC_UART, &req) != 0U)
  {
    MessageApp_EnqueueRequest(&req);
  }
}

void MessageApp_OnUsbRx(const uint8_t *data, uint16_t len)
{
  static uint8_t usb_rx_line[128];
  static uint16_t usb_rx_line_len = 0U;
  message_app_req_t req;
  uint16_t i;

  if ((data == NULL) || (len == 0U))
  {
    return;
  }

  if (MessageApp_ParseControlCommand(data, len, MESSAGE_SRC_USB, &req) != 0U)
  {
    MessageApp_StoreUsbRequest(&req);
    return;
  }

  for (i = 0U; i < len; i++)
  {
    uint8_t byte = data[i];

    if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n'))
    {
      if ((usb_rx_line_len > 0U) &&
          (MessageApp_ParseControlCommand(usb_rx_line, usb_rx_line_len, MESSAGE_SRC_USB, &req) != 0U))
      {
        MessageApp_StoreUsbRequest(&req);
      }
      usb_rx_line_len = 0U;
      continue;
    }

    if (usb_rx_line_len < (uint16_t)sizeof(usb_rx_line))
    {
      usb_rx_line[usb_rx_line_len++] = byte;
    }
    else
    {
      usb_rx_line_len = 0U;
    }
  }

  if ((usb_rx_line_len > 0U) &&
      (MessageApp_ParseControlCommand(usb_rx_line, usb_rx_line_len, MESSAGE_SRC_USB, &req) != 0U))
  {
    MessageApp_StoreUsbRequest(&req);
    usb_rx_line_len = 0U;
  }
}

void MessageApp_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  message_app_req_t req;

  if ((header == NULL) || (data == NULL))
  {
    return;
  }

  if (header->IdType != CAN_ID_STD)
  {
    return;
  }

  /*
    * ???????????????????
    * ???????????????????
   */

  if ((header->IdType == CAN_ID_STD) &&
      (header->Identifier == MESSAGE_APP_CAN_SWITCH_STDID) &&
      (header->DataLength >= 1U) &&
      (MessageApp_IsSwitchModeValid(data[0]) != 0U))
  {
    MessageApp_RequestMode((message_comm_mode_t)data[0], MESSAGE_SRC_CAN);
    return;
  }

  /*
    * ???????????????????
    * ???????????????????
    * ???????????????????
   */


  if ((header->Identifier == MESSAGE_APP_CAN_SWITCH_STDID) ||
      ((header->DataLength >= 8U) &&
       (data[0] == MESSAGE_APP_CMD_HEAD0) &&
       (data[1] == MESSAGE_APP_CMD_HEAD1) &&
       (data[7] == MESSAGE_APP_CMD_TAIL)))
  {
    if (MessageApp_ParseControlCommand(data, header->DataLength, MESSAGE_SRC_CAN, &req) != 0U)
    {
      MessageApp_EnqueueRequest(&req);
    }
  }
}

static void MessageApp_RecoverUart1(void)
{
  (void)HAL_UART_Abort(&huart1);
  __HAL_UART_CLEAR_PEFLAG(&huart1);
  __HAL_UART_CLEAR_FEFLAG(&huart1);
  __HAL_UART_CLEAR_NEFLAG(&huart1);
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  __HAL_UART_CLEAR_IDLEFLAG(&huart1);
  ClearUARTErrors(huart1.Instance);
}

static uint32_t MessageApp_GetUartTxTimeoutMs(uint16_t len, uint32_t timeout_ms)
{
  uint32_t baudrate = huart1.Init.BaudRate;
  uint32_t frame_time_ms;
  uint32_t min_timeout;

  if (baudrate == 0U)
  {
    baudrate = 115200U;
  }

  frame_time_ms = (((uint32_t)len * 10U * 1000U) + baudrate - 1U) / baudrate;
  min_timeout = frame_time_ms + 8U;

  if (min_timeout < 20U)
  {
    min_timeout = 20U;
  }

  if (timeout_ms == 0U)
  {
    return min_timeout;
  }

  return (timeout_ms > min_timeout) ? timeout_ms : min_timeout;
}
HAL_StatusTypeDef MessageApp_SendFrame(message_comm_mode_t mode,
                                       uint32_t can_std_id,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms)
{
  if ((MessageApp_IsModeValid((uint8_t)mode) == 0U) || (data == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  if (mode == MESSAGE_COMM_CAN)
  {
    CAN_TxHeaderTypeDef tx_header;
    CAN_HandleTypeDef *hcan = MessageApp_GetCommCanHandle();
    uint32_t mailbox = 0U;
    uint32_t start_tick = HAL_GetTick();

    if (len > 8U)
    {
      return HAL_ERROR;
    }

    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
      if ((timeout_ms != 0U) && ((HAL_GetTick() - start_tick) >= timeout_ms))
      {
        return HAL_TIMEOUT;
      }
    }

    tx_header.Identifier = (can_std_id != 0U) ? can_std_id : MESSAGE_APP_CAN_DATA_STDID;
        tx_header.IdType = CAN_ID_STD;
    tx_header.TxFrameType = CAN_RTR_DATA;
    tx_header.DataLength = (uint8_t)len;
    
    return HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data, &mailbox);
  }

  if (mode == MESSAGE_COMM_UART)
  {
    HAL_StatusTypeDef tx_ret;
    uint32_t tx_timeout = MessageApp_GetUartTxTimeoutMs(len, timeout_ms);
    g_message_uart_tx_try_cnt++;
    g_message_uart_tx_last_len = len;
    tx_ret = HAL_UART_Transmit(&huart1, (uint8_t *)data, len, tx_timeout);
    g_message_uart_tx_last_ret = (int32_t)tx_ret;

    if (tx_ret == HAL_OK)
    {
      g_message_uart_tx_ok_cnt++;
    }
    else
    {
      g_message_uart_tx_fail_cnt++;
      MessageApp_RecoverUart1();
    }

    return tx_ret;
  }

  if (mode == MESSAGE_COMM_USB)
  {
#if (APP_CLOCK_FORCE_HSI != 0U)
    return HAL_ERROR;
#else
    uint32_t start_tick = HAL_GetTick();

    while (1)
    {
      uint8_t usb_ret = CDC_Transmit_FS((uint8_t *)data, len);
      if (usb_ret == USBD_OK)
      {
        return HAL_OK;
      }

      if (usb_ret != USBD_BUSY)
      {
        return HAL_ERROR;
      }

      if ((timeout_ms != 0U) && ((HAL_GetTick() - start_tick) >= timeout_ms))
      {
        return HAL_TIMEOUT;
      }

      HAL_Delay(MESSAGE_APP_USB_TX_RETRY_MS);
    }
#endif
  }

  return HAL_ERROR;
}

HAL_StatusTypeDef MessageApp_SendCurrentFrame(uint32_t can_std_id,
                                              const uint8_t *data,
                                              uint16_t len,
                                              uint32_t timeout_ms)
{
  MessageApp_LoadBootModeInternal();
  return MessageApp_SendFrame(g_active_mode, can_std_id, data, len, timeout_ms);
}

/**
  * ???????????????????
 *
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan == NULL)
  {
    return;
  }

  BSP_CAN_OnRxCallback(hcan);

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
  {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};
    uint8_t route_comm;
    uint8_t route_imu;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
      break;
    }

    BSP_CAN_OnRxFrame(hcan, &rx_header);

    /*
     * Route by configurable CAN mapping.
     * If COMM and IMU are mapped to same CAN instance,
     * dispatch to both handlers to keep compatibility.
     */
    route_comm = (hcan->Instance == MessageApp_GetCommCanHandle()->Instance) ? 1U : 0U;
    route_imu = (hcan->Instance == MessageApp_GetImuCanHandle()->Instance) ? 1U : 0U;

    if (route_comm != 0U)
    {
      MessageApp_OnCanRx(&rx_header, rx_data);
    }

    if (route_imu != 0U)
    {
      IMU_App_OnCanRx(&rx_header, rx_data);
    }
  }
}

void MessageApp_DefaultTask(void *argument)
{
  uint32_t last_hb = g_message_task_heartbeat;
  uint32_t stagnant_ticks = 0U;
  uint32_t last_sample_tick;
  uint32_t last_idle_runtime;
  uint32_t last_total_runtime;

  (void)argument;

  last_sample_tick = osKernelGetTickCount();
  last_idle_runtime = ulTaskGetIdleRunTimeCounter();
  last_total_runtime = App_RtosGetRunTimeCounterValue();
  g_rtos_idle_runtime_counter = last_idle_runtime;
  g_rtos_total_runtime_counter = last_total_runtime;
  g_rtos_runtime_sample_tick = last_sample_tick;

  for (;;)
  {
    uint32_t now_tick = osKernelGetTickCount();

    g_rtos_heap_free_bytes = (uint32_t)xPortGetFreeHeapSize();
    g_rtos_heap_min_ever_free_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();

    if (g_message_task_heartbeat == last_hb)
    {
      stagnant_ticks++;
    }
    else
    {
      last_hb = g_message_task_heartbeat;
      stagnant_ticks = 0U;
    }

    if ((now_tick - last_sample_tick) >= 1000U)
    {
      uint32_t idle_runtime_now = ulTaskGetIdleRunTimeCounter();
      uint32_t total_runtime_now = App_RtosGetRunTimeCounterValue();
      uint32_t idle_runtime_delta = idle_runtime_now - last_idle_runtime;
      uint32_t total_runtime_delta = total_runtime_now - last_total_runtime;
      uint32_t idle_permille = 0U;

      g_rtos_idle_runtime_counter = idle_runtime_now;
      g_rtos_total_runtime_counter = total_runtime_now;
      g_rtos_runtime_sample_tick = now_tick;

      if (total_runtime_delta != 0U)
      {
        uint64_t idle_scaled = ((uint64_t)idle_runtime_delta * 1000ULL) / (uint64_t)total_runtime_delta;
        if (idle_scaled > 1000ULL)
        {
          idle_scaled = 1000ULL;
        }
        idle_permille = (uint32_t)idle_scaled;
      }

      g_rtos_cpu_idle_permille = idle_permille;
      g_rtos_cpu_load_permille = 1000U - idle_permille;

      last_sample_tick = now_tick;
      last_idle_runtime = idle_runtime_now;
      last_total_runtime = total_runtime_now;
    }

    if (stagnant_ticks >= 100U)
    {
      (void)Rcv_DealData();
      MessageApp_Process();
      stagnant_ticks = 0U;
    }

    osDelay(1);
  }
}

void MessageApp_Task(void *argument)
{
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

  (void)argument;

  g_message_task_entry_cnt++;
  MessageApp_Init();
  Uart1_RxStart();
  g_message_task_init_done = 1U;

  send_time_ms = MessageApp_GetSendTimeMs();
  if ((send_time_ms < MESSAGE_APP_SEND_TIME_MIN_MS) ||
      (send_time_ms > MESSAGE_APP_SEND_TIME_MAX_MS))
  {
    send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  }

  telemetry_enable_tick = osKernelGetTickCount() + 1000U;

  for (;;)
  {
    g_message_task_heartbeat++;
    g_message_task_last_tick = osKernelGetTickCount();

    {
      uint32_t now_tick = osKernelGetTickCount();

      (void)Rcv_DealData();
      MessageApp_Process();

      if ((telemetry_started == 0U) && ((int32_t)(now_tick - telemetry_enable_tick) >= 0))
      {
        telemetry_started = 1U;
        last_send_tick = now_tick - send_time_ms;
      }

      if ((telemetry_started != 0U) && ((now_tick - last_send_tick) >= send_time_ms))
      {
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
          float vofa_tof_raw_mm;
          float vofa_tof_valid_f32;
          float vofa_slip_x_f32;
          float vofa_slip_y_f32;
          float vofa_enc_vx_mms;
          float vofa_enc_vy_mms;
          float vofa_imu_vx_mms;
          float vofa_imu_vy_mms;
          uint8_t vofa_frame[56];
          uint16_t vofa_frame_len;
#if (APP_ENCODER_TEXT_DEBUG_ENABLE != 0U)
          char encoder_debug_text[640];
          int32_t encoder_debug_text_len;
#endif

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
          if ((fusion_state.slip_x_active != 0U) ||
              (fusion_state.slip_y_active != 0U))
          {
            vofa_status_f32 += 2.0f;
          }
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
          (void)memcpy(&vofa_frame[20], &vofa_tof_raw_mm, sizeof(float));
          (void)memcpy(&vofa_frame[24], &vofa_tof_valid_f32, sizeof(float));
          (void)memcpy(&vofa_frame[28], &vofa_slip_x_f32, sizeof(float));
          (void)memcpy(&vofa_frame[32], &vofa_slip_y_f32, sizeof(float));
          (void)memcpy(&vofa_frame[36], &vofa_enc_vx_mms, sizeof(float));
          (void)memcpy(&vofa_frame[40], &vofa_enc_vy_mms, sizeof(float));
          (void)memcpy(&vofa_frame[44], &vofa_imu_vx_mms, sizeof(float));
          (void)memcpy(&vofa_frame[48], &vofa_imu_vy_mms, sizeof(float));
          vofa_frame[52] = 0x00U;
          vofa_frame[53] = 0x00U;
          vofa_frame[54] = 0x80U;
          vofa_frame[55] = 0x7FU;
          if (g_debug_tx_enable != 0U)
          {
            vofa_frame_len = (uint16_t)sizeof(vofa_frame);
          }
          else
          {
            vofa_frame[20] = 0x00U;
            vofa_frame[21] = 0x00U;
            vofa_frame[22] = 0x80U;
            vofa_frame[23] = 0x7FU;
            vofa_frame_len = 24U;
          }
          active_mode = MessageApp_GetActiveMode();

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
                                              vofa_frame_len,
                                              5U);
          }

#if (APP_CLOCK_FORCE_HSI == 0U)
          if (active_mode != MESSAGE_COMM_USB)
          {
            (void)MessageApp_SendFrame(MESSAGE_COMM_USB,
                                       0U,
                                       vofa_frame,
                                       vofa_frame_len,
                                       5U);
          }
#endif

#if (APP_ENCODER_TEXT_DEBUG_ENABLE != 0U)
          encoder_debug_text_len = snprintf(
                                     encoder_debug_text,
                                     sizeof(encoder_debug_text),
                                     "ENC1_ANG=%u,ENC2_ANG=%u,TOT1=%ld,TOT2=%ld,CIR1=%ld,CIR2=%ld,D1=%ld,D2=%ld,DR1=%ld,DR2=%ld,RJ1=%lu,RJ2=%lu,EPX=%ld,EPY=%ld,RAW1=0x%04X,RAW2=0x%04X,VAL1=%u,VAL2=%u,AGC1=%u,AGC2=%u,MAG1=%u,MAG2=%u,LOCK=%u,LCNT=%lu,UCNT=%lu,TOF_RAW=%u,TOF_FIL=%.1f,TOF_OK=%u,TOF_CNT=%lu,TOF_RDY=%u,TOF_INIT=%u,TOF_ID=0x%04X,TOF_ST=0x%02X,TOF_RST=%lu,I2C_N=%u,I2C_A=0x%02X,AX=%.3f,AY=%.3f,AZ=%.3f\r\n",
                                     (unsigned int)magEncoder[0].angle,
                                     (unsigned int)magEncoder[1].angle,
                                     (long)magEncoder[0].total_angle,
                                     (long)magEncoder[1].total_angle,
                                     (long)magEncoder[0].circle,
                                     (long)magEncoder[1].circle,
                                     (long)encode_state.raw_delta_cnt_id1,
                                     (long)encode_state.raw_delta_cnt_id2,
                                     (long)magEncoderDiag[0].last_delta_raw,
                                     (long)magEncoderDiag[1].last_delta_raw,
                                     (unsigned long)magEncoderDiag[0].delta_reject_count,
                                     (unsigned long)magEncoderDiag[1].delta_reject_count,
                                     (long)encode_state.pos_world_x_mm,
                                     (long)encode_state.pos_world_y_mm,
                                     (unsigned int)magEncoderDiag[0].last_angle_raw_word,
                                     (unsigned int)magEncoderDiag[1].last_angle_raw_word,
                                     (unsigned int)magEncoderDiag[0].angle_valid,
                                     (unsigned int)magEncoderDiag[1].angle_valid,
                                     (unsigned int)magEncoderDiag[0].agc_value,
                                     (unsigned int)magEncoderDiag[1].agc_value,
                                     (unsigned int)magEncoderDiag[0].mag_value,
                                     (unsigned int)magEncoderDiag[1].mag_value,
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
                                       vofa_frame_len,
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

        last_send_tick = now_tick;
      }
    }

    osDelay(1);
  }
}
