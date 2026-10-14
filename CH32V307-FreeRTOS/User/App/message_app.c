#include "message_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

#include "app_build_config.h"
#include "board_native.h"

#include "usbd_cdc_if.h"
#include "IMU_app.h"
#include "fusion_app.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "yb_imu.h"
#include "bsp_flash.h"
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
volatile uint32_t g_message_mcu_reboot_req_count = 0U;
volatile uint32_t g_message_mcu_reboot_block_count = 0U;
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

#define MESSAGE_TELEMETRY_FRAME_LEN          (38U)
#define MESSAGE_TELEMETRY_VERSION            (0x02U)
#define MESSAGE_TELEMETRY_TYPE_ODOMETRY      (0x01U)
#define MESSAGE_TELEMETRY_PAYLOAD_LEN        (30U)
#define MESSAGE_TELEMETRY_POSITION_SCALE     (100U)      /* mm * 100 */
#define MESSAGE_TELEMETRY_YAW_SCALE          (1000U)  /* deg * 1e6 */
#define MESSAGE_TELEMETRY_VELOCITY_SCALE     (1000U)  /* mm/s * 1e6 */
#define MESSAGE_TELEMETRY_ACCEL_SCALE        (1000U)  /* mm/s^2 * 1e6 */

#define MESSAGE_PROTOCOL_V2_HEAD0            (0xAAU)
#define MESSAGE_PROTOCOL_V2_HEAD1            (0x55U)
#define MESSAGE_PROTOCOL_V2_VERSION          (0x02U)
#define MESSAGE_PROTOCOL_V2_TYPE_COMMAND     (0x10U)
#define MESSAGE_PROTOCOL_V2_TYPE_ACK         (0x11U)
#define MESSAGE_PROTOCOL_V2_TYPE_STATUS      (0x12U)
#define MESSAGE_PROTOCOL_V2_COMMAND_PAYLOAD  (7U)
#define MESSAGE_PROTOCOL_V2_ACK_PAYLOAD      (8U)
#define MESSAGE_PROTOCOL_V2_STATUS_PAYLOAD   (53U)
#define MESSAGE_PROTOCOL_V2_COMMAND_LEN      (15U)
#define MESSAGE_PROTOCOL_V2_ACK_LEN          (16U)
#define MESSAGE_PROTOCOL_V2_STATUS_LEN       (61U)
#define MESSAGE_PROTOCOL_V2_TAIL             (0xA5U)

static uint16_t MessageApp_Crc16CcittFalse(const uint8_t *data, uint16_t len)
{
  uint16_t i;
  uint8_t bit;
  uint16_t crc = 0xFFFFU;

  if (data == NULL)
  {
    return 0U;
  }

  for (i = 0U; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8U);
    for (bit = 0U; bit < 8U; bit++)
    {
      crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
    }
  }

  return crc;
}

static int32_t MessageApp_QuantizeFloat(const float *value_ptr, uint32_t scale)
{
  float value;
  float scaled;

  if (value_ptr == NULL)
  {
    return 0;
  }
  value = *value_ptr;

  /* Comparisons also reject NaN; bounds reject infinities before casting. */
  if ((value != value) ||
      (value > 3.0e30f) || (value < -3.0e30f) ||
      (scale > 3000000000UL))
  {
    return 0;
  }

  scaled = value * (float)scale;

  if ((scaled != scaled) || (scaled >= 2147483000.0f))
  {
    return 2147483647;
  }
  if (scaled <= -2147483000.0f)
  {
    return (-2147483647 - 1);
  }

  return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void MessageApp_PutU16Le(uint8_t *dst, uint16_t value)
{
  dst[0] = (uint8_t)(value & 0xFFU);
  dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void MessageApp_PutI32Le(uint8_t *dst, int32_t value)
{
  uint32_t raw = (uint32_t)value;
  dst[0] = (uint8_t)(raw & 0xFFU);
  dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
  dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
  dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

static void MessageApp_PutU32Le(uint8_t *dst, uint32_t value)
{
  dst[0] = (uint8_t)(value & 0xFFU);
  dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
  dst[2] = (uint8_t)((value >> 16U) & 0xFFU);
  dst[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static uint32_t MessageApp_GetU32Le(const uint8_t *src)
{
  return ((uint32_t)src[0]) |
         ((uint32_t)src[1] << 8U) |
         ((uint32_t)src[2] << 16U) |
         ((uint32_t)src[3] << 24U);
}
extern int Rcv_DealData(void);
extern void Uart1_RxStart(void);
extern volatile int32_t g_task_create_ret_imu;
extern volatile int32_t g_task_create_ret_encode;
extern volatile int32_t g_task_create_ret_fusion;
extern volatile int32_t g_task_create_ret_message;
extern volatile int32_t g_task_create_ret_background;
extern volatile uint32_t g_encode_task_delay_before_tick;
extern volatile uint32_t g_encode_task_delay_after_tick;
extern volatile uint32_t g_encode_task_delay_zero_delta_count;
extern volatile uint32_t g_encode_task_forced_yield_count;
extern volatile uint32_t g_encode_diag_imu_task_state;
extern volatile uint32_t g_encode_diag_fusion_task_state;
extern volatile uint32_t g_encode_diag_message_task_state;

/*
  * ???????????????????
 *
  * ???????????????????
 * 1. 统一锟斤拷锟斤拷 USB / UART / CAN 锟秸碉拷锟侥匡拷锟斤拷锟斤拷锟筋；
 * 2. 锟斤拷通锟脚诧拷锟斤拷锟斤拷锟铰控诧拷锟斤拷锟斤拷锟斤拷锟斤拷写锟斤拷 Flash锟斤拷锟斤拷证锟斤拷绮伙拷锟斤拷锟?
  * ???????????????????
 */

/* ??????????????????? */
#define MESSAGE_APP_CFG_ADDR_START      BSP_FLASH_START_ADDR
#define MESSAGE_APP_CFG_ADDR_END        (BSP_FLASH_END_ADDR + 1U)

/* ??????????????????? */
#define MESSAGE_APP_CFG_FLASH_SECTOR    (FLASH_SECTOR_7)

/* ??????????????????? */
#define MESSAGE_APP_CFG_MAGIC           (0x4D534750U) /* "MSGP" */

/* ??????????????????? */
#define MESSAGE_APP_REQ_QUEUE_LEN       (8U)

/* ??????????????????? */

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
#define MESSAGE_APP_CFG_TAG_UART1_FORCE  (0x5A65U << 16)
#define MESSAGE_APP_CFG_TAG_POSE_TEST    (0x5A66U << 16)
#define MESSAGE_APP_CFG_TAG_DEBUG_TX     (0x5A67U << 16)
#define MESSAGE_APP_CFG_TAG_PLANE_FLAGS  (0x5A68U << 16)
#define MESSAGE_APP_CFG_TAG_MASK        (0xFFFF0000U)
#define MESSAGE_APP_CFG_VALUE_MASK      (0x0000FFFFU)

/* ??????????????????? */
#define MESSAGE_APP_CMD_COMM_ENABLE           (0x01U)
#define MESSAGE_APP_CMD_MODE_SWITCH           (0x02U) /* Reserved: UART-only build */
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
#define MESSAGE_APP_REQ_OP_UNSUPPORTED        (0xFFU)

#define MESSAGE_APP_ALERT_ID_PLANE_UNEVEN     (0x01U)
#define MESSAGE_APP_ALERT_ID_TOF_OVERHEIGHT   (0x02U)

#define MESSAGE_APP_INSTALL_PLANE_WARN_DEG    (APP_INSTALL_PLANE_WARN_DEG)
#define MESSAGE_APP_INSTALL_PLANE_RELEASE_DEG (APP_INSTALL_PLANE_RELEASE_DEG)

/* ??????????????????? */
#define MESSAGE_APP_MCU_REBOOT_DELAY_MS       (20U)

/* ??????????????????? */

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
  uint16_t sequence;
  uint8_t protocol_version;
  uint8_t reserved;
} message_app_req_t;

/* ??????????????????? */
static QueueHandle_t g_req_queue = NULL;

/* ??????????????????? */
static uint8_t g_cfg_loaded = 0U;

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
static uint8_t g_enc_cal_use_enable_cfg = APP_ENCODE_CAL_USE_DEFAULT;

/*
  * ???????????????????
 * 锟斤拷些锟斤拷锟斤拷锟斤拷要锟斤拷锟斤拷锟节碉拷锟斤拷锟斤拷锟斤拷确锟较ｏ拷
 * 1. 锟角凤拷锟斤拷某锟斤拷怨锟斤拷锟?ACK 锟斤拷遥锟解；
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
static uint8_t g_plane_alert_latched = 0U;
static uint8_t g_tof_overheight_alert_latched = 0U;
static uint8_t g_enc_cal_last_active = 0U;
static uint8_t g_enc_cal_last_state = ENCODE_APP_CAL_STATE_IDLE;

/* ??????????????????? */
static void MessageApp_LoadConfigInternal(void);
static app_status_t MessageApp_SendUartFrame(const uint8_t *data,
                                                   uint16_t len,
                                                   uint32_t timeout_ms);
static uint8_t MessageApp_AppendCfgWordNoReload(uint32_t cfg_word);
static uint8_t MessageApp_RebuildCfgLogAndAppend(uint32_t cfg_word);
static uint8_t MessageApp_SaveEncCalibrationCfg(uint8_t valid_mask,
                                                int16_t sin1_cnt,
                                                int16_t cos1_cnt,
                                                int16_t sin2_cnt,
                                                int16_t cos2_cnt);
static uint8_t MessageApp_SaveEncCalibrationUseCfg(uint8_t enable);


/* ===== Validation Helpers / 锟斤拷锟斤拷校锟介辅锟斤拷 ===== */

/* ??????????????????? */
/* ??????????????????? */
static uint8_t MessageApp_IsSourceValid(uint8_t source)
{
  return (source == (uint8_t)MESSAGE_SRC_UART) ? 1U : 0U;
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

  (void)MessageApp_SendUartFrame((const uint8_t *)text, len, 30U);
}

static void MessageApp_SendPlaneAlert(float tilt_deg)
{
  char text[128];
  int len;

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
/* ===== Config Word Encoding/Decoding / 锟斤拷锟斤拷锟街憋拷锟斤拷锟?===== */

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_IsLegacyModeCfgWord(uint32_t cfg_word)
{
  if ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != 0U)
  {
    return 0U;
  }

  return ((cfg_word >= 1U) && (cfg_word <= 3U)) ? 1U : 0U;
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

static uint8_t MessageApp_DecodeBoolCfgWord(uint32_t cfg_word, uint32_t tag, uint8_t *enable)
{
  uint32_t value;

  if ((enable == NULL) || ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != tag))
  {
    return 0U;
  }

  value = cfg_word & MESSAGE_APP_CFG_VALUE_MASK;
  if (value > 1U)
  {
    return 0U;
  }

  *enable = (uint8_t)value;
  return 1U;
}

static uint32_t MessageApp_EncodeBoolCfgWord(uint32_t tag, uint8_t enable)
{
  return tag | ((uint32_t)(enable != 0U) & 0x0001U);
}

static uint8_t MessageApp_DecodePlaneFlagsCfgWord(uint32_t cfg_word,
                                                   uint8_t *detect_enable,
                                                   uint8_t *ignore)
{
  uint32_t value;

  if ((detect_enable == NULL) || (ignore == NULL) ||
      ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != MESSAGE_APP_CFG_TAG_PLANE_FLAGS))
  {
    return 0U;
  }

  value = cfg_word & MESSAGE_APP_CFG_VALUE_MASK;
  if ((value & ~0x0003U) != 0U)
  {
    return 0U;
  }

  *detect_enable = (uint8_t)(value & 0x01U);
  *ignore = (uint8_t)((value >> 1U) & 0x01U);
  return 1U;
}

static uint32_t MessageApp_EncodePlaneFlagsCfgWord(uint8_t detect_enable, uint8_t ignore)
{
  return MESSAGE_APP_CFG_TAG_PLANE_FLAGS |
         ((uint32_t)(detect_enable != 0U)) |
         ((uint32_t)(ignore != 0U) << 1U);
}

/* ===== Parsing Helpers / 锟斤拷锟斤拷锟斤拷锟斤拷 ===== */

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_DecodeV2Command(uint8_t cmd,
                                          uint32_t value,
                                          message_app_req_t *out_req)
{
  out_req->cmd = cmd;
  out_req->value = value;

  switch (cmd)
  {
    case MESSAGE_APP_CMD_COMM_ENABLE:
      out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_MODE_SWITCH:
      out_req->op = MESSAGE_APP_REQ_OP_UNSUPPORTED;
      break;
    case MESSAGE_APP_CMD_SEND_TIME:
      out_req->op = MESSAGE_APP_REQ_OP_SET_SEND_TIME;
      break;
    case MESSAGE_APP_CMD_IMU_TEMP_CTRL:
      out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
      out_req->arg0 = ((value & 0x80000000UL) != 0U) ? 1U : 0U;
      out_req->value = value & 0x0000FFFFUL;
      break;
    case MESSAGE_APP_CMD_GET_STATUS:
      out_req->op = MESSAGE_APP_REQ_OP_GET_STATUS;
      break;
    case MESSAGE_APP_CMD_IMU_CALIB:
      out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
      out_req->arg0 = (uint8_t)value;
      break;
    case MESSAGE_APP_CMD_IMU_REBOOT:
      out_req->op = MESSAGE_APP_REQ_OP_IMU_REBOOT;
      break;
    case MESSAGE_APP_CMD_IMU_SAVE_PARAM:
      out_req->op = MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM;
      break;
    case MESSAGE_APP_CMD_MCU_REBOOT:
      out_req->op = MESSAGE_APP_REQ_OP_MCU_REBOOT;
      break;
    case MESSAGE_APP_CMD_UART1_FORCE_TX:
      out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_POSE_TEST:
      out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_RECORD_START:
      out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
      out_req->arg0 = 1U;
      out_req->value = 1U;
      break;
    case MESSAGE_APP_CMD_RECORD_STOP:
      out_req->op = MESSAGE_APP_REQ_OP_SET_RECORD_STREAM;
      out_req->arg0 = 0U;
      out_req->value = 0U;
      break;
    case MESSAGE_APP_CMD_POS_CLEAR:
      out_req->op = MESSAGE_APP_REQ_OP_CLEAR_POSITION;
      out_req->value = 0U;
      break;
    case MESSAGE_APP_CMD_ENC_WHEEL_DIAMETER:
      out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_DIAMETER;
      break;
    case MESSAGE_APP_CMD_TOF_MAX_HOLD_HEIGHT:
      out_req->op = MESSAGE_APP_REQ_OP_SET_TOF_MAX_HEIGHT;
      break;
    case MESSAGE_APP_CMD_PLANE_DETECT_ENABLE:
      out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_DETECT;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_PLANE_IGNORE:
      out_req->op = MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_ENC_CALIB:
      out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CALIB;
      out_req->arg0 = (uint8_t)value;
      break;
    case MESSAGE_APP_CMD_ENC_CAL_USE:
      out_req->op = MESSAGE_APP_REQ_OP_SET_ENC_CAL_USE;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    case MESSAGE_APP_CMD_DEBUG_TX:
      out_req->op = MESSAGE_APP_REQ_OP_SET_DEBUG_TX;
      out_req->arg0 = (value != 0U) ? 1U : 0U;
      break;
    default:
      out_req->op = 0U;
      break;
  }
  return 1U;
}

static uint8_t MessageApp_ParseControlCommand(const uint8_t *data,
                                              uint16_t len,
                                              message_comm_src_t source,
                                              message_app_req_t *out_req)
{
  uint16_t received_crc;
  uint16_t calculated_crc;

  if ((data == NULL) || (out_req == NULL) ||
      (len != MESSAGE_PROTOCOL_V2_COMMAND_LEN))
  {
    return 0U;
  }

  if ((data[0] != MESSAGE_PROTOCOL_V2_HEAD0) ||
      (data[1] != MESSAGE_PROTOCOL_V2_HEAD1) ||
      (data[2] != MESSAGE_PROTOCOL_V2_VERSION) ||
      (data[3] != MESSAGE_PROTOCOL_V2_TYPE_COMMAND) ||
      (data[4] != MESSAGE_PROTOCOL_V2_COMMAND_PAYLOAD) ||
      (data[14] != MESSAGE_PROTOCOL_V2_TAIL))
  {
    return 0U;
  }

  received_crc = (uint16_t)data[12] | ((uint16_t)data[13] << 8U);
  calculated_crc = MessageApp_Crc16CcittFalse(&data[2], 10U);
  if (received_crc != calculated_crc)
  {
    return 0U;
  }

  out_req->op = 0U;
  out_req->source = (uint8_t)source;
  out_req->cmd = 0U;
  out_req->arg0 = 0U;
  out_req->value = 0U;
  out_req->sequence = (uint16_t)data[5] | ((uint16_t)data[6] << 8U);
  out_req->protocol_version = MESSAGE_PROTOCOL_V2_VERSION;
  out_req->reserved = 0U;

  return MessageApp_DecodeV2Command(data[7], MessageApp_GetU32Le(&data[8]), out_req);
}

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
    g_early_req.sequence = req->sequence;
    g_early_req.protocol_version = req->protocol_version;
    g_early_req.reserved = req->reserved;
    g_early_req_valid = 1U;
    return;
  }

  (void)xQueueSend(g_req_queue, req, 0U);
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_RecordIsErased(const message_app_cfg_record_t *record)
{
  return ((BSP_FLASH_IsWordErased(record->cfg_word) != 0U) &&
          (BSP_FLASH_IsWordErased(record->cfg_word_inv) != 0U) &&
          (BSP_FLASH_IsWordErased(record->seq) != 0U) &&
          (BSP_FLASH_IsWordErased(record->magic) != 0U));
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
  uint8_t bool_tmp;
  uint8_t plane_detect_tmp;
  uint8_t plane_ignore_tmp;
  int16_t enc_cal_coeff_tmp;

  if (record->magic != MESSAGE_APP_CFG_MAGIC)
  {
    return 0U;
  }

  if ((record->cfg_word ^ record->cfg_word_inv) != 0xFFFFFFFFU)
  {
    return 0U;
  }

  if (MessageApp_IsLegacyModeCfgWord(record->cfg_word) != 0U)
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

  if ((MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_UART1_FORCE, &bool_tmp) != 0U) ||
      (MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_POSE_TEST, &bool_tmp) != 0U) ||
      (MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_DEBUG_TX, &bool_tmp) != 0U) ||
      (MessageApp_DecodePlaneFlagsCfgWord(record->cfg_word, &plane_detect_tmp, &plane_ignore_tmp) != 0U))
  {
    return 1U;
  }

  return 0U;
}

/**
  * ???????????????????
 *
 */
/**
  * ???????????????????
  * ???????????????????
 * - Reads append-only records and keeps latest valid values.
  * ???????????????????
 *
 */
static void MessageApp_LoadConfigInternal(void)
{
  uint32_t addr;
  uint8_t found_empty = 0U;
  uint32_t last_send_time = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  uint8_t last_tx_enable = 1U;
  uint8_t last_imu_temp_enable = 0U;
  uint16_t last_imu_temp_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  uint16_t last_enc_wheel_diameter_mm = (uint16_t)ENCODE_APP_WHEEL_DIAMETER_MM;
  uint16_t last_tof_max_hold_height_mm = 150U;
  uint8_t last_enc_cal_valid_mask = 0U;
  int16_t last_enc_cal_sin_cnt[2] = {0, 0};
  int16_t last_enc_cal_cos_cnt[2] = {0, 0};
  uint8_t last_enc_cal_use_enable = APP_ENCODE_CAL_USE_DEFAULT;
  uint8_t last_uart1_force_tx = 0U;
  uint8_t last_pose_test = 0U;
  uint8_t last_debug_tx = 0U;
  uint8_t last_plane_detect = APP_INSTALL_PLANE_DETECT_ENABLE;
  uint8_t last_plane_ignore = 0U;

  if (g_cfg_loaded != 0U)
  {
    return;
  }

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
  g_enc_cal_use_enable_cfg = APP_ENCODE_CAL_USE_DEFAULT;
  g_uart1_always_tx_enable = 0U;
  g_pose_test_enable = 0U;
  g_debug_tx_enable = 0U;
  g_install_plane_detect_enable = APP_INSTALL_PLANE_DETECT_ENABLE;
  g_install_plane_ignore = 0U;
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

    if (MessageApp_IsLegacyModeCfgWord(record->cfg_word) != 0U)
    {
      /* Legacy mode record: ignored in the UART-only build. */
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
    else if (MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_UART1_FORCE, &last_uart1_force_tx) != 0U)
    {
    }
    else if (MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_POSE_TEST, &last_pose_test) != 0U)
    {
    }
    else if (MessageApp_DecodeBoolCfgWord(record->cfg_word, MESSAGE_APP_CFG_TAG_DEBUG_TX, &last_debug_tx) != 0U)
    {
    }
    else if (MessageApp_DecodePlaneFlagsCfgWord(record->cfg_word, &last_plane_detect, &last_plane_ignore) != 0U)
    {
    }

    g_cfg_seq = record->seq;
    g_cfg_next_addr = addr + (uint32_t)sizeof(message_app_cfg_record_t);
  }

  if ((found_empty == 0U) && (g_cfg_next_addr >= MESSAGE_APP_CFG_ADDR_END))
  {
    g_cfg_writable = 0U;
  }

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
  g_uart1_always_tx_enable = last_uart1_force_tx;
  g_pose_test_enable = last_pose_test;
  g_debug_tx_enable = last_debug_tx;
  g_install_plane_detect_enable = last_plane_detect;
  g_install_plane_ignore = last_plane_ignore;
  g_cfg_loaded = 1U;
}

/**
  * ???????????????????
 *
 */
static uint8_t MessageApp_WriteWord(uint32_t addr, uint32_t data)
{
  if (BSP_FLASH_WriteWord(addr, data) != APP_OK)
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

  if ((BSP_FLASH_IsWordErased(*((volatile uint32_t *)(g_cfg_next_addr + 0U))) == 0U) ||
      (BSP_FLASH_IsWordErased(*((volatile uint32_t *)(g_cfg_next_addr + 4U))) == 0U) ||
      (BSP_FLASH_IsWordErased(*((volatile uint32_t *)(g_cfg_next_addr + 8U))) == 0U) ||
      (BSP_FLASH_IsWordErased(*((volatile uint32_t *)(g_cfg_next_addr + 12U))) == 0U))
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
  if (BSP_FLASH_EraseByAddr(MESSAGE_APP_CFG_ADDR_START, MESSAGE_APP_CFG_ADDR_END - 1U) != APP_OK)
  {
    return 0U;
  }

  if (BSP_FLASH_IsWordErased(BSP_FLASH_ReadWord(MESSAGE_APP_CFG_ADDR_START)) == 0U)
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
  uint32_t cached_uart1_force_word = MessageApp_EncodeBoolCfgWord(MESSAGE_APP_CFG_TAG_UART1_FORCE, g_uart1_always_tx_enable);
  uint32_t cached_pose_test_word = MessageApp_EncodeBoolCfgWord(MESSAGE_APP_CFG_TAG_POSE_TEST, g_pose_test_enable);
  uint32_t cached_debug_tx_word = MessageApp_EncodeBoolCfgWord(MESSAGE_APP_CFG_TAG_DEBUG_TX, g_debug_tx_enable);
  uint32_t cached_plane_flags_word = MessageApp_EncodePlaneFlagsCfgWord(g_install_plane_detect_enable, g_install_plane_ignore);

  if (MessageApp_EraseCfgSector() == 0U)
  {
    return 0U;
  }

  g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
  g_cfg_seq = 0U;
  g_cfg_writable = 1U;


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

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal_valid_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_enc_cal_use_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_uart1_force_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_pose_test_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_debug_tx_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_plane_flags_word) == 0U)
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

  MessageApp_LoadConfigInternal();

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
static app_status_t MessageApp_SaveBoolCfg(uint32_t tag, uint8_t *state, uint8_t enable)
{
  uint8_t normalized = (enable != 0U) ? 1U : 0U;

  if (state == NULL)
  {
    return APP_ERROR;
  }

  MessageApp_LoadConfigInternal();
  if (*state == normalized)
  {
    return APP_OK;
  }

  if (MessageApp_SaveCfgWord(MessageApp_EncodeBoolCfgWord(tag, normalized)) == 0U)
  {
    return APP_ERROR;
  }

  *state = normalized;
  return APP_OK;
}

static app_status_t MessageApp_SavePlaneFlagsCfg(uint8_t detect_enable, uint8_t ignore)
{
  uint8_t normalized_detect = (detect_enable != 0U) ? 1U : 0U;
  uint8_t normalized_ignore = (ignore != 0U) ? 1U : 0U;

  MessageApp_LoadConfigInternal();
  if ((g_install_plane_detect_enable == normalized_detect) &&
      (g_install_plane_ignore == normalized_ignore))
  {
    return APP_OK;
  }

  if (MessageApp_SaveCfgWord(MessageApp_EncodePlaneFlagsCfgWord(normalized_detect,
                                                                 normalized_ignore)) == 0U)
  {
    return APP_ERROR;
  }

  g_install_plane_detect_enable = normalized_detect;
  g_install_plane_ignore = normalized_ignore;
  return APP_OK;
}

/**
  * Configuration output is fixed to UART.
 *
 */
static uint8_t MessageApp_SaveTxEnable(uint8_t enable)
{
  uint8_t normalized = (enable != 0U) ? 1U : 0U;
  uint8_t ok;

  MessageApp_LoadConfigInternal();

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

static app_status_t MessageApp_SetRecordStreamEnable(uint8_t enable)
{
  g_tx_enable_runtime = (enable != 0U) ? 1U : 0U;
  return APP_OK;
}

static app_status_t MessageApp_SetDebugTxEnable(uint8_t enable)
{
  return MessageApp_SaveBoolCfg(MESSAGE_APP_CFG_TAG_DEBUG_TX,
                                &g_debug_tx_enable,
                                enable);
}

static uint8_t MessageApp_SaveEncWheelDiameterCfg(uint16_t diameter_mm)
{
  MessageApp_LoadConfigInternal();

  if (MessageApp_IsEncWheelDiameterValid(diameter_mm) == 0U)
  {
    return 0U;
  }

  if (diameter_mm == g_enc_wheel_diameter_mm_cfg)
  {
    return 1U;
  }

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncDiameterCfgWord(diameter_mm)) == 0U)
  {
    return 0U;
  }

  g_enc_wheel_diameter_mm_cfg = diameter_mm;
  return 1U;
}

static uint8_t MessageApp_SaveTofMaxHoldHeightCfg(uint16_t height_mm)
{
  uint8_t ok;

  MessageApp_LoadConfigInternal();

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

  MessageApp_LoadConfigInternal();

  if ((normalized_mask == g_enc_cal_valid_mask_cfg) &&
      (sin1_cnt == g_enc_cal_sin_cnt_cfg[0]) &&
      (cos1_cnt == g_enc_cal_cos_cnt_cfg[0]) &&
      (sin2_cnt == g_enc_cal_sin_cnt_cfg[1]) &&
      (cos2_cnt == g_enc_cal_cos_cnt_cfg[1]))
  {
    return 1U;
  }

  /* Invalidate first. A reset during the update cannot activate partial data. */
  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalValidCfgWord(0U)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_valid_mask_cfg = 0U;

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_SIN, sin1_cnt)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_sin_cnt_cfg[0] = sin1_cnt;

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL1_COS, cos1_cnt)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_cos_cnt_cfg[0] = cos1_cnt;

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_SIN, sin2_cnt)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_sin_cnt_cfg[1] = sin2_cnt;

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalCoeffCfgWord(MESSAGE_APP_CFG_TAG_ENC_CAL2_COS, cos2_cnt)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_cos_cnt_cfg[1] = cos2_cnt;

  if (MessageApp_SaveCfgWord(MessageApp_EncodeEncCalValidCfgWord(normalized_mask)) == 0U)
  {
    return 0U;
  }
  g_enc_cal_valid_mask_cfg = normalized_mask;
  return 1U;
}

static uint8_t MessageApp_SaveEncCalibrationUseCfg(uint8_t enable)
{
  uint8_t normalized_enable = (enable != 0U) ? 1U : 0U;

  MessageApp_LoadConfigInternal();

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

  MessageApp_LoadConfigInternal();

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

/**
  * ???????????????????
 *
 */
static void MessageApp_SendAck(message_comm_src_t source,
                               const message_app_req_t *req,
                               uint8_t status,
                               uint8_t arg0,
                               uint32_t value)
{
  uint8_t frame[MESSAGE_PROTOCOL_V2_ACK_LEN];
  uint16_t crc;

  (void)source;
  (void)arg0;
  frame[0] = MESSAGE_PROTOCOL_V2_HEAD0;
  frame[1] = MESSAGE_PROTOCOL_V2_HEAD1;
  frame[2] = MESSAGE_PROTOCOL_V2_VERSION;
  frame[3] = MESSAGE_PROTOCOL_V2_TYPE_ACK;
  frame[4] = MESSAGE_PROTOCOL_V2_ACK_PAYLOAD;
  MessageApp_PutU16Le(&frame[5], (req != NULL) ? req->sequence : 0U);
  frame[7] = (req != NULL) ? req->cmd : 0U;
  frame[8] = status;
  MessageApp_PutU32Le(&frame[9], value);
  crc = MessageApp_Crc16CcittFalse(&frame[2], 11U);
  MessageApp_PutU16Le(&frame[13], crc);
  frame[15] = MESSAGE_PROTOCOL_V2_TAIL;
  (void)MessageApp_SendUartFrame(frame, sizeof(frame), 30U);
}

static void MessageApp_SendStatus(message_comm_src_t source, const message_app_req_t *req)
{
  uint8_t frame[MESSAGE_PROTOCOL_V2_STATUS_LEN];
  uint8_t imu_temp_enable = 0U;
  uint16_t imu_temp_target_cdeg = 0U;
  float wheel_radius_id1_mm = 0.0f;
  float wheel_radius_id2_mm = 0.0f;
  uint16_t max_hold_height_mm;
  uint16_t wheel_diameter_mm;
  uint16_t crc;
  encode_app_calib_state_t cal_state;

  (void)source;
  IMU_App_GetTempControl(&imu_temp_enable, &imu_temp_target_cdeg);
  Encode_App_GetGeometry(&wheel_radius_id1_mm, &wheel_radius_id2_mm, NULL);
  Encode_App_GetCalibrationState(&cal_state);
  max_hold_height_mm = Lidar_App_GetMaxHoldHeightMm();
  wheel_diameter_mm = (uint16_t)((wheel_radius_id1_mm + wheel_radius_id2_mm) + 0.5f);

  frame[0] = MESSAGE_PROTOCOL_V2_HEAD0;
  frame[1] = MESSAGE_PROTOCOL_V2_HEAD1;
  frame[2] = MESSAGE_PROTOCOL_V2_VERSION;
  frame[3] = MESSAGE_PROTOCOL_V2_TYPE_STATUS;
  frame[4] = MESSAGE_PROTOCOL_V2_STATUS_PAYLOAD;
  MessageApp_PutU16Le(&frame[5], (req != NULL) ? req->sequence : 0U);
  frame[7] = g_tx_enable;
  frame[8] = (uint8_t)MESSAGE_COMM_UART;
  frame[9] = (uint8_t)MESSAGE_COMM_UART;
  MessageApp_PutU32Le(&frame[10], g_send_time_ms);
  MessageApp_PutU32Le(&frame[14], g_send_time_next_ms);
  frame[18] = imu_temp_enable;
  MessageApp_PutU16Le(&frame[19], imu_temp_target_cdeg);
  frame[21] = g_uart1_always_tx_enable;
  frame[22] = g_pose_test_enable;
  frame[23] = g_tx_enable_runtime;
  frame[24] = g_debug_tx_enable;
  frame[25] = g_install_plane_detect_enable;
  frame[26] = g_install_plane_ignore;
  MessageApp_PutU16Le(&frame[27], wheel_diameter_mm);
  MessageApp_PutU16Le(&frame[29], max_hold_height_mm);
  frame[31] = cal_state.use_enable;
  frame[32] = cal_state.valid_mask;
  MessageApp_PutU32Le(&frame[33], g_cfg_seq);
  frame[37] = g_cfg_writable;
  MessageApp_PutU32Le(&frame[38], g_message_cfg_save_fail_cnt);
  MessageApp_PutU32Le(&frame[42], g_bsp_flash_last_status);
  MessageApp_PutU32Le(&frame[46], g_bsp_flash_last_statr);
  MessageApp_PutU32Le(&frame[50], g_bsp_flash_last_addr);
  MessageApp_PutU32Le(&frame[54], g_bsp_flash_last_readback);
  crc = MessageApp_Crc16CcittFalse(&frame[2], 56U);
  MessageApp_PutU16Le(&frame[58], crc);
  frame[60] = MESSAGE_PROTOCOL_V2_TAIL;
  (void)MessageApp_SendUartFrame(frame, sizeof(frame), 30U);
}

/* ===== Public API / 锟斤拷锟斤拷涌锟?===== */

uint32_t MessageApp_GetSendTimeMs(void)
{
  MessageApp_LoadConfigInternal();
  return g_send_time_ms;
}

uint8_t MessageApp_GetTxEnable(void)
{
  MessageApp_LoadConfigInternal();
#if (APP_MESSAGE_FORCE_TX_ENABLE != 0U)
  return 1U;
#else
  return g_tx_enable_runtime;
#endif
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

app_status_t MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms)
{
  uint8_t save_ok;

  MessageApp_LoadConfigInternal();

  if (MessageApp_IsSendTimeValid(send_time_ms) == 0U)
  {
    return APP_ERROR;
  }

  if (send_time_ms == g_send_time_next_ms)
  {
    g_send_time_ms = send_time_ms;
    return APP_OK;
  }

  save_ok = MessageApp_SaveCfgWord(MessageApp_EncodeSendTimeCfgWord(send_time_ms));
  if (save_ok == 0U)
  {
    return APP_ERROR;
  }

  g_send_time_ms = send_time_ms;
  g_send_time_next_ms = send_time_ms;
  return APP_OK;
}
app_status_t MessageApp_SetTxEnable(uint8_t enable)
{
  MessageApp_LoadConfigInternal();

  if (MessageApp_SaveTxEnable(enable) == 0U)
  {
    return APP_ERROR;
  }

  g_tx_enable_runtime = (enable != 0U) ? 1U : 0U;
  return APP_OK;
}

app_status_t MessageApp_SetUart1AlwaysTxEnable(uint8_t enable)
{
  return MessageApp_SaveBoolCfg(MESSAGE_APP_CFG_TAG_UART1_FORCE,
                                &g_uart1_always_tx_enable,
                                enable);
}

app_status_t MessageApp_SetPoseTestEnable(uint8_t enable)
{
  return MessageApp_SaveBoolCfg(MESSAGE_APP_CFG_TAG_POSE_TEST,
                                &g_pose_test_enable,
                                enable);
}

void MessageApp_Init(void)
{
  message_app_req_t req;

  MessageApp_LoadConfigInternal();

  /* Preserve the last valid snapshot when a partial record is detected. */
  if (g_cfg_writable == 0U)
  {
    g_message_cfg_rebuild_try_cnt++;
    if (MessageApp_RebuildCfgLogAndAppend(MessageApp_EncodeSendTimeCfgWord(g_send_time_next_ms)) != 0U)
    {
      g_message_cfg_rebuild_ok_cnt++;
    }
    else
    {
      g_message_cfg_save_fail_cnt++;
    }
  }

  /* ??????????????????? */

  if (g_req_queue == NULL)
  {
    g_req_queue = xQueueCreate(MESSAGE_APP_REQ_QUEUE_LEN, sizeof(message_app_req_t));
  }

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

  g_enc_cal_last_active = 0U;
  g_enc_cal_last_state = ENCODE_APP_CAL_STATE_IDLE;

  if ((g_early_req_valid != 0U) && (g_req_queue != NULL))
  {
    req.op = g_early_req.op;
    req.source = g_early_req.source;
    req.cmd = g_early_req.cmd;
    req.arg0 = g_early_req.arg0;
    req.value = g_early_req.value;
    req.sequence = g_early_req.sequence;
    req.protocol_version = g_early_req.protocol_version;
    req.reserved = g_early_req.reserved;
    (void)xQueueSend(g_req_queue, &req, 0U);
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

  /* Process queued UART configuration requests. */

  while (xQueueReceive(g_req_queue, &req, 0U) == pdTRUE)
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
      case MESSAGE_APP_REQ_OP_SET_SEND_TIME:
        if (MessageApp_IsSendTimeValid(req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SetSendTimeMsNextBoot(req.value) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          ack_value = g_bsp_flash_last_status;
        }
        else
        {
          ack_value = req.value;
        }
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_COMM_ENABLE:
        if (MessageApp_SetTxEnable(req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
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
        else if (IMU_App_SetTempControl(req.arg0, (uint16_t)req.value) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_GET_STATUS:
        MessageApp_SendStatus(source, &req);
        MessageApp_SendAck(source, &req, MESSAGE_APP_ACK_OK, 0U, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_CALIB:
        if (req.arg0 == MESSAGE_APP_IMU_CALIB_ACCEL)
        {
          YB_IMU_AccelCalibration();
        }
        else if (req.arg0 == MESSAGE_APP_IMU_CALIB_GYRO)
        {
          YB_IMU_GyroCalibration();
        }
        else
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_IMU_REBOOT:
        YB_IMU_Reboot();
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM:
        YB_IMU_SaveParameters();
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_MCU_REBOOT:
        g_message_mcu_reboot_req_count++;
#if (APP_MESSAGE_MCU_REBOOT_ENABLE != 0U)
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, 0U);
        vTaskDelay(pdMS_TO_TICKS(MESSAGE_APP_MCU_REBOOT_DELAY_MS));
        NVIC_SystemReset();
#else
        g_message_mcu_reboot_block_count++;
        MessageApp_SendAck(source, &req, MESSAGE_APP_ACK_UNSUPPORTED, ack_arg0, 0U);
#endif
        break;

      case MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX:
        if (MessageApp_SetUart1AlwaysTxEnable(req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_POSE_TEST:
        if (MessageApp_SetPoseTestEnable(req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_RECORD_STREAM:
        if (MessageApp_SetRecordStreamEnable(req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_DEBUG_TX:
        if (MessageApp_SetDebugTxEnable(req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_CLEAR_POSITION:
        Fusion_App_ResetPosition();
        ack_value = 0U;
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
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
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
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
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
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
          if (MessageApp_SaveEncCalibrationCfg(0U, 0, 0, 0, 0) == 0U)
          {
            ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          }
          else
          {
            Encode_App_ClearCalibration();
            g_enc_cal_last_active = 0U;
            ack_value = (uint32_t)MESSAGE_APP_ENC_CALIB_CLEAR;
          }
        }
        else
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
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
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_PLANE_DETECT:
        if (MessageApp_SavePlaneFlagsCfg(req.arg0, g_install_plane_ignore) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else
        {
          g_plane_alert_latched = 0U;
        }
        ack_value = (uint32_t)g_install_plane_detect_enable;
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_PLANE_IGNORE:
        if (MessageApp_SavePlaneFlagsCfg(g_install_plane_detect_enable, req.arg0) != APP_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else
        {
          g_plane_alert_latched = 0U;
        }
        ack_value = (uint32_t)g_install_plane_ignore;
        MessageApp_SendAck(source, &req, ack_status, ack_arg0, ack_value);
        break;

      default:
        MessageApp_SendAck(source, &req, MESSAGE_APP_ACK_UNSUPPORTED, ack_arg0, ack_value);
        break;
    }
  }
  MessageApp_ProcessRuntimeAlerts();
}

void MessageApp_OnUartRx(const uint8_t *data, uint16_t len)
{
  message_app_req_t req;

  if (MessageApp_ParseControlCommand(data, len, MESSAGE_SRC_UART, &req) != 0U)
  {
    MessageApp_EnqueueRequest(&req);
  }
}

static void MessageApp_RecoverUart1(void)
{
  Board_ClearUsartErrors(USART1);
}

static uint32_t MessageApp_GetUartTxTimeoutMs(uint16_t len, uint32_t timeout_ms)
{
  uint32_t baudrate = 115200U;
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
static app_status_t MessageApp_SendUartFrame(const uint8_t *data,
                                                   uint16_t len,
                                                   uint32_t timeout_ms)
{
  app_status_t tx_ret;
  uint32_t tx_timeout;


  if ((data == NULL) || (len == 0U))
  {
    return APP_ERROR;
  }

  tx_timeout = MessageApp_GetUartTxTimeoutMs(len, timeout_ms);
  g_message_uart_tx_try_cnt++;
  g_message_uart_tx_last_len = len;
  tx_ret = Board_UartWrite(USART1, (uint8_t *)data, len, tx_timeout);
  g_message_uart_tx_last_ret = (int32_t)tx_ret;

  if (tx_ret == APP_OK)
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

void MessageApp_DefaultTask(void *argument)
{
  uint32_t last_hb = g_message_task_heartbeat;
  uint32_t stagnant_ticks = 0U;
  uint32_t last_sample_tick;
  uint32_t last_idle_runtime;
  uint32_t last_total_runtime;

  (void)argument;

  last_sample_tick = ((uint32_t)xTaskGetTickCount());
  last_idle_runtime = ulTaskGetIdleRunTimeCounter();
  last_total_runtime = App_RtosGetRunTimeCounterValue();
  g_rtos_idle_runtime_counter = last_idle_runtime;
  g_rtos_total_runtime_counter = last_total_runtime;
  g_rtos_runtime_sample_tick = last_sample_tick;

  for (;;)
  {
    uint32_t now_tick = ((uint32_t)xTaskGetTickCount());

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

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
  uint32_t telemetry_enable_tick = 0U;
  uint8_t telemetry_started = 0U;
  uint16_t telemetry_sequence = 0U;
  fusion_app_state_t fusion_state = {0};
  encode_app_state_t encode_state = {0};
  int32_t pose_test_x_cm = 0;
  int32_t pose_test_y_cm = 0;
  int32_t pose_test_yaw_cdeg = 0;
void MessageApp_Task(void *argument)
{
  uint32_t send_time_ms;
  uint32_t last_send_tick = 0U;
#if (APP_MESSAGE_ASCII_HEARTBEAT_ENABLE != 0U)
  uint32_t last_ascii_hb_tick = 0U;
#endif
  float protocol_x_mm;
  float protocol_y_mm;
  float protocol_yaw_deg;
  float protocol_vel_body_x_mms;
  float protocol_vel_body_y_mms;
  float protocol_acc_body_x_mms2;
  float protocol_acc_body_y_mms2;
  float pose_test_yaw_deg;
  int32_t protocol_yaw_raw;
  int32_t protocol_y_raw;
  int32_t protocol_x_raw;
  float channel[7];
  yb_imu_t raw_imu = {0};
  uint16_t protocol_crc;
  uint8_t protocol_frame[MESSAGE_TELEMETRY_FRAME_LEN];


  (void)argument;

  g_message_task_entry_cnt++;
  MessageApp_Init();
  Uart1_RxStart();
  g_message_task_init_done = 1U;
  Hardware_Uart1RawWrite("USART1 MSG TASK\r\n");

  send_time_ms = MessageApp_GetSendTimeMs();
  if ((send_time_ms < MESSAGE_APP_SEND_TIME_MIN_MS) ||
      (send_time_ms > MESSAGE_APP_SEND_TIME_MAX_MS))
  {
    send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  }

  telemetry_enable_tick = ((uint32_t)xTaskGetTickCount()) + 1000U;

  for (;;)
  {
    g_message_task_heartbeat++;
    g_message_task_last_tick = ((uint32_t)xTaskGetTickCount());

    {
      uint32_t now_tick = ((uint32_t)xTaskGetTickCount());

      (void)Rcv_DealData();
      MessageApp_Process();
      send_time_ms = MessageApp_GetSendTimeMs();

#if (APP_MESSAGE_ASCII_HEARTBEAT_ENABLE != 0U)
      if ((now_tick - last_ascii_hb_tick) >= 500U)
      {
        last_ascii_hb_tick = now_tick;
        Hardware_Uart1RawWrite("MSG LOOP\r\n");
      }
#endif

      if ((telemetry_started == 0U) && ((int32_t)(now_tick - telemetry_enable_tick) >= 0))
      {
        telemetry_started = 1U;
        last_send_tick = now_tick - send_time_ms;
      }

      if ((telemetry_started != 0U) && ((now_tick - last_send_tick) >= send_time_ms))
      {
        if (MessageApp_GetTxEnable() != 0U)
        {

          (void)memset(protocol_frame, 0, sizeof(protocol_frame));

          Fusion_App_GetState(&fusion_state);
          Encode_App_GetState(&encode_state);
          IMU_App_GetRawDriverState(&raw_imu);
          /* 对外输出使用融合层结果：编码器先完成正交坐标换算，
           * 再由融合层依据 Yaw 转换到全局坐标。 */
          protocol_x_mm = fusion_state.pos_world_x_mm;
          protocol_y_mm = fusion_state.pos_world_y_mm;
          protocol_yaw_deg = fusion_state.yaw_deg;
          if ((isfinite(protocol_yaw_deg) == 0) && (isfinite(raw_imu.yaw) != 0))
          {
            protocol_yaw_deg = raw_imu.yaw;
          }
          /* Telemetry must use the direct magnetic-encoder derivatives.  The
           * canonical fields may be deadbanded/fused and are not the raw
           * encoder rate requested by the V2 channels. */
          protocol_vel_body_x_mms = encode_state.telemetry_vel_body_x_mms;
          protocol_vel_body_y_mms = encode_state.telemetry_vel_body_y_mms;
          protocol_acc_body_x_mms2 = encode_state.telemetry_acc_body_x_mms2;
          protocol_acc_body_y_mms2 = encode_state.telemetry_acc_body_y_mms2;

          /*
           * 统一的通道顺序：
           * channel[0] = 全局 X，channel[1] = 全局 Y，channel[2] = YAW，
           * channel[3] = 机体 VX，channel[4] = 机体 VY，
           * channel[5] = 机体 AX，channel[6] = 机体 AY。
           * 上位机仍按原有的 X/Y、速度和加速度偏移读取，因此组帧时
           * 对应写入原协议的交换位置，避免修改上位机。 */
          channel[0] = protocol_x_mm;
          channel[1] = protocol_y_mm;
          channel[2] = protocol_yaw_deg;
          channel[3] = protocol_vel_body_x_mms;
          channel[4] = protocol_vel_body_y_mms;
          channel[5] = protocol_acc_body_x_mms2;
          channel[6] = protocol_acc_body_y_mms2;

          if (MessageApp_GetPoseTestEnable() != 0U)
          {
            pose_test_x_cm += MESSAGE_TASK_POSE_TEST_X_STEP_CM;
            pose_test_y_cm += MESSAGE_TASK_POSE_TEST_Y_STEP_CM;
            pose_test_yaw_cdeg += MESSAGE_TASK_POSE_TEST_YAW_STEP_CDEG;
            if (pose_test_x_cm > 32767) { pose_test_x_cm = -32768; }
            if (pose_test_y_cm > 32767) { pose_test_y_cm = -32768; }
            if (pose_test_yaw_cdeg > 32767) { pose_test_yaw_cdeg = -32768; }
            protocol_x_mm = (float)pose_test_x_cm * 10.0f;
            protocol_y_mm = (float)pose_test_y_cm * 10.0f;
            pose_test_yaw_deg = (float)pose_test_yaw_cdeg * 0.01f;
            protocol_yaw_deg = pose_test_yaw_deg;
            channel[2] = protocol_yaw_deg;
          }

          protocol_frame[0] = 0xAAU;
          protocol_frame[1] = 0x55U;
          protocol_frame[2] = MESSAGE_TELEMETRY_VERSION;
          protocol_frame[3] = MESSAGE_TELEMETRY_TYPE_ODOMETRY;
          protocol_frame[4] = MESSAGE_TELEMETRY_PAYLOAD_LEN;
          MessageApp_PutU16Le(&protocol_frame[5], telemetry_sequence);
          protocol_y_raw = MessageApp_QuantizeFloat(&protocol_y_mm,
                                                     MESSAGE_TELEMETRY_POSITION_SCALE);
          protocol_x_raw = MessageApp_QuantizeFloat(&protocol_x_mm,
                                                     MESSAGE_TELEMETRY_POSITION_SCALE);
          /* 当前网页按兼容约定解析：字段 7 为 Y，字段 11 为 X。
           * 这里直接写入原始累计位移，避免 channel 再次交换造成误判。 */
          MessageApp_PutI32Le(&protocol_frame[7],
                              protocol_y_raw);
          MessageApp_PutI32Le(&protocol_frame[11],
                              protocol_x_raw);
          protocol_yaw_raw = MessageApp_QuantizeFloat(&protocol_yaw_deg,
                                                       MESSAGE_TELEMETRY_YAW_SCALE);
          MessageApp_PutI32Le(&protocol_frame[15], protocol_yaw_raw);
          MessageApp_PutI32Le(&protocol_frame[19],
                              MessageApp_QuantizeFloat(&channel[4], MESSAGE_TELEMETRY_VELOCITY_SCALE));
          MessageApp_PutI32Le(&protocol_frame[23],
                              MessageApp_QuantizeFloat(&channel[3], MESSAGE_TELEMETRY_VELOCITY_SCALE));
          MessageApp_PutI32Le(&protocol_frame[27],
                              MessageApp_QuantizeFloat(&channel[6], MESSAGE_TELEMETRY_ACCEL_SCALE));
          MessageApp_PutI32Le(&protocol_frame[31],
                              MessageApp_QuantizeFloat(&channel[5], MESSAGE_TELEMETRY_ACCEL_SCALE));
          protocol_crc = MessageApp_Crc16CcittFalse(&protocol_frame[2], 33U);
          MessageApp_PutU16Le(&protocol_frame[35], protocol_crc);
          protocol_frame[37] = 0xA5U;
          telemetry_sequence++;
          /* Periodic telemetry is always sent through UART1 in the fixed protocol. */
          (void)MessageApp_SendUartFrame(protocol_frame,
                                     (uint16_t)sizeof(protocol_frame),
                                     5U);
        }

        last_send_tick = now_tick;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
