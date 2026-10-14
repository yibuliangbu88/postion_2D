#include "encode_app.h"

#include "mag_encoder.h"
#include "app_build_config.h"
#include "virtual_sensor_app.h"
/* IMU is provided through the app-level interface. */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

#include <math.h>
#include <string.h>

/* 锟斤拷路锟脚憋拷锟斤拷锟斤拷 ID 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟接筹拷洹?*/
#define ENCODE_APP_SENSOR_ID_1                 (1U)
#define ENCODE_APP_SENSOR_ID_2                 (2U)
#define ENCODE_APP_SENSOR1_SIGN                (APP_ENCODE_SENSOR1_SIGN)
#define ENCODE_APP_SENSOR2_SIGN                (APP_ENCODE_SENSOR2_SIGN)
#define ENCODE_APP_BODY_X_SIGN                 (APP_ENCODE_BODY_X_SIGN)
#define ENCODE_APP_BODY_Y_SIGN                 (APP_ENCODE_BODY_Y_SIGN)

/* 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷使锟矫碉拷锟斤拷学锟斤拷锟斤拷锟斤拷潭锟斤拷锟斤拷锟斤拷锟斤拷凇锟?*/
#define ENCODE_APP_PI                          (3.14159265359f)
#define ENCODE_APP_DEG2RAD                     (0.01745329252f)
#define ENCODE_APP_EPSILON                     (1e-5f)

/* 锟斤拷圈锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷卸锟斤拷锟街碉拷锟?*/
#define ENCODE_APP_ENCODER_FULL_SCALE_CNT      APP_MAG_ENCODER_CPR
#define ENCODE_APP_ENCODER_HALF_SCALE_CNT      APP_MAG_ENCODER_HALF_CPR

/* 锟剿讹拷锟叫讹拷锟斤拷蚧锟斤拷锟矫碉拷锟斤拷锟斤拷值锟斤拷锟斤拷锟斤拷 */
#define ENCODE_APP_MIN_MOVE_SPEED_MMS          (20.0f)
#define ENCODE_APP_SLIP_ACC_DIFF_MMS2          (1800.0f)
#define ENCODE_APP_IMU_ACCEL_SCALE_MMS2        (1000.0f)
#define ENCODE_APP_CAL_BIN_COUNT               (64U)
#define ENCODE_APP_CAL_MIN_BIN_COVERAGE        (40U)
#define ENCODE_APP_CAL_MIN_TOTAL_COUNT         (65536U)
#define ENCODE_APP_CAL_MAX_COEFF_CNT           (1200)
#define ENCODE_APP_CAL_TIMEOUT_MS              (15000U)
#define ENCODE_APP_RAD_TO_COUNT                ((float)ENCODE_APP_ENCODER_FULL_SCALE_CNT / (2.0f * ENCODE_APP_PI))

/* 锟斤拷锟解发锟斤拷锟侥憋拷锟斤拷锟斤拷状态锟斤拷锟秸★拷 */
volatile encode_app_state_t encodeState;
volatile uint32_t g_encode_task_entry_count = 0U;
volatile uint32_t g_encode_task_loop_count = 0U;
volatile uint32_t g_encode_task_delay_before_tick = 0U;
volatile uint32_t g_encode_task_delay_after_tick = 0U;
volatile uint32_t g_encode_task_delay_zero_delta_count = 0U;
volatile uint32_t g_encode_task_forced_yield_count = 0U;
volatile uint32_t g_encode_diag_imu_task_state = 0xFFFFFFFFU;
volatile uint32_t g_encode_diag_fusion_task_state = 0xFFFFFFFFU;
volatile uint32_t g_encode_diag_message_task_state = 0xFFFFFFFFU;
extern TaskHandle_t g_task_handle_imu;
extern TaskHandle_t g_task_handle_fusion;
extern TaskHandle_t g_task_handle_message;
/* 锟斤拷锟斤拷系 X/Y 锟劫度伙拷锟斤拷锟斤拷位锟斤拷锟桔计伙拷锟芥。 */
 float prevVelXMms = 0.0f;
 float posBodyXMm = 0.0f;
 float posBodyYMm = 0.0f;
 float rawPosId1Mm = 0.0f;
 float rawPosId2Mm = 0.0f;
 float prevVelYMms = 0.0f;
 float prevSlipVelXMms = 0.0f;
 float prevSlipVelYMms = 0.0f;
 float prevTelemetryVelXMms = 0.0f;
 float prevTelemetryVelYMms = 0.0f;
/* 原始锟斤拷锟斤拷锟斤拷止锟斤拷锟斤拷锟叫据硷拷锟斤拷锟斤拷锟斤拷 */
 uint32_t staticLockCount[2] = {0U, 0U};
/* 原始锟斤拷锟斤拷锟斤拷锟斤拷锟叫据硷拷锟斤拷锟斤拷锟斤拷 */
 uint32_t staticUnlockCount[2] = {0U, 0U};
static SemaphoreHandle_t encodeStateMutex = NULL;
static uint32_t s_last_sample_tick = 0U;

typedef struct
{
  float abs_disp_mm_buf[APP_ENCODE_STATIC_WINDOW_PERIOD_MAX];
  float signed_disp_mm_buf[APP_ENCODE_STATIC_WINDOW_PERIOD_MAX];
  uint8_t active_flag_buf[APP_ENCODE_STATIC_WINDOW_PERIOD_MAX];
  uint32_t write_index;
  uint32_t valid_count;
  uint32_t active_count;
  float sum_abs_disp_mm;
  float sum_signed_disp_mm;
} encode_app_static_window_t;

static encode_app_static_window_t s_static_window[2];

static int32_t Encode_App_NormalizeDeltaCount(int32_t raw_delta_cnt);
static int32_t Encode_App_ApplyMaxStepCount(int32_t raw_delta_cnt);

/* 锟街半径锟酵夹角诧拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟筋动态锟睫改★拷 */
static float radiusId1Mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
static float radiusId2Mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
static float wheelAngleDeg = ENCODE_APP_WHEEL_ANGLE_DEG;

typedef struct
{
  uint8_t collecting;
  uint8_t done;
  uint8_t reserved0;
  uint8_t reserved1;
  uint32_t sample_count;
  uint32_t covered_bins;
  uint32_t accumulated_abs_cnt;
  uint32_t bin_mask[(ENCODE_APP_CAL_BIN_COUNT + 31U) / 32U];
  float sum_delta_cos;
  float sum_delta_sin;
} encode_app_cal_sensor_t;

static uint8_t s_cal_active = 0U;
static uint8_t s_cal_use_enable = 1U;
static uint8_t s_cal_state = ENCODE_APP_CAL_STATE_IDLE;
static uint8_t s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NONE;
static uint8_t s_cal_valid_mask = 0U;
static uint8_t s_cal_pending_mask = 0U;
static uint8_t s_cal_done_mask = 0U;
static uint32_t s_cal_start_tick = 0U;
static int16_t s_cal_sin_corr_cnt[2] = {0, 0};
static int16_t s_cal_cos_corr_cnt[2] = {0, 0};
static encode_app_cal_sensor_t s_cal_sensor[2];

static float Encode_App_ClampF(float value, float min_v, float max_v)
{
  if (value < min_v)
  {
    return min_v;
  }

  if (value > max_v)
  {
    return max_v;
  }

  return value;
}

static int16_t Encode_App_ClampCorrCount(float value)
{
  if (value > (float)ENCODE_APP_CAL_MAX_COEFF_CNT)
  {
    return (int16_t)ENCODE_APP_CAL_MAX_COEFF_CNT;
  }

  if (value < -(float)ENCODE_APP_CAL_MAX_COEFF_CNT)
  {
    return (int16_t)(-ENCODE_APP_CAL_MAX_COEFF_CNT);
  }

  if (value >= 0.0f)
  {
    return (int16_t)(value + 0.5f);
  }

  return (int16_t)(value - 0.5f);
}

static int32_t Encode_App_WrapAngleCount(int32_t angle_cnt)
{
  while (angle_cnt >= ENCODE_APP_ENCODER_FULL_SCALE_CNT)
  {
    angle_cnt -= ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  while (angle_cnt < 0)
  {
    angle_cnt += ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  return angle_cnt;
}

static void Encode_App_ResetCalCollector(uint8_t sensor_index)
{
  if (sensor_index >= 2U)
  {
    return;
  }

  (void)memset(&s_cal_sensor[sensor_index], 0, sizeof(s_cal_sensor[sensor_index]));
}

static int32_t Encode_App_ApplyCalibrationToAngle(uint8_t sensor_index, int32_t raw_angle_cnt)
{
  float theta_rad;
  float corr_cnt;

  if ((sensor_index >= 2U) ||
      (s_cal_use_enable == 0U) ||
      ((s_cal_valid_mask & (uint8_t)(1U << sensor_index)) == 0U) ||
      (s_cal_active != 0U))
  {
    return Encode_App_WrapAngleCount(raw_angle_cnt);
  }

  theta_rad = ((float)raw_angle_cnt) * (2.0f * ENCODE_APP_PI / (float)ENCODE_APP_ENCODER_FULL_SCALE_CNT);
  corr_cnt = ((float)s_cal_sin_corr_cnt[sensor_index] * sinf(theta_rad)) +
             ((float)s_cal_cos_corr_cnt[sensor_index] * cosf(theta_rad));

  return Encode_App_WrapAngleCount(raw_angle_cnt - (int32_t)Encode_App_ClampCorrCount(corr_cnt));
}

static void Encode_App_UpdateCalibrationSample(uint8_t sensor_index,
                                               uint16_t raw_angle_cnt,
                                               int32_t raw_delta_cnt,
                                               uint8_t angle_valid)
{
  encode_app_cal_sensor_t *collector;
  uint32_t bin_index;
  uint32_t word_index;
  uint32_t bit_mask;
  float theta_rad;
  float delta_abs;

  if ((sensor_index >= 2U) || (s_cal_active == 0U) || (angle_valid == 0U))
  {
    return;
  }

  collector = &s_cal_sensor[sensor_index];
  if (collector->collecting == 0U)
  {
    return;
  }

  raw_delta_cnt = Encode_App_NormalizeDeltaCount(raw_delta_cnt);
  raw_delta_cnt = Encode_App_ApplyMaxStepCount(raw_delta_cnt);
  if (raw_delta_cnt < 0)
  {
    raw_delta_cnt = -raw_delta_cnt;
  }

  if (raw_delta_cnt == 0)
  {
    return;
  }

  delta_abs = (float)raw_delta_cnt;
  theta_rad = ((float)raw_angle_cnt) * (2.0f * ENCODE_APP_PI / (float)ENCODE_APP_ENCODER_FULL_SCALE_CNT);
  bin_index = (((uint32_t)raw_angle_cnt) * ENCODE_APP_CAL_BIN_COUNT) / ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  if (bin_index >= ENCODE_APP_CAL_BIN_COUNT)
  {
    bin_index = ENCODE_APP_CAL_BIN_COUNT - 1U;
  }

  word_index = bin_index >> 5U;
  bit_mask = 1UL << (bin_index & 31U);
  if ((collector->bin_mask[word_index] & bit_mask) == 0U)
  {
    collector->bin_mask[word_index] |= bit_mask;
    collector->covered_bins++;
  }

  collector->sample_count++;
  collector->accumulated_abs_cnt += (uint32_t)raw_delta_cnt;
  collector->sum_delta_cos += delta_abs * cosf(theta_rad);
  collector->sum_delta_sin += delta_abs * sinf(theta_rad);
}

static void Encode_App_TryFinalizeCalibration(uint8_t sensor_index)
{
  encode_app_cal_sensor_t *collector;
  float alpha;
  float beta;
  float sin_corr_cnt;
  float cos_corr_cnt;

  if ((sensor_index >= 2U) || (s_cal_active == 0U))
  {
    return;
  }

  collector = &s_cal_sensor[sensor_index];
  if ((collector->collecting == 0U) ||
      (collector->accumulated_abs_cnt < ENCODE_APP_CAL_MIN_TOTAL_COUNT) ||
      (collector->covered_bins < ENCODE_APP_CAL_MIN_BIN_COVERAGE) ||
      (collector->sample_count == 0U))
  {
    return;
  }

  alpha = (2.0f * collector->sum_delta_cos) / (float)collector->accumulated_abs_cnt;
  beta = (2.0f * collector->sum_delta_sin) / (float)collector->accumulated_abs_cnt;
  sin_corr_cnt = ENCODE_APP_RAD_TO_COUNT * alpha;
  cos_corr_cnt = -ENCODE_APP_RAD_TO_COUNT * beta;

  s_cal_sin_corr_cnt[sensor_index] = Encode_App_ClampCorrCount(sin_corr_cnt);
  s_cal_cos_corr_cnt[sensor_index] = Encode_App_ClampCorrCount(cos_corr_cnt);
  s_cal_valid_mask |= (uint8_t)(1U << sensor_index);
  collector->collecting = 0U;
  collector->done = 1U;
  s_cal_done_mask |= (uint8_t)(1U << sensor_index);
  s_cal_pending_mask &= (uint8_t)~(1U << sensor_index);

  if (s_cal_pending_mask == 0U)
  {
    s_cal_active = 0U;
    s_cal_state = ENCODE_APP_CAL_STATE_DONE;
    s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NONE;
  }
}

static int32_t Encode_App_ApplyMaxStepCount(int32_t raw_delta_cnt)
{
  if ((raw_delta_cnt > (int32_t)APP_ENCODE_MAX_STEP_CNT) ||
      (raw_delta_cnt < -(int32_t)APP_ENCODE_MAX_STEP_CNT))
  {
    return 0;
  }

  return raw_delta_cnt;
}

static int32_t Encode_App_ApplyDeadbandCount(int32_t raw_delta_cnt)
{
  if ((raw_delta_cnt <= (int32_t)APP_ENCODE_RAW_DEADBAND_CNT) &&
      (raw_delta_cnt >= -(int32_t)APP_ENCODE_RAW_DEADBAND_CNT))
  {
    return 0;
  }

  return raw_delta_cnt;
}

#if (APP_ENCODE_STATIC_WINDOW_ENABLE == 0U)
static uint8_t Encode_App_IsStaticLikeSample(int32_t raw_delta_cnt)
{
  if ((raw_delta_cnt <= (int32_t)APP_ENCODE_STATIC_LOCK_CNT) &&
      (raw_delta_cnt >= -(int32_t)APP_ENCODE_STATIC_LOCK_CNT))
  {
    return 1U;
  }

  return 0U;
}

static uint8_t Encode_App_IsUnlockLikeSample(int32_t raw_delta_cnt)
{
  if ((raw_delta_cnt >= (int32_t)APP_ENCODE_STATIC_UNLOCK_CNT) ||
      (raw_delta_cnt <= -(int32_t)APP_ENCODE_STATIC_UNLOCK_CNT))
  {
    return 1U;
  }

  return 0U;
}
#endif

static int32_t Encode_App_NormalizeDeltaCount(int32_t raw_delta_cnt)
{
  if (raw_delta_cnt > ENCODE_APP_ENCODER_HALF_SCALE_CNT)
  {
    return raw_delta_cnt - ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  if (raw_delta_cnt < -ENCODE_APP_ENCODER_HALF_SCALE_CNT)
  {
    return raw_delta_cnt + ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  return raw_delta_cnt;
}

static float Encode_App_GetMmPerCount(float wheel_radius_mm)
{
  return (2.0f * ENCODE_APP_PI * wheel_radius_mm) / ENCODE_APP_COUNTS_PER_REV;
}

static void Encode_App_ResetStaticWindow(uint32_t axis)
{
  if (axis >= 2U)
  {
    return;
  }

  (void)memset((void *)&s_static_window[axis], 0, sizeof(s_static_window[axis]));
}

static void Encode_App_UpdateStaticWindow(uint32_t axis, float delta_mm)
{
  encode_app_static_window_t *window;
  uint32_t index;
  float abs_disp_mm;
  uint8_t active_flag;

  if (axis >= 2U)
  {
    return;
  }

  window = &s_static_window[axis];
  index = window->write_index;

  if (window->valid_count >= APP_ENCODE_STATIC_WINDOW_PERIOD)
  {
    window->sum_abs_disp_mm -= window->abs_disp_mm_buf[index];
    window->sum_signed_disp_mm -= window->signed_disp_mm_buf[index];
    if (window->active_flag_buf[index] != 0U)
    {
      window->active_count--;
    }
  }
  else
  {
    window->valid_count++;
  }

  abs_disp_mm = fabsf(delta_mm);
  active_flag = (abs_disp_mm > ENCODE_APP_EPSILON) ? 1U : 0U;

  window->abs_disp_mm_buf[index] = abs_disp_mm;
  window->signed_disp_mm_buf[index] = delta_mm;
  window->active_flag_buf[index] = active_flag;
  window->sum_abs_disp_mm += abs_disp_mm;
  window->sum_signed_disp_mm += delta_mm;
  if (active_flag != 0U)
  {
    window->active_count++;
  }

  index++;
  if (index >= APP_ENCODE_STATIC_WINDOW_PERIOD)
  {
    index = 0U;
  }
  window->write_index = index;
}

static uint8_t Encode_App_IsStaticWindowLocked(uint32_t axis)
{
  const encode_app_static_window_t *window;

  if (axis >= 2U)
  {
    return 0U;
  }

  window = &s_static_window[axis];
  if (window->valid_count < APP_ENCODE_STATIC_WINDOW_PERIOD)
  {
    return 0U;
  }

  {
    float net_disp_mm = fabsf(window->sum_signed_disp_mm);
    uint8_t enough_active_samples =
      ((window->active_count * APP_ENCODE_STATIC_WINDOW_ACTIVE_DIVISOR) >= APP_ENCODE_STATIC_WINDOW_PERIOD) ? 1U : 0U;
    uint8_t direction_is_coherent =
      ((net_disp_mm * 100.0f) >= (window->sum_abs_disp_mm * APP_ENCODE_STATIC_WINDOW_DIRECTION_PERCENT)) ? 1U : 0U;

    /* Monotonic low-speed motion unlocks; alternating positive/negative jitter remains locked. */
    if ((net_disp_mm < APP_ENCODE_STATIC_WINDOW_DISP_MM) &&
        ((enough_active_samples == 0U) || (direction_is_coherent == 0U)))
    {
      return 1U;
    }
  }

  return 0U;
}

static void Encode_App_AuxToBody(float d_id1_mm,
                                 float d_id2_mm,
                                 float *dx_body_mm,
                                 float *dy_body_mm)
{
#if (APP_ENCODE_ORTHOGONAL_MODEL_ENABLE != 0U)
  float angle_deg;
  float half_rad;
  float sin_half;
  float cos_half;
  float body_x_base;
  float body_y_base;

  /* 两路编码器为正交方向，机体 X 取两方向的角平分线，Y 为其正交方向。 */
  angle_deg = Encode_App_ClampF(wheelAngleDeg,
                                ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                ENCODE_APP_WHEEL_ANGLE_MAX_DEG);
  half_rad = 0.5f * angle_deg * ENCODE_APP_DEG2RAD;
  sin_half = sinf(half_rad);
  cos_half = cosf(half_rad);

  if (fabsf(sin_half) < ENCODE_APP_EPSILON)
  {
    sin_half = (sin_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }

  if (fabsf(cos_half) < ENCODE_APP_EPSILON)
  {
    cos_half = (cos_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }

  body_x_base = (d_id1_mm + d_id2_mm) / (2.0f * cos_half);
  body_y_base = (d_id1_mm - d_id2_mm) / (2.0f * sin_half);

  *dx_body_mm = body_x_base * ENCODE_APP_BODY_X_SIGN;
  *dy_body_mm = body_y_base * ENCODE_APP_BODY_Y_SIGN;
#else
  float angle_deg;
  float half_rad;
  float sin_half;
  float cos_half;
  float body_x_base;
  float body_y_base;

  angle_deg = Encode_App_ClampF(wheelAngleDeg,
                                ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                ENCODE_APP_WHEEL_ANGLE_MAX_DEG);
  half_rad = 0.5f * angle_deg * ENCODE_APP_DEG2RAD;
  sin_half = sinf(half_rad);
  cos_half = cosf(half_rad);

  if (fabsf(sin_half) < ENCODE_APP_EPSILON)
  {
    sin_half = (sin_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }

  if (fabsf(cos_half) < ENCODE_APP_EPSILON)
  {
    cos_half = (cos_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }

  /* 锟斤拷锟解传锟斤拷锟斤拷模式锟铰ｏ拷锟矫凤拷锟斤拷嵌瘸锟绞硷拷锟斤拷锟斤拷锟斤拷锟斤拷锟角拔伙拷谩锟?*/
  body_x_base = (d_id2_mm - d_id1_mm) / (2.0f * sin_half);
  body_y_base = (d_id2_mm + d_id1_mm) / (2.0f * cos_half);

  *dx_body_mm = body_x_base * ENCODE_APP_BODY_X_SIGN;
  *dy_body_mm = body_y_base * ENCODE_APP_BODY_Y_SIGN;
#endif
}

static uint8_t Encode_App_EvalSlip(float acc_enc_x_mms2,
                                   float acc_enc_y_mms2,
                                   float vel_enc_x_mms,
                                   float vel_enc_y_mms)
{
  float speed_norm;
  float acc_norm;

  /* ??????? IMU???????????????????????? */
  speed_norm = sqrtf(vel_enc_x_mms * vel_enc_x_mms + vel_enc_y_mms * vel_enc_y_mms);
  acc_norm = sqrtf(acc_enc_x_mms2 * acc_enc_x_mms2 + acc_enc_y_mms2 * acc_enc_y_mms2);

  if ((speed_norm > ENCODE_APP_MIN_MOVE_SPEED_MMS) &&
      (acc_norm > ENCODE_APP_SLIP_ACC_DIFF_MMS2))
  {
    return 1U;
  }

  return 0U;
}

void Encode_App_Init(void)
{
#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  virtual_sensor_snapshot_t snapshot;
#endif

  if (encodeStateMutex == NULL)
  {
    encodeStateMutex = xSemaphoreCreateMutex();
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  (void)memset((void *)&encodeState, 0, sizeof(encodeState));
  prevVelXMms = 0.0f;
  prevVelYMms = 0.0f;
  prevSlipVelXMms = 0.0f;
  prevSlipVelYMms = 0.0f;
  prevTelemetryVelXMms = 0.0f;
  prevTelemetryVelYMms = 0.0f;
  rawPosId1Mm = 0.0f;
  rawPosId2Mm = 0.0f;
  staticLockCount[0] = 0U;
  staticLockCount[1] = 0U;
  staticUnlockCount[0] = 0U;
  staticUnlockCount[1] = 0U;
  Encode_App_ResetStaticWindow(0U);
  Encode_App_ResetStaticWindow(1U);
  radiusId1Mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
  radiusId2Mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
  wheelAngleDeg = ENCODE_APP_WHEEL_ANGLE_DEG;
  s_cal_active = 0U;
  s_cal_state = ENCODE_APP_CAL_STATE_IDLE;
  s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NONE;
  s_cal_pending_mask = 0U;
  s_cal_done_mask = 0U;
  s_cal_start_tick = 0U;
  Encode_App_ResetCalCollector(0U);
  Encode_App_ResetCalCollector(1U);

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  /* 锟斤拷锟解传锟斤拷锟斤拷模式锟铰ｏ拷锟矫凤拷锟斤拷嵌瘸锟绞硷拷锟斤拷锟斤拷锟斤拷锟斤拷锟角拔伙拷谩锟?*/
  VirtualSensor_App_GetSnapshot(&snapshot);
#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle = snapshot.encoder_angle_cnt[0];
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle = snapshot.encoder_angle_cnt[1];
#endif
#else
#if (APP_MAG_ENCODER_ISR_DIAG_ENABLE == 0U)
#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  MagEncoder_UpdateRegisters(ENCODE_APP_SENSOR_ID_1);
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  MagEncoder_UpdateRegisters(ENCODE_APP_SENSOR_ID_2);
#endif
#endif
#endif

#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].last_angle = magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle;
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].total_angle = 0;
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].circle = 0;
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].delta_dis = 0;
#endif

#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].last_angle = magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle;
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].total_angle = 0;
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].circle = 0;
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].delta_dis = 0;
#endif
}

void Encode_App_TaskStep(void)
{
  float mm_per_count_id1;
  float mm_per_count_id2;
  int32_t raw1;
  int32_t raw2;
  int32_t raw1_unfiltered;
  int32_t raw2_unfiltered;
  float d1_mm;
  float d2_mm;
  float dx_body_mm;
  float dy_body_mm;
  float vel_x_mms;
  float vel_y_mms;
  float acc_x_mms2;
  float acc_y_mms2;
  float slip_dx_body_mm;
  float slip_dy_body_mm;
  float slip_vel_x_mms;
  float slip_vel_y_mms;
  float slip_acc_x_mms2;
  float slip_acc_y_mms2;
  float telemetry_vel_x_mms;
  float telemetry_vel_y_mms;
  float telemetry_acc_x_mms2;
  float telemetry_acc_y_mms2;
  uint8_t slip_flag;
  float raw_d1_mm;
  float raw_d2_mm;
  float telemetry_d1_mm;
  float telemetry_d2_mm;
  float telemetry_body_d1_mm;
  float telemetry_body_d2_mm;
  uint8_t static_lock_active_x;
  uint8_t static_lock_active_y;
  uint16_t raw_angle_cnt_id1 = 0U;
  uint16_t raw_angle_cnt_id2 = 0U;
  uint8_t raw_angle_valid_id1 = 0U;
  uint8_t raw_angle_valid_id2 = 0U;
  uint32_t now_tick;
  uint32_t elapsed_tick;
  float inv_dt;
#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  virtual_sensor_snapshot_t snapshot;
#endif

  now_tick = (uint32_t)xTaskGetTickCount();
  if (s_last_sample_tick == 0U)
  {
    elapsed_tick = (uint32_t)pdMS_TO_TICKS(ENCODE_APP_TASK_PERIOD_MS);
  }
  else
  {
    elapsed_tick = now_tick - s_last_sample_tick;
  }
  if (elapsed_tick == 0U)
  {
    elapsed_tick = 1U;
  }
  s_last_sample_tick = now_tick;
  inv_dt = ((float)configTICK_RATE_HZ) / (float)elapsed_tick;

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  VirtualSensor_App_GetSnapshot(&snapshot);
#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle = snapshot.encoder_angle_cnt[0];
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle = snapshot.encoder_angle_cnt[1];
#endif
#else
#if (APP_MAG_ENCODER_ISR_DIAG_ENABLE == 0U)
#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  MagEncoder_UpdateRegisters(ENCODE_APP_SENSOR_ID_1);
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  MagEncoder_UpdateRegisters(ENCODE_APP_SENSOR_ID_2);
#endif
#endif
#endif

  raw1 = 0;
  raw2 = 0;
  raw1_unfiltered = 0;
  raw2_unfiltered = 0;
#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  raw_angle_cnt_id1 = magEncoderDiag[ENCODE_APP_SENSOR_ID_1 - 1].last_angle_count;
  raw_angle_valid_id1 = magEncoderDiag[ENCODE_APP_SENSOR_ID_1 - 1].angle_valid;
  if (raw_angle_valid_id1 != 0U)
  {
    magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle = (int)Encode_App_ApplyCalibrationToAngle(ENCODE_APP_SENSOR_ID_1 - 1U,
                                                                                          (int32_t)raw_angle_cnt_id1);
  }
  MagEncoder_UpdateDelta(ENCODE_APP_SENSOR_ID_1);
  raw1 = Encode_App_NormalizeDeltaCount(magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].delta_dis);
  raw1 = Encode_App_ApplyMaxStepCount(raw1);
  Encode_App_UpdateCalibrationSample(ENCODE_APP_SENSOR_ID_1 - 1U,
                                     raw_angle_cnt_id1,
                                     raw1,
                                     raw_angle_valid_id1);
  Encode_App_TryFinalizeCalibration(ENCODE_APP_SENSOR_ID_1 - 1U);
  raw1_unfiltered = raw1;
  raw1 = Encode_App_ApplyDeadbandCount(raw1);
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  raw_angle_cnt_id2 = magEncoderDiag[ENCODE_APP_SENSOR_ID_2 - 1].last_angle_count;
  raw_angle_valid_id2 = magEncoderDiag[ENCODE_APP_SENSOR_ID_2 - 1].angle_valid;
  if (raw_angle_valid_id2 != 0U)
  {
    magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle = (int)Encode_App_ApplyCalibrationToAngle(ENCODE_APP_SENSOR_ID_2 - 1U,
                                                                                          (int32_t)raw_angle_cnt_id2);
  }
  MagEncoder_UpdateDelta(ENCODE_APP_SENSOR_ID_2);
  raw2 = Encode_App_NormalizeDeltaCount(magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].delta_dis);
  raw2 = Encode_App_ApplyMaxStepCount(raw2);
  Encode_App_UpdateCalibrationSample(ENCODE_APP_SENSOR_ID_2 - 1U,
                                     raw_angle_cnt_id2,
                                     raw2,
                                     raw_angle_valid_id2);
  Encode_App_TryFinalizeCalibration(ENCODE_APP_SENSOR_ID_2 - 1U);
  raw2_unfiltered = raw2;
  raw2 = Encode_App_ApplyDeadbandCount(raw2);
#endif

  if ((s_cal_active != 0U) &&
      ((now_tick - s_cal_start_tick) >= ENCODE_APP_CAL_TIMEOUT_MS))
  {
    s_cal_active = 0U;
    s_cal_state = ENCODE_APP_CAL_STATE_FAILED;
    s_cal_fail_reason = ENCODE_APP_CAL_FAIL_TIMEOUT;
  }

  mm_per_count_id1 = Encode_App_GetMmPerCount(radiusId1Mm);
  mm_per_count_id2 = Encode_App_GetMmPerCount(radiusId2Mm);
  raw_d1_mm = ((float)raw1) * mm_per_count_id1 * ENCODE_APP_SENSOR1_SIGN;
  raw_d2_mm = ((float)raw2) * mm_per_count_id2 * ENCODE_APP_SENSOR2_SIGN;

  /* 锟津滑硷拷獗ｏ拷锟斤拷锟斤拷锟斤拷锟斤拷前锟斤拷位锟斤拷锟斤拷路锟斤拷锟斤拷锟斤拷锟斤拷锟叫∥伙拷票锟斤拷锟角把癸拷恪?*/
  Encode_App_AuxToBody(raw_d1_mm, raw_d2_mm, &slip_dx_body_mm, &slip_dy_body_mm);
  /* Convert the raw encoder count deltas to wheel travel, transform them to
   * body X/Y, then differentiate using the measured encoder-task interval. */
  telemetry_d1_mm = ((float)raw1_unfiltered) * mm_per_count_id1 * ENCODE_APP_SENSOR1_SIGN;
  telemetry_d2_mm = ((float)raw2_unfiltered) * mm_per_count_id2 * ENCODE_APP_SENSOR2_SIGN;
  /* Use the same orthogonal sensor-to-body transform as displacement.  The
   * two SPI channels are sensor axes, not body X/Y axes. */
  Encode_App_AuxToBody(telemetry_d1_mm,
                       telemetry_d2_mm,
                       &telemetry_body_d1_mm,
                       &telemetry_body_d2_mm);
  telemetry_vel_x_mms = telemetry_body_d1_mm * inv_dt;
  telemetry_vel_y_mms = telemetry_body_d2_mm * inv_dt;
  telemetry_acc_x_mms2 = (telemetry_vel_x_mms - prevTelemetryVelXMms) * inv_dt;
  telemetry_acc_y_mms2 = (telemetry_vel_y_mms - prevTelemetryVelYMms) * inv_dt;
  slip_vel_x_mms = slip_dx_body_mm * inv_dt;
  slip_vel_y_mms = slip_dy_body_mm * inv_dt;
  slip_acc_x_mms2 = (slip_vel_x_mms - prevSlipVelXMms) * inv_dt;
  slip_acc_y_mms2 = (slip_vel_y_mms - prevSlipVelYMms) * inv_dt;

#if (APP_ENCODE_STATIC_WINDOW_ENABLE != 0U)
  Encode_App_UpdateStaticWindow(0U, raw_d1_mm);
  Encode_App_UpdateStaticWindow(1U, raw_d2_mm);

  static_lock_active_x = Encode_App_IsStaticWindowLocked(0U);
  static_lock_active_y = Encode_App_IsStaticWindowLocked(1U);

  staticLockCount[0] = s_static_window[0].valid_count - s_static_window[0].active_count;
  staticLockCount[1] = s_static_window[1].valid_count - s_static_window[1].active_count;
  staticUnlockCount[0] = s_static_window[0].active_count;
  staticUnlockCount[1] = s_static_window[1].active_count;
#else
    static_like_sample_x = Encode_App_IsStaticLikeSample(raw1);
    static_like_sample_y = Encode_App_IsStaticLikeSample(raw2);

    if (static_like_sample_x != 0U)
    {
      if (staticLockCount[0] < APP_ENCODE_STATIC_LOCK_CONFIRM)
      {
        staticLockCount[0]++;
      }
      staticUnlockCount[0] = 0U;
    }
    else if (staticLockCount[0] >= APP_ENCODE_STATIC_LOCK_CONFIRM)
    {
      if (Encode_App_IsUnlockLikeSample(raw1) != 0U)
      {
        if (staticUnlockCount[0] < APP_ENCODE_STATIC_UNLOCK_CONFIRM)
        {
          staticUnlockCount[0]++;
        }
        if (staticUnlockCount[0] >= APP_ENCODE_STATIC_UNLOCK_CONFIRM)
        {
          staticLockCount[0] = 0U;
          staticUnlockCount[0] = 0U;
        }
      }
      else
      {
        staticUnlockCount[0] = 0U;
      }
    }
    else
    {
      staticLockCount[0] = 0U;
      staticUnlockCount[0] = 0U;
    }

    if (static_like_sample_y != 0U)
    {
      if (staticLockCount[1] < APP_ENCODE_STATIC_LOCK_CONFIRM)
      {
        staticLockCount[1]++;
      }
      staticUnlockCount[1] = 0U;
    }
    else if (staticLockCount[1] >= APP_ENCODE_STATIC_LOCK_CONFIRM)
    {
      if (Encode_App_IsUnlockLikeSample(raw2) != 0U)
      {
        if (staticUnlockCount[1] < APP_ENCODE_STATIC_UNLOCK_CONFIRM)
        {
          staticUnlockCount[1]++;
        }
        if (staticUnlockCount[1] >= APP_ENCODE_STATIC_UNLOCK_CONFIRM)
        {
          staticLockCount[1] = 0U;
          staticUnlockCount[1] = 0U;
        }
      }
      else
      {
        staticUnlockCount[1] = 0U;
      }
    }
    else
    {
      staticLockCount[1] = 0U;
      staticUnlockCount[1] = 0U;
    }

    static_lock_active_x = (staticLockCount[0] >= APP_ENCODE_STATIC_LOCK_CONFIRM) ? 1U : 0U;
    static_lock_active_y = (staticLockCount[1] >= APP_ENCODE_STATIC_LOCK_CONFIRM) ? 1U : 0U;
#endif

#if (APP_ENCODE_STATIC_WINDOW_ZERO_POSITION_ENABLE != 0U)
  /* 可选的旧行为：静止窗口锁定时同时屏蔽位置增量。 */
  if (static_lock_active_x != 0U)
  {
    raw1 = 0;
    raw_d1_mm = 0.0f;
  }
  if (static_lock_active_y != 0U)
  {
    raw2 = 0;
    raw_d2_mm = 0.0f;
  }
#endif

  d1_mm = raw_d1_mm;
  d2_mm = raw_d2_mm;

  Encode_App_AuxToBody(d1_mm, d2_mm, &dx_body_mm, &dy_body_mm);

  vel_x_mms = dx_body_mm * inv_dt;
  vel_y_mms = dy_body_mm * inv_dt;
  acc_x_mms2 = (vel_x_mms - prevVelXMms) * inv_dt;
  acc_y_mms2 = (vel_y_mms - prevVelYMms) * inv_dt;

  /* Static-window state is diagnostic only. Keep rates consistent with the
   * displacement that is still being integrated. */
  slip_flag = Encode_App_EvalSlip(slip_acc_x_mms2, slip_acc_y_mms2, slip_vel_x_mms, slip_vel_y_mms);

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  if (snapshot.slip_flag != 0U)
  {
    slip_flag = 1U;
  }
#endif

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  posBodyXMm += dx_body_mm;
  posBodyYMm += dy_body_mm;
  /* 诊断用：分别累计 SPI1、SPI2 编码器的原始位移。 */
  rawPosId1Mm += telemetry_d1_mm;
  rawPosId2Mm += telemetry_d2_mm;
  encodeState.raw_delta_cnt_id1 = raw1;
  encodeState.raw_delta_cnt_id2 = raw2;
  encodeState.delta_id1_mm = d1_mm;
  encodeState.delta_id2_mm = d2_mm;
  encodeState.delta_body_x_mm = dx_body_mm;
  encodeState.delta_body_y_mm = dy_body_mm;
  encodeState.pos_body_x_mm = posBodyXMm;
  encodeState.pos_body_y_mm = posBodyYMm;
  encodeState.pos_world_x_mm = posBodyXMm;
  encodeState.pos_world_y_mm = posBodyYMm;
  encodeState.raw_pos_id1_mm = rawPosId1Mm;
  encodeState.raw_pos_id2_mm = rawPosId2Mm;
  encodeState.vel_body_x_mms = vel_x_mms;
  encodeState.vel_body_y_mms = vel_y_mms;
  encodeState.acc_body_x_mms2 = acc_x_mms2;
  encodeState.acc_body_y_mms2 = acc_y_mms2;
  encodeState.slip_delta_body_x_mm = slip_dx_body_mm;
  encodeState.slip_delta_body_y_mm = slip_dy_body_mm;
  encodeState.slip_vel_body_x_mms = slip_vel_x_mms;
  encodeState.slip_vel_body_y_mms = slip_vel_y_mms;
  encodeState.telemetry_vel_body_x_mms = telemetry_vel_x_mms;
  encodeState.telemetry_vel_body_y_mms = telemetry_vel_y_mms;
  encodeState.telemetry_acc_body_x_mms2 = telemetry_acc_x_mms2;
  encodeState.telemetry_acc_body_y_mms2 = telemetry_acc_y_mms2;
  encodeState.slip_acc_body_x_mms2 = slip_acc_x_mms2;
  encodeState.slip_acc_body_y_mms2 = slip_acc_y_mms2;
  encodeState.slip_flag = slip_flag;
  encodeState.static_lock_active = (uint8_t)((static_lock_active_x != 0U) || (static_lock_active_y != 0U));
  encodeState.static_lock_count = (staticLockCount[0] > staticLockCount[1]) ? staticLockCount[0] : staticLockCount[1];
  encodeState.static_unlock_count = (staticUnlockCount[0] > staticUnlockCount[1]) ? staticUnlockCount[0] : staticUnlockCount[1];
  prevVelXMms = vel_x_mms;
  prevVelYMms = vel_y_mms;
  prevSlipVelXMms = slip_vel_x_mms;
  prevSlipVelYMms = slip_vel_y_mms;
  prevTelemetryVelXMms = telemetry_vel_x_mms;
  prevTelemetryVelYMms = telemetry_vel_y_mms;

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}
void Encode_App_GetState(encode_app_state_t *out_state)
{
  BaseType_t lock_taken = pdFALSE;

  if (out_state == NULL)
  {
    return;
  }

  if (encodeStateMutex != NULL)
  {
    /* The producer updates the structure field by field.  Only copy a
     * complete snapshot while holding the producer's mutex. */
    lock_taken = xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  if ((encodeStateMutex == NULL) || (lock_taken == pdTRUE))
  {
    out_state->raw_delta_cnt_id1 = encodeState.raw_delta_cnt_id1;
    out_state->raw_delta_cnt_id2 = encodeState.raw_delta_cnt_id2;
    out_state->delta_id1_mm = encodeState.delta_id1_mm;
    out_state->delta_id2_mm = encodeState.delta_id2_mm;
    out_state->delta_body_x_mm = encodeState.delta_body_x_mm;
    out_state->delta_body_y_mm = encodeState.delta_body_y_mm;
    out_state->pos_body_x_mm = encodeState.pos_body_x_mm;
    out_state->pos_body_y_mm = encodeState.pos_body_y_mm;
    out_state->pos_world_x_mm = encodeState.pos_world_x_mm;
    out_state->pos_world_y_mm = encodeState.pos_world_y_mm;
    out_state->raw_pos_id1_mm = encodeState.raw_pos_id1_mm;
    out_state->raw_pos_id2_mm = encodeState.raw_pos_id2_mm;
    out_state->vel_body_x_mms = encodeState.vel_body_x_mms;
    out_state->vel_body_y_mms = encodeState.vel_body_y_mms;
    out_state->acc_body_x_mms2 = encodeState.acc_body_x_mms2;
    out_state->acc_body_y_mms2 = encodeState.acc_body_y_mms2;
    out_state->slip_delta_body_x_mm = encodeState.slip_delta_body_x_mm;
    out_state->slip_delta_body_y_mm = encodeState.slip_delta_body_y_mm;
    out_state->slip_vel_body_x_mms = encodeState.slip_vel_body_x_mms;
    out_state->slip_vel_body_y_mms = encodeState.slip_vel_body_y_mms;
    out_state->telemetry_vel_body_x_mms = encodeState.telemetry_vel_body_x_mms;
    out_state->telemetry_vel_body_y_mms = encodeState.telemetry_vel_body_y_mms;
    out_state->telemetry_acc_body_x_mms2 = encodeState.telemetry_acc_body_x_mms2;
    out_state->telemetry_acc_body_y_mms2 = encodeState.telemetry_acc_body_y_mms2;
    out_state->slip_acc_body_x_mms2 = encodeState.slip_acc_body_x_mms2;
    out_state->slip_acc_body_y_mms2 = encodeState.slip_acc_body_y_mms2;
    out_state->slip_flag = encodeState.slip_flag;
    out_state->static_lock_active = encodeState.static_lock_active;
    out_state->static_lock_count = encodeState.static_lock_count;
    out_state->static_unlock_count = encodeState.static_unlock_count;
  }

  if ((encodeStateMutex != NULL) && (lock_taken == pdTRUE))
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_ResetPosition(void)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  posBodyXMm = 0.0f;
  posBodyYMm = 0.0f;
  rawPosId1Mm = 0.0f;
  rawPosId2Mm = 0.0f;
  prevVelXMms = 0.0f;
  prevVelYMms = 0.0f;
  prevSlipVelXMms = 0.0f;
  prevSlipVelYMms = 0.0f;
  prevTelemetryVelXMms = 0.0f;
  prevTelemetryVelYMms = 0.0f;
  encodeState.pos_body_x_mm = 0.0f;
  encodeState.pos_body_y_mm = 0.0f;
  encodeState.pos_world_x_mm = 0.0f;
  encodeState.pos_world_y_mm = 0.0f;
  encodeState.raw_pos_id1_mm = 0.0f;
  encodeState.raw_pos_id2_mm = 0.0f;
  encodeState.vel_body_x_mms = 0.0f;
  encodeState.vel_body_y_mms = 0.0f;
  encodeState.acc_body_x_mms2 = 0.0f;
  encodeState.acc_body_y_mms2 = 0.0f;
  encodeState.telemetry_vel_body_x_mms = 0.0f;
  encodeState.telemetry_vel_body_y_mms = 0.0f;
  encodeState.telemetry_acc_body_x_mms2 = 0.0f;
  encodeState.telemetry_acc_body_y_mms2 = 0.0f;
  staticLockCount[0] = 0U;
  staticLockCount[1] = 0U;
  staticUnlockCount[0] = 0U;
  staticUnlockCount[1] = 0U;
  Encode_App_ResetStaticWindow(0U);
  Encode_App_ResetStaticWindow(1U);

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}
void Encode_App_SetGeometry(float radius_id1_mm, float radius_id2_mm, float wheel_angle_deg)
{
  if ((radius_id1_mm <= 0.0f) || (radius_id2_mm <= 0.0f))
  {
    return;
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  radiusId1Mm = radius_id1_mm;
  radiusId2Mm = radius_id2_mm;
  wheelAngleDeg = Encode_App_ClampF(wheel_angle_deg,
                                    ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                    ENCODE_APP_WHEEL_ANGLE_MAX_DEG);

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  if (radius_id1_mm != NULL)
  {
    *radius_id1_mm = radiusId1Mm;
  }

  if (radius_id2_mm != NULL)
  {
    *radius_id2_mm = radiusId2Mm;
  }

  if (wheel_angle_deg != NULL)
  {
    *wheel_angle_deg = wheelAngleDeg;
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

uint8_t Encode_App_StartCalibration(void)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  s_cal_active = 1U;
  s_cal_state = ENCODE_APP_CAL_STATE_RUNNING;
  s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NONE;
  s_cal_pending_mask = 0U;
  s_cal_done_mask = 0U;
  s_cal_start_tick = ((uint32_t)xTaskGetTickCount());
  Encode_App_ResetCalCollector(0U);
  Encode_App_ResetCalCollector(1U);

#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  s_cal_sensor[0].collecting = 1U;
  s_cal_pending_mask |= 0x01U;
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  s_cal_sensor[1].collecting = 1U;
  s_cal_pending_mask |= 0x02U;
#endif

  if (s_cal_pending_mask == 0U)
  {
    s_cal_active = 0U;
    s_cal_state = ENCODE_APP_CAL_STATE_FAILED;
    s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NO_SENSOR;
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }

  return s_cal_pending_mask;
}

void Encode_App_ClearCalibration(void)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  s_cal_active = 0U;
  s_cal_state = ENCODE_APP_CAL_STATE_IDLE;
  s_cal_fail_reason = ENCODE_APP_CAL_FAIL_NONE;
  s_cal_valid_mask = 0U;
  s_cal_pending_mask = 0U;
  s_cal_done_mask = 0U;
  s_cal_start_tick = 0U;
  s_cal_sin_corr_cnt[0] = 0;
  s_cal_sin_corr_cnt[1] = 0;
  s_cal_cos_corr_cnt[0] = 0;
  s_cal_cos_corr_cnt[1] = 0;
  Encode_App_ResetCalCollector(0U);
  Encode_App_ResetCalCollector(1U);

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_GetCalibrationState(encode_app_calib_state_t *out_state)
{
  if (out_state == NULL)
  {
    return;
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  (void)memset(out_state, 0, sizeof(*out_state));
  out_state->active = s_cal_active;
  out_state->use_enable = s_cal_use_enable;
  out_state->state = s_cal_state;
  out_state->fail_reason = s_cal_fail_reason;
  out_state->valid_mask = s_cal_valid_mask;
  out_state->pending_mask = s_cal_pending_mask;
  out_state->done_mask = s_cal_done_mask;
  out_state->start_tick = s_cal_start_tick;
  out_state->sample_count_id1 = s_cal_sensor[0].sample_count;
  out_state->sample_count_id2 = s_cal_sensor[1].sample_count;
  out_state->covered_bins_id1 = s_cal_sensor[0].covered_bins;
  out_state->covered_bins_id2 = s_cal_sensor[1].covered_bins;
  out_state->accumulated_count_id1 = s_cal_sensor[0].accumulated_abs_cnt;
  out_state->accumulated_count_id2 = s_cal_sensor[1].accumulated_abs_cnt;
  out_state->sin_corr_cnt_id1 = s_cal_sin_corr_cnt[0];
  out_state->cos_corr_cnt_id1 = s_cal_cos_corr_cnt[0];
  out_state->sin_corr_cnt_id2 = s_cal_sin_corr_cnt[1];
  out_state->cos_corr_cnt_id2 = s_cal_cos_corr_cnt[1];

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_SetCalibrationUseEnable(uint8_t enable)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  s_cal_use_enable = (enable != 0U) ? 1U : 0U;

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

uint8_t Encode_App_GetCalibrationUseEnable(void)
{
  uint8_t enable;

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  enable = s_cal_use_enable;

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }

  return enable;
}

void Encode_App_SetCalibrationCoeffs(uint8_t valid_mask,
                                     int16_t sin_corr_cnt_id1,
                                     int16_t cos_corr_cnt_id1,
                                     int16_t sin_corr_cnt_id2,
                                     int16_t cos_corr_cnt_id2)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  s_cal_valid_mask = (uint8_t)(valid_mask & 0x03U);
  s_cal_sin_corr_cnt[0] = sin_corr_cnt_id1;
  s_cal_cos_corr_cnt[0] = cos_corr_cnt_id1;
  s_cal_sin_corr_cnt[1] = sin_corr_cnt_id2;
  s_cal_cos_corr_cnt[1] = cos_corr_cnt_id2;

#if (APP_MAG_ENCODER_SPI1_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle = (int)Encode_App_ApplyCalibrationToAngle(0U,
                                                                                       magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle);
  magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].last_angle = magEncoder[ENCODE_APP_SENSOR_ID_1 - 1].angle;
#endif
#if (APP_MAG_ENCODER_SPI2_ENABLE != 0U)
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle = (int)Encode_App_ApplyCalibrationToAngle(1U,
                                                                                       magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle);
  magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].last_angle = magEncoder[ENCODE_APP_SENSOR_ID_2 - 1].angle;
#endif

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_GetCalibrationCoeffs(uint8_t *valid_mask,
                                     int16_t *sin_corr_cnt_id1,
                                     int16_t *cos_corr_cnt_id1,
                                     int16_t *sin_corr_cnt_id2,
                                     int16_t *cos_corr_cnt_id2)
{
  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreTake(encodeStateMutex, portMAX_DELAY);
  }

  if (valid_mask != NULL)
  {
    *valid_mask = s_cal_valid_mask;
  }
  if (sin_corr_cnt_id1 != NULL)
  {
    *sin_corr_cnt_id1 = s_cal_sin_corr_cnt[0];
  }
  if (cos_corr_cnt_id1 != NULL)
  {
    *cos_corr_cnt_id1 = s_cal_cos_corr_cnt[0];
  }
  if (sin_corr_cnt_id2 != NULL)
  {
    *sin_corr_cnt_id2 = s_cal_sin_corr_cnt[1];
  }
  if (cos_corr_cnt_id2 != NULL)
  {
    *cos_corr_cnt_id2 = s_cal_cos_corr_cnt[1];
  }

  if (encodeStateMutex != NULL)
  {
    (void)xSemaphoreGive(encodeStateMutex);
  }
}

void Encode_App_Task(void *argument)
{
  TickType_t before_delay_tick;
  TickType_t after_delay_tick;
  TickType_t last_wake_tick;
  TickType_t period_tick;

  (void)argument;
  g_encode_task_entry_count++;
  Encode_App_Init();
  vTaskDelay(1U);

  period_tick = pdMS_TO_TICKS(ENCODE_APP_TASK_PERIOD_MS);
  if (period_tick == 0U)
  {
    period_tick = 1U;
  }
  last_wake_tick = xTaskGetTickCount();

  for (;;)
  {
    g_encode_task_loop_count++;
    if ((g_encode_task_loop_count & 0x7FU) == 0U)
    {
      g_encode_diag_imu_task_state = (g_task_handle_imu != NULL) ? (uint32_t)eTaskGetState(g_task_handle_imu) : 0xFFFFFFFEU;
      g_encode_diag_fusion_task_state = (g_task_handle_fusion != NULL) ? (uint32_t)eTaskGetState(g_task_handle_fusion) : 0xFFFFFFFEU;
      g_encode_diag_message_task_state = (g_task_handle_message != NULL) ? (uint32_t)eTaskGetState(g_task_handle_message) : 0xFFFFFFFEU;
    }

    Encode_App_TaskStep();
    before_delay_tick = xTaskGetTickCount();
    g_encode_task_delay_before_tick = (uint32_t)before_delay_tick;

    if (xTaskDelayUntil(&last_wake_tick, period_tick) == pdFALSE)
    {
      g_encode_task_delay_zero_delta_count++;
      g_encode_task_forced_yield_count++;
      last_wake_tick = xTaskGetTickCount();
      vTaskDelay(period_tick);
    }

    after_delay_tick = xTaskGetTickCount();
    g_encode_task_delay_after_tick = (uint32_t)after_delay_tick;
    if (after_delay_tick == before_delay_tick)
    {
      g_encode_task_delay_zero_delta_count++;
      g_encode_task_forced_yield_count++;
      vTaskDelay(period_tick);
    }
  }
}








