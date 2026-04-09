#include "encode_app.h"

#include "AS5048.h"
#include "app_build_config.h"
#include "virtual_sensor_app.h"
#include "dm_imu.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* ?????????????????? */
#define ENCODE_APP_SENSOR_ID_1                 (1U)
#define ENCODE_APP_SENSOR_ID_2                 (2U)
#define ENCODE_APP_SENSOR1_SIGN                (APP_ENCODE_SENSOR1_SIGN)
#define ENCODE_APP_SENSOR2_SIGN                (APP_ENCODE_SENSOR2_SIGN)
#define ENCODE_APP_BODY_X_SIGN                 (APP_ENCODE_BODY_X_SIGN)
#define ENCODE_APP_BODY_Y_SIGN                 (APP_ENCODE_BODY_Y_SIGN)

/* ?????????????????? */
#define ENCODE_APP_PI                          (3.14159265359f)
#define ENCODE_APP_DEG2RAD                     (0.01745329252f)
#define ENCODE_APP_INV_DT                      (500.0f)
#define ENCODE_APP_EPSILON                     (1e-5f)

/* ?????????????????? */
#define ENCODE_APP_ENCODER_FULL_SCALE_CNT      (16384)
#define ENCODE_APP_ENCODER_HALF_SCALE_CNT      (8192)

/* ?????????????????? */
#define ENCODE_APP_MIN_MOVE_SPEED_MMS          (20.0f)
#define ENCODE_APP_SLIP_ACC_DIFF_MMS2          (1800.0f)
#define ENCODE_APP_IMU_ACCEL_SCALE_MMS2        (1000.0f)

/* ?????????????????? */
volatile encode_app_state_t encodeState;
/* ?????????????????? */
 float prevVelXMms = 0.0f;
 float posBodyXMm = 0.0f;
 float posBodyYMm = 0.0f;
 float prevVelYMms = 0.0f;
/* ?????????????????? */
 uint32_t staticLockCount[2] = {0U, 0U};
/* ?????????????????? */
 uint32_t staticUnlockCount[2] = {0U, 0U};
static osMutexId_t encodeStateMutex = NULL;

/* ?????????????????? */
static float radiusId1Mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
static float radiusId2Mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
static float wheelAngleDeg = ENCODE_APP_WHEEL_ANGLE_DEG;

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

static void Encode_App_AuxToBody(float d_id1_mm,
                                 float d_id2_mm,
                                 float *dx_body_mm,
                                 float *dy_body_mm)
{
#if (APP_ENCODE_ORTHOGONAL_MODEL_ENABLE != 0U)
  /*
    * ??????????????????
    * ??????????????????
    * ??????????????????
   */
  *dx_body_mm = d_id1_mm * ENCODE_APP_BODY_X_SIGN;
  *dy_body_mm = d_id2_mm * ENCODE_APP_BODY_Y_SIGN;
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

  /*
    * ??????????????????
    * ??????????????????
   */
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
  float imu_ax_mms2;
  float imu_ay_mms2;
  float speed_norm;
  float diff_x;
  float diff_y;
  float acc_diff_norm;

  imu_ax_mms2 = imu.accel[0] * ENCODE_APP_IMU_ACCEL_SCALE_MMS2;
  imu_ay_mms2 = imu.accel[1] * ENCODE_APP_IMU_ACCEL_SCALE_MMS2;
  speed_norm = sqrtf(vel_enc_x_mms * vel_enc_x_mms + vel_enc_y_mms * vel_enc_y_mms);
  diff_x = acc_enc_x_mms2 - imu_ax_mms2;
  diff_y = acc_enc_y_mms2 - imu_ay_mms2;
  acc_diff_norm = sqrtf(diff_x * diff_x + diff_y * diff_y);

  if ((speed_norm > ENCODE_APP_MIN_MOVE_SPEED_MMS) &&
      (acc_diff_norm > ENCODE_APP_SLIP_ACC_DIFF_MMS2))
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
    encodeStateMutex = osMutexNew(NULL);
  }

  if (encodeStateMutex != NULL)
  {
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
  }

  (void)memset((void *)&encodeState, 0, sizeof(encodeState));
  prevVelXMms = 0.0f;
  prevVelYMms = 0.0f;
  staticLockCount[0] = 0U;
  staticLockCount[1] = 0U;
  staticUnlockCount[0] = 0U;
  staticUnlockCount[1] = 0U;
  radiusId1Mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
  radiusId2Mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
  wheelAngleDeg = ENCODE_APP_WHEEL_ANGLE_DEG;

  if (encodeStateMutex != NULL)
  {
    (void)osMutexRelease(encodeStateMutex);
  }

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  /*
    * ??????????????????
    * ??????????????????
   */
  VirtualSensor_App_GetSnapshot(&snapshot);
#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].angle = snapshot.encoder_angle_cnt[0];
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].angle = snapshot.encoder_angle_cnt[1];
#endif
#else
#if (APP_AS5048_ISR_DIAG_ENABLE == 0U)
#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_1);
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_2);
#endif
#endif
#endif

#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].last_angle = AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].angle;
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].total_angle = 0;
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].cirle = 0;
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].delta_dis = 0;
#endif

#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].last_angle = AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].angle;
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].total_angle = 0;
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].cirle = 0;
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].delta_dis = 0;
#endif
}

void Encode_App_TaskStep(void)
{
  float mm_per_count_id1;
  float mm_per_count_id2;
  int32_t raw1;
  int32_t raw2;
  float d1_mm;
  float d2_mm;
  float dx_body_mm;
  float dy_body_mm;
  float vel_x_mms;
  float vel_y_mms;
  float acc_x_mms2;
  float acc_y_mms2;
  uint8_t slip_flag;
  uint8_t static_like_sample;
  uint8_t static_like_sample_x;
  uint8_t static_like_sample_y;
  uint8_t static_lock_active_x;
  uint8_t static_lock_active_y;
#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  virtual_sensor_snapshot_t snapshot;
#endif

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  VirtualSensor_App_GetSnapshot(&snapshot);
#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].angle = snapshot.encoder_angle_cnt[0];
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].angle = snapshot.encoder_angle_cnt[1];
#endif
#else
#if (APP_AS5048_ISR_DIAG_ENABLE == 0U)
#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_1);
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_2);
#endif
#endif
#endif

#if (APP_AS5048_SPI1_ENABLE != 0U)
  AS5048_dataUpdate(ENCODE_APP_SENSOR_ID_1);
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  AS5048_dataUpdate(ENCODE_APP_SENSOR_ID_2);
#endif

  raw1 = 0;
  raw2 = 0;
#if (APP_AS5048_SPI1_ENABLE != 0U)
  raw1 = Encode_App_NormalizeDeltaCount(AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].delta_dis);
  raw1 = Encode_App_ApplyMaxStepCount(raw1);
  raw1 = Encode_App_ApplyDeadbandCount(raw1);
#endif
#if (APP_AS5048_SPI2_ENABLE != 0U)
  raw2 = Encode_App_NormalizeDeltaCount(AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].delta_dis);
  raw2 = Encode_App_ApplyMaxStepCount(raw2);
  raw2 = Encode_App_ApplyDeadbandCount(raw2);
#endif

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

  if (static_lock_active_x != 0U)
  {
    raw1 = 0;
  }
  if (static_lock_active_y != 0U)
  {
    raw2 = 0;
  }

  mm_per_count_id1 = Encode_App_GetMmPerCount(radiusId1Mm);
  mm_per_count_id2 = Encode_App_GetMmPerCount(radiusId2Mm);
  d1_mm = ((float)raw1) * mm_per_count_id1 * ENCODE_APP_SENSOR1_SIGN;
  d2_mm = ((float)raw2) * mm_per_count_id2 * ENCODE_APP_SENSOR2_SIGN;

  Encode_App_AuxToBody(d1_mm, d2_mm, &dx_body_mm, &dy_body_mm);

  vel_x_mms = dx_body_mm * ENCODE_APP_INV_DT;
  vel_y_mms = dy_body_mm * ENCODE_APP_INV_DT;
  acc_x_mms2 = (vel_x_mms - prevVelXMms) * ENCODE_APP_INV_DT;
  acc_y_mms2 = (vel_y_mms - prevVelYMms) * ENCODE_APP_INV_DT;

  if (static_lock_active_x != 0U)
  {
    vel_x_mms = 0.0f;
    acc_x_mms2 = 0.0f;
  }
  if (static_lock_active_y != 0U)
  {
    vel_y_mms = 0.0f;
    acc_y_mms2 = 0.0f;
  }
  slip_flag = Encode_App_EvalSlip(acc_x_mms2, acc_y_mms2, vel_x_mms, vel_y_mms);

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  if (snapshot.slip_flag != 0U)
  {
    slip_flag = 1U;
  }
#endif

  if (encodeStateMutex != NULL)
  {
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
  }

  posBodyXMm += dx_body_mm;
  posBodyYMm += dy_body_mm;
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
  encodeState.vel_body_x_mms = vel_x_mms;
  encodeState.vel_body_y_mms = vel_y_mms;
  encodeState.acc_body_x_mms2 = acc_x_mms2;
  encodeState.acc_body_y_mms2 = acc_y_mms2;
  encodeState.slip_flag = slip_flag;
  encodeState.static_lock_active = (uint8_t)((static_lock_active_x != 0U) || (static_lock_active_y != 0U));
  encodeState.static_lock_count = (staticLockCount[0] > staticLockCount[1]) ? staticLockCount[0] : staticLockCount[1];
  encodeState.static_unlock_count = (staticUnlockCount[0] > staticUnlockCount[1]) ? staticUnlockCount[0] : staticUnlockCount[1];
  prevVelXMms = vel_x_mms;
  prevVelYMms = vel_y_mms;

  if (encodeStateMutex != NULL)
  {
    (void)osMutexRelease(encodeStateMutex);
  }
}
void Encode_App_GetState(encode_app_state_t *out_state)
{
  if (out_state == NULL)
  {
    return;
  }

  if (encodeStateMutex != NULL)
  {
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
  }

  (void)memcpy(out_state, (const void *)&encodeState, sizeof(encode_app_state_t));

  if (encodeStateMutex != NULL)
  {
    (void)osMutexRelease(encodeStateMutex);
  }
}

void Encode_App_ResetPosition(void)
{
  if (encodeStateMutex != NULL)
  {
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
  }

  posBodyXMm = 0.0f;
  posBodyYMm = 0.0f;
  prevVelXMms = 0.0f;
  prevVelYMms = 0.0f;
  encodeState.pos_body_x_mm = 0.0f;
  encodeState.pos_body_y_mm = 0.0f;
  encodeState.pos_world_x_mm = 0.0f;
  encodeState.pos_world_y_mm = 0.0f;
  encodeState.vel_body_x_mms = 0.0f;
  encodeState.vel_body_y_mms = 0.0f;
  encodeState.acc_body_x_mms2 = 0.0f;
  encodeState.acc_body_y_mms2 = 0.0f;
  staticLockCount[0] = 0U;
  staticLockCount[1] = 0U;
  staticUnlockCount[0] = 0U;
  staticUnlockCount[1] = 0U;

  if (encodeStateMutex != NULL)
  {
    (void)osMutexRelease(encodeStateMutex);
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
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
  }

  radiusId1Mm = radius_id1_mm;
  radiusId2Mm = radius_id2_mm;
  wheelAngleDeg = Encode_App_ClampF(wheel_angle_deg,
                                    ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                    ENCODE_APP_WHEEL_ANGLE_MAX_DEG);

  if (encodeStateMutex != NULL)
  {
    (void)osMutexRelease(encodeStateMutex);
  }
}

void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg)
{
  if (encodeStateMutex != NULL)
  {
    (void)osMutexAcquire(encodeStateMutex, osWaitForever);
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
    (void)osMutexRelease(encodeStateMutex);
  }
}

