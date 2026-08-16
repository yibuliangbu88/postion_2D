#include "IMU_app.h"

#include "app_build_config.h"
#include "virtual_sensor_app.h"
#include "dm_imu.h"
#include "bsp_can.h"
#include "encode_app.h"
#include "message_app.h"
#include "usart.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* 运动/静止与打滑辅助判定阈值。 */
#define IMU_APP_IMU_MOVE_ACC_MPS2           (0.15f)
#define IMU_APP_ENC_MOVE_SPEED_MMS          (20.0f)
#define IMU_APP_ACC_DIFF_SLIP_MMS2          (1800.0f)

/* 编码器速度融合权重：正常时更信任编码器，打滑时降低其权重。 */
#define IMU_APP_ALPHA_ENCODER_NORMAL        (0.85f)
#define IMU_APP_ALPHA_ENCODER_SLIP          (0.25f)

/* IMU 解算、公制换算、静止锁定和积分衰减参数。 */
#define IMU_APP_DT_SEC                      (0.002f)
#define IMU_APP_MPS2_TO_MMS2                (1000.0f)
#define IMU_APP_DEG2RAD                     (0.01745329252f)
#define IMU_APP_RAD2DEG                     (57.2957795131f)
#define IMU_APP_RX_TIMEOUT_MS               (50U)
#define IMU_APP_PI                          (3.14159265359f)
#define IMU_APP_GRAVITY_MPS2                (9.80665f)
#define IMU_APP_ACC_KALMAN_Q                (0.008f)
#define IMU_APP_ACC_KALMAN_R                (0.080f)
#define IMU_APP_STATIC_ENC_VEL_MMS          (12.0f)
#define IMU_APP_STATIC_GYRO_RPS             (0.08f)
#define IMU_APP_STATIC_ACC_XY_MPS2          (0.12f)
#define IMU_APP_ACC_DEADBAND_MPS2           (0.03f)
#define IMU_APP_BIAS_TRACK_ALPHA            (0.02f)
#define IMU_APP_STATIC_CONFIRM_CNT          (20U)
#define IMU_APP_INTEG_ACC_GATE_MPS2         (0.08f)
#define IMU_APP_VEL_DECAY_MOVING            (0.995f)
#define IMU_APP_VEL_DECAY_IDLE              (0.92f)
#define IMU_APP_VEL_LIMIT_MMS               (3000.0f)

/* IMU 温控寄存器地址。 */
#define IMU_APP_TEMP_CTRL_REG_ENABLE        (0x30U)
#define IMU_APP_TEMP_CTRL_REG_TARGET        (0x31U)
/* 上电后等待 IMU 内部状态稳定的保护时间。 */
#define IMU_APP_BOOT_SETTLE_MS              (200U)

/* IMU 对外状态快照。 */
static volatile imu_app_state_t imuState;
volatile uint32_t g_imu_task_entry_count = 0U;
volatile uint32_t g_imu_task_step_count = 0U;
/* 最近一次收到 IMU 回包的时间戳。 */
static volatile uint32_t imuLastRxTick = 0U;
/* 由加速度积分得到的机体系 X/Y 速度，以及静止时在线跟踪的加速度偏置。 */
static float imuVelXFromAccMms = 0.0f;
static float imuVelYFromAccMms = 0.0f;
static float imuAccelBiasXMps2 = 0.0f;
static float imuAccelBiasYMps2 = 0.0f;
static uint32_t imuStaticConfirmCnt = 0U;
/* 保护 imuState 读写的一把互斥锁。 */
static osMutexId_t imuStateMutex = NULL;
/* 当前温控开关与目标温度配置。 */
static volatile uint8_t tempCtrlEnable = 0U;
static volatile uint16_t tempCtrlTargetCdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
#if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
/* 四元数不可用时用于维持航向角连续性的回退状态。 */
static float imuYawFallbackDeg = 0.0f;
static float imuLastRawYawDeg = 0.0f;
static uint8_t imuYawFallbackInit = 0U;
#endif
/* 主动轮询 IMU 的时间记录。 */
static uint32_t imuLastRequestTick = 0U;
/* 启动阶段延时动作时间戳。 */
static uint32_t imuBootActionTick = 0U;
/* 轮询请求轮转计数，用于交替读取不同寄存器。 */
#if (APP_IMU_UART_ACTIVE_REQUEST_ENABLE != 0U)
static uint32_t imuRequestCycleCount = 0U;
#endif

#if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
typedef struct
{
  float q;
  float r;
  float x;
  float p;
  uint8_t initialized;
} imu_app_kalman1d_t;

static imu_app_kalman1d_t imuAccelKalman[3];
#endif

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
/* 虚拟传感器模式下缓存一份仿真传感器快照。 */
static volatile virtual_sensor_snapshot_t virtualSensorSnapshot;
#endif

static imu_app_motion_state_t IMU_App_ClassifyMotion(float imu_acc_x_mps2,
                                                     float imu_acc_y_mps2,
                                                     float enc_vel_x_mms,
                                                     float enc_vel_y_mms,
                                                     uint8_t slip_flag)
{
  float imu_acc_norm = sqrtf(imu_acc_x_mps2 * imu_acc_x_mps2 + imu_acc_y_mps2 * imu_acc_y_mps2);
  float enc_speed_norm = sqrtf(enc_vel_x_mms * enc_vel_x_mms + enc_vel_y_mms * enc_vel_y_mms);

  if (slip_flag != 0U)
  {
    return IMU_APP_MOTION_SLIP;
  }

  if ((imu_acc_norm > IMU_APP_IMU_MOVE_ACC_MPS2) || (enc_speed_norm > IMU_APP_ENC_MOVE_SPEED_MMS))
  {
    return IMU_APP_MOTION_MOVING;
  }

  return IMU_APP_MOTION_STATIONARY;
}

#if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
static void IMU_App_KalmanInit(imu_app_kalman1d_t *filter, float q, float r)
{
  if (filter == NULL)
  {
    return;
  }

  filter->q = q;
  filter->r = r;
  filter->x = 0.0f;
  filter->p = 1.0f;
  filter->initialized = 0U;
}

static float IMU_App_KalmanUpdate(imu_app_kalman1d_t *filter, float measurement)
{
  float k;

  if (filter == NULL)
  {
    return measurement;
  }

  if (filter->initialized == 0U)
  {
    filter->x = measurement;
    filter->p = 1.0f;
    filter->initialized = 1U;
    return filter->x;
  }

  filter->p += filter->q;
  k = filter->p / (filter->p + filter->r);
  filter->x += k * (measurement - filter->x);
  filter->p *= (1.0f - k);
  return filter->x;
}

/*
  * 按当前姿态把机体系加速度旋转到世界坐标系，
  * 便于后续去重力和速度积分。
 */
#endif

static void IMU_App_TransformAccelToWorld(float roll_deg,
                                          float pitch_deg,
                                          float yaw_deg,
                                          float body_ax,
                                          float body_ay,
                                          float body_az,
                                          float *world_ax,
                                          float *world_ay,
                                          float *world_az)
{
  float roll_rad;
  float pitch_rad;
  float yaw_rad;
  float cr;
  float sr;
  float cp;
  float sp;
  float cy;
  float sy;

  roll_rad = roll_deg * IMU_APP_DEG2RAD;
  pitch_rad = pitch_deg * IMU_APP_DEG2RAD;
  yaw_rad = yaw_deg * IMU_APP_DEG2RAD;

  cr = cosf(roll_rad);
  sr = sinf(roll_rad);
  cp = cosf(pitch_rad);
  sp = sinf(pitch_rad);
  cy = cosf(yaw_rad);
  sy = sinf(yaw_rad);

  *world_ax = cy * cp * body_ax +
              (cy * sp * sr - sy * cr) * body_ay +
              (cy * sp * cr + sy * sr) * body_az;

  *world_ay = sy * cp * body_ax +
              (sy * sp * sr + cy * cr) * body_ay +
              (sy * sp * cr - cy * sr) * body_az;

  *world_az = -sp * body_ax +
              cp * sr * body_ay +
              cp * cr * body_az;
}

#if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
static float IMU_App_WrapAngleDeg(float angle_deg)
{
  while (angle_deg > 180.0f)
  {
    angle_deg -= 360.0f;
  }

  while (angle_deg < -180.0f)
  {
    angle_deg += 360.0f;
  }

  return angle_deg;
}

static uint8_t IMU_App_IsQuaternionValid(float qw, float qx, float qy, float qz)
{
  float norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
  return ((norm_sq > 0.25f) && (norm_sq < 1.80f)) ? 1U : 0U;
}

static void IMU_App_EulerFromQuaternion(float qw,
                                        float qx,
                                        float qy,
                                        float qz,
                                        float *yaw_deg,
                                        float *pitch_deg,
                                        float *roll_deg)
{
  float norm;
  float sinr_cosp;
  float cosr_cosp;
  float sinp;
  float siny_cosp;
  float cosy_cosp;

  norm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
  if (norm < 1e-6f)
  {
    return;
  }

  qw /= norm;
  qx /= norm;
  qy /= norm;
  qz /= norm;

  sinr_cosp = 2.0f * (qw * qx + qy * qz);
  cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
  sinp = 2.0f * (qw * qy - qz * qx);
  siny_cosp = 2.0f * (qw * qz + qx * qy);
  cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);

  *roll_deg = atan2f(sinr_cosp, cosr_cosp) * IMU_APP_RAD2DEG;
  if (sinp >= 1.0f)
  {
    *pitch_deg = 90.0f;
  }
  else if (sinp <= -1.0f)
  {
    *pitch_deg = -90.0f;
  }
  else
  {
    *pitch_deg = asinf(sinp) * IMU_APP_RAD2DEG;
  }
  *yaw_deg = atan2f(siny_cosp, cosy_cosp) * IMU_APP_RAD2DEG;
  *yaw_deg = IMU_App_WrapAngleDeg(*yaw_deg);
}
#endif

void IMU_App_RequestAll(void)
{
#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  return;
#elif (APP_IMU_UART_ACTIVE_REQUEST_ENABLE == 0U)
  return;
#else
  /*
    * 轮询模式下不在一个周期内把所有寄存器都读完，
    * 而是按加速度/角速度/四元数轮转，降低总线占用。
   */
  imuRequestCycleCount++;

  if ((imuRequestCycleCount % 3U) == 0U)
  {
    imu_request_accel();
  }
  else if ((imuRequestCycleCount % 2U) == 0U)
  {
    imu_request_gyro();
  }
  else
  {
    imu_request_quat();
  }

  imuLastRequestTick = osKernelGetTickCount();
#endif
}

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
static float VirtualSensor_WrapDeg(float angle_deg)
{
  while (angle_deg > 180.0f)
  {
    angle_deg -= 360.0f;
  }

  while (angle_deg < -180.0f)
  {
    angle_deg += 360.0f;
  }

  return angle_deg;
}

static float VirtualSensor_GetOmega(void)
{
  return 2.0f * IMU_APP_PI * APP_VIRTUAL_VY_FREQ_HZ;
}

static float VirtualSensor_GetBodyPosX(float time_sec)
{
  return APP_VIRTUAL_VX_BASE_MMS * time_sec;
}

static float VirtualSensor_GetBodyPosY(float time_sec)
{
  float omega = VirtualSensor_GetOmega();

  if (fabsf(omega) < 1e-6f)
  {
    return APP_VIRTUAL_VY_AMPL_MMS * time_sec;
  }

  return (APP_VIRTUAL_VY_AMPL_MMS / omega) * (1.0f - cosf(omega * time_sec));
}

static float VirtualSensor_ApplySlipToPosition(float true_position,
                                               float position_at_slip_start,
                                               float position_at_slip_end,
                                               float time_sec)
{
  float slip_start_sec;
  float slip_end_sec;

  slip_start_sec = ((float)APP_VIRTUAL_SLIP_START_MS) * 0.001f;
  slip_end_sec = ((float)APP_VIRTUAL_SLIP_END_MS) * 0.001f;

  if ((APP_VIRTUAL_SLIP_ENABLE == 0U) || (time_sec <= slip_start_sec))
  {
    return true_position;
  }

  if (time_sec <= slip_end_sec)
  {
    return position_at_slip_start +
           APP_VIRTUAL_SLIP_ENCODER_SCALE * (true_position - position_at_slip_start);
  }

  return true_position +
         (APP_VIRTUAL_SLIP_ENCODER_SCALE - 1.0f) * (position_at_slip_end - position_at_slip_start);
}

static void VirtualSensor_BodyToEncoderPath(float body_x_mm,
                                            float body_y_mm,
                                            float wheel_angle_deg,
                                            float *encoder_path_id1_mm,
                                            float *encoder_path_id2_mm)
{
  float half_rad;
  float sin_half;
  float cos_half;

  half_rad = 0.5f * wheel_angle_deg * IMU_APP_DEG2RAD;
  sin_half = sinf(half_rad);
  cos_half = cosf(half_rad);

  if (fabsf(sin_half) < 1e-6f)
  {
    sin_half = (sin_half >= 0.0f) ? 1e-6f : -1e-6f;
  }

  if (fabsf(cos_half) < 1e-6f)
  {
    cos_half = (cos_half >= 0.0f) ? 1e-6f : -1e-6f;
  }

  /*
    * 把机体系位移投影到两路编码器各自的测量方向，
    * 用于构造虚拟传感器下的编码器轨迹。
   */
  *encoder_path_id1_mm = -body_x_mm * sin_half + body_y_mm * cos_half;
  *encoder_path_id2_mm = body_x_mm * sin_half + body_y_mm * cos_half;
}

static int32_t VirtualSensor_RoundToCount(float value)
{
  if (value >= 0.0f)
  {
    return (int32_t)(value + 0.5f);
  }

  return (int32_t)(value - 0.5f);
}

void VirtualSensor_App_Init(void)
{
  (void)memset((void *)&virtualSensorSnapshot, 0, sizeof(virtualSensorSnapshot));
}

void VirtualSensor_App_GetSnapshot(virtual_sensor_snapshot_t *out_snapshot)
{
  virtual_sensor_snapshot_t snapshot;
  uint32_t tick_ms;
  float time_sec;
  float omega;
  float radius_id1_mm;
  float radius_id2_mm;
  float wheel_angle_deg;
  float body_x_true_mm;
  float body_y_true_mm;
  float body_x_encoder_mm;
  float body_y_encoder_mm;
  float body_x_slip_start_mm;
  float body_y_slip_start_mm;
  float body_x_slip_end_mm;
  float body_y_slip_end_mm;
  float encoder_path_id1_mm;
  float encoder_path_id2_mm;
  float counts_per_mm_id1;
  float counts_per_mm_id2;

  if (out_snapshot == NULL)
  {
    return;
  }

  tick_ms = osKernelGetTickCount();
  time_sec = ((float)tick_ms) * 0.001f;
  omega = VirtualSensor_GetOmega();

  radius_id1_mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
  radius_id2_mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
  wheel_angle_deg = ENCODE_APP_WHEEL_ANGLE_DEG;
  Encode_App_GetGeometry(&radius_id1_mm, &radius_id2_mm, &wheel_angle_deg);

  body_x_true_mm = VirtualSensor_GetBodyPosX(time_sec);
  body_y_true_mm = VirtualSensor_GetBodyPosY(time_sec);
  body_x_slip_start_mm = VirtualSensor_GetBodyPosX(((float)APP_VIRTUAL_SLIP_START_MS) * 0.001f);
  body_y_slip_start_mm = VirtualSensor_GetBodyPosY(((float)APP_VIRTUAL_SLIP_START_MS) * 0.001f);
  body_x_slip_end_mm = VirtualSensor_GetBodyPosX(((float)APP_VIRTUAL_SLIP_END_MS) * 0.001f);
  body_y_slip_end_mm = VirtualSensor_GetBodyPosY(((float)APP_VIRTUAL_SLIP_END_MS) * 0.001f);

  body_x_encoder_mm = VirtualSensor_ApplySlipToPosition(body_x_true_mm,
                                                        body_x_slip_start_mm,
                                                        body_x_slip_end_mm,
                                                        time_sec);
  body_y_encoder_mm = VirtualSensor_ApplySlipToPosition(body_y_true_mm,
                                                        body_y_slip_start_mm,
                                                        body_y_slip_end_mm,
                                                        time_sec);

  VirtualSensor_BodyToEncoderPath(body_x_encoder_mm,
                                  body_y_encoder_mm,
                                  wheel_angle_deg,
                                  &encoder_path_id1_mm,
                                  &encoder_path_id2_mm);

  counts_per_mm_id1 = ENCODE_APP_COUNTS_PER_REV / (2.0f * IMU_APP_PI * radius_id1_mm);
  counts_per_mm_id2 = ENCODE_APP_COUNTS_PER_REV / (2.0f * IMU_APP_PI * radius_id2_mm);

  snapshot.tick_ms = tick_ms;
  snapshot.body_pos_x_mm = body_x_true_mm;
  snapshot.body_pos_y_mm = body_y_true_mm;
  snapshot.body_vel_x_mms = APP_VIRTUAL_VX_BASE_MMS;
  snapshot.body_vel_y_mms = APP_VIRTUAL_VY_AMPL_MMS * sinf(omega * time_sec);
  snapshot.yaw_deg = VirtualSensor_WrapDeg(APP_VIRTUAL_YAW_RATE_DEG_S * time_sec);
  snapshot.pitch_deg = 1.5f * sinf(0.7f * time_sec);
  snapshot.roll_deg = 1.0f * cosf(0.5f * time_sec);
  snapshot.accel_x_mps2 = 0.0f;
  snapshot.accel_y_mps2 = (APP_VIRTUAL_VY_AMPL_MMS * omega * cosf(omega * time_sec)) * 0.001f;
  snapshot.accel_z_mps2 = 0.0f;
  snapshot.encoder_total_cnt[0] = VirtualSensor_RoundToCount(encoder_path_id1_mm * counts_per_mm_id1);
  snapshot.encoder_total_cnt[1] = VirtualSensor_RoundToCount(encoder_path_id2_mm * counts_per_mm_id2);
  snapshot.encoder_angle_cnt[0] = (uint16_t)(snapshot.encoder_total_cnt[0] & 0x3FFF);
  snapshot.encoder_angle_cnt[1] = (uint16_t)(snapshot.encoder_total_cnt[1] & 0x3FFF);
  snapshot.slip_flag = ((APP_VIRTUAL_SLIP_ENABLE != 0U) &&
                        (tick_ms >= APP_VIRTUAL_SLIP_START_MS) &&
                        (tick_ms <= APP_VIRTUAL_SLIP_END_MS)) ? 1U : 0U;

  virtualSensorSnapshot = snapshot;
  *out_snapshot = snapshot;
}
#else
void VirtualSensor_App_Init(void)
{
}

void VirtualSensor_App_GetSnapshot(virtual_sensor_snapshot_t *out_snapshot)
{
  (void)out_snapshot;
}
#endif

void IMU_App_Init(void)
{
  if (imuStateMutex == NULL)
  {
    imuStateMutex = osMutexNew(NULL);
  }

  if (imuStateMutex != NULL)
  {
    (void)osMutexAcquire(imuStateMutex, osWaitForever);
  }

  (void)memset((void *)&imuState, 0, sizeof(imuState));
  imuLastRxTick = osKernelGetTickCount();
  imuVelXFromAccMms = 0.0f;
  imuVelYFromAccMms = 0.0f;
  imuAccelBiasXMps2 = 0.0f;
  imuAccelBiasYMps2 = 0.0f;
  imuStaticConfirmCnt = 0U;
  #if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
  IMU_App_KalmanInit(&imuAccelKalman[0], IMU_APP_ACC_KALMAN_Q, IMU_APP_ACC_KALMAN_R);
  IMU_App_KalmanInit(&imuAccelKalman[1], IMU_APP_ACC_KALMAN_Q, IMU_APP_ACC_KALMAN_R);
  IMU_App_KalmanInit(&imuAccelKalman[2], IMU_APP_ACC_KALMAN_Q, IMU_APP_ACC_KALMAN_R);
  imuYawFallbackDeg = 0.0f;
  imuLastRawYawDeg = 0.0f;
  imuYawFallbackInit = 0U;
  #endif
  imuLastRequestTick = 0U;
  imuBootActionTick = osKernelGetTickCount() + IMU_APP_BOOT_SETTLE_MS;
#if (APP_IMU_UART_ACTIVE_REQUEST_ENABLE != 0U)
  imuRequestCycleCount = 0U;
#endif

  if (tempCtrlEnable > 1U)
  {
    tempCtrlEnable = 0U;
  }

  if (tempCtrlTargetCdeg > IMU_APP_TEMP_CTRL_MAX_CDEG)
  {
    tempCtrlTargetCdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  }

  if (imuStateMutex != NULL)
  {
    (void)osMutexRelease(imuStateMutex);
  }

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  /* 虚拟传感器模式下，直接构造一份可用 IMU 初值，避免后续流程读到空数据。 */
  (void)memset((void *)&imu, 0, sizeof(imu));
  imu.can_id = 0x01U;
  imu.mst_id = 0x00U;
  imu.cur_temp = 25.0f;
  imu.update = 1U;
  VirtualSensor_App_Init();
  return;
#else
  imu_init(0x01U, 0x00U, &huart2);
  imu_uart_bind(&huart2);
#endif
}

void IMU_App_TaskStep(void)
{
  g_imu_task_step_count++;
  encode_app_state_t enc_state;
  uint8_t imu_data_valid;
  float imu_acc_x_mms2;
  float imu_acc_y_mms2;
  float imu_acc_z_mms2;
  float fused_vel_x_mms;
  float fused_vel_y_mms;
  float yaw_rad;
  float body_accel_x_mps2;
  float body_accel_y_mps2;
  float body_accel_z_mps2;
  float body_accel_x_filt_mps2;
  float body_accel_y_filt_mps2;
  float body_accel_z_filt_mps2;
  float diff_ax;
  float diff_ay;
  float diff_a_norm;
  float alpha_enc;
  uint8_t slip_flag;
  uint32_t now_tick;
  float accel_norm_mps2;
  float gyro_norm_rps;
  float body_accel_x_corr_mps2;
  float body_accel_y_corr_mps2;
  uint8_t imu_static_candidate;
  uint8_t imu_static_locked;
  float accel_world_x_mps2;
  float accel_world_y_mps2;
  float accel_world_z_mps2;
  float linear_accel_world_x_mps2;
  float linear_accel_world_y_mps2;
  float linear_accel_world_z_mps2;
  float yaw_rad_value;
  float pitch_rad_value;
  float roll_rad_value;
  float attitude_yaw_deg;
  float attitude_pitch_deg;
  float attitude_roll_deg;
  float raw_yaw_delta_deg;

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  virtual_sensor_snapshot_t snapshot;
#endif

  now_tick = osKernelGetTickCount();

#if (APP_VIRTUAL_SENSOR_ENABLE != 0U)
  /* 仿真模式下，用虚拟传感器输出直接刷新 IMU 原始观测量。 */
  VirtualSensor_App_GetSnapshot(&snapshot);
  imu.yaw = snapshot.yaw_deg;
  imu.pitch = snapshot.pitch_deg;
  imu.roll = snapshot.roll_deg;
  imu.accel[0] = snapshot.accel_x_mps2;
  imu.accel[1] = snapshot.accel_y_mps2;
  imu.accel[2] = snapshot.accel_z_mps2;
  imu.update = 1U;
  imuLastRxTick = now_tick;
#else
    if (now_tick >= imuBootActionTick)
  {
    if ((imuLastRequestTick == 0U) ||
        ((now_tick - imuLastRequestTick) >= IMU_APP_TASK_PERIOD_MS))
    {
      IMU_App_RequestAll();
    }
  }
#endif

  Encode_App_GetState(&enc_state);

#if (APP_VIRTUAL_SENSOR_ENABLE == 0U)
  if (imuRxTrace.last_update_tick != 0U)
  {
    imuLastRxTick = imuRxTrace.last_update_tick;
  }
#endif

  /* 超过接收超时阈值就认为当前 IMU 数据失效，避免旧数据继续参与积分。 */
  imu_data_valid = ((now_tick - imuLastRxTick) <= IMU_APP_RX_TIMEOUT_MS) ? 1U : 0U;

  /* IMU body axes are sign-aligned to the encoder body frame. */
  body_accel_x_mps2 = imu.accel[0] * APP_IMU_BODY_X_SIGN;
  body_accel_y_mps2 = imu.accel[1] * APP_IMU_BODY_Y_SIGN;
  body_accel_z_mps2 = imu.accel[2] * APP_IMU_BODY_Z_SIGN;

#if (APP_IMU_TRUST_SOURCE_ENABLE != 0U)
  body_accel_x_filt_mps2 = body_accel_x_mps2;
  body_accel_y_filt_mps2 = body_accel_y_mps2;
  body_accel_z_filt_mps2 = body_accel_z_mps2;
#else
  body_accel_x_filt_mps2 = IMU_App_KalmanUpdate(&imuAccelKalman[0], body_accel_x_mps2);
  body_accel_y_filt_mps2 = IMU_App_KalmanUpdate(&imuAccelKalman[1], body_accel_y_mps2);
  body_accel_z_filt_mps2 = IMU_App_KalmanUpdate(&imuAccelKalman[2], body_accel_z_mps2);
#endif

  accel_norm_mps2 = sqrtf(body_accel_x_filt_mps2 * body_accel_x_filt_mps2 +
                          body_accel_y_filt_mps2 * body_accel_y_filt_mps2 +
                          body_accel_z_filt_mps2 * body_accel_z_filt_mps2);
  gyro_norm_rps = sqrtf(imu.gyro[0] * imu.gyro[0] +
                        imu.gyro[1] * imu.gyro[1] +
                        imu.gyro[2] * imu.gyro[2]);

  imu_static_candidate = ((imu_data_valid != 0U) &&
                          (fabsf(enc_state.vel_body_x_mms) < IMU_APP_STATIC_ENC_VEL_MMS) &&
                          (fabsf(enc_state.vel_body_y_mms) < IMU_APP_STATIC_ENC_VEL_MMS) &&
                          (gyro_norm_rps < IMU_APP_STATIC_GYRO_RPS) &&
                          (fabsf(body_accel_x_filt_mps2) < IMU_APP_STATIC_ACC_XY_MPS2) &&
                          (fabsf(body_accel_y_filt_mps2) < IMU_APP_STATIC_ACC_XY_MPS2)) ? 1U : 0U;

  if (imu_static_candidate != 0U)
  {
    imuAccelBiasXMps2 += (body_accel_x_filt_mps2 - imuAccelBiasXMps2) * IMU_APP_BIAS_TRACK_ALPHA;
    imuAccelBiasYMps2 += (body_accel_y_filt_mps2 - imuAccelBiasYMps2) * IMU_APP_BIAS_TRACK_ALPHA;
    if (imuStaticConfirmCnt < IMU_APP_STATIC_CONFIRM_CNT)
    {
      imuStaticConfirmCnt++;
    }
  }
  else
  {
    imuStaticConfirmCnt = 0U;
  }

  imu_static_locked = (imuStaticConfirmCnt >= IMU_APP_STATIC_CONFIRM_CNT) ? 1U : 0U;

  body_accel_x_corr_mps2 = body_accel_x_filt_mps2 - imuAccelBiasXMps2;
  body_accel_y_corr_mps2 = body_accel_y_filt_mps2 - imuAccelBiasYMps2;

  if (fabsf(body_accel_x_corr_mps2) < IMU_APP_ACC_DEADBAND_MPS2)
  {
    body_accel_x_corr_mps2 = 0.0f;
  }
  if (fabsf(body_accel_y_corr_mps2) < IMU_APP_ACC_DEADBAND_MPS2)
  {
    body_accel_y_corr_mps2 = 0.0f;
  }

  imu_acc_x_mms2 = body_accel_x_corr_mps2 * IMU_APP_MPS2_TO_MMS2;
  imu_acc_y_mms2 = body_accel_y_corr_mps2 * IMU_APP_MPS2_TO_MMS2;
  imu_acc_z_mms2 = body_accel_z_filt_mps2 * IMU_APP_MPS2_TO_MMS2;

  attitude_yaw_deg = imu.yaw;
  attitude_pitch_deg = imu.pitch;
  attitude_roll_deg = imu.roll;

#if (APP_IMU_TRUST_SOURCE_ENABLE == 0U)
  if (IMU_App_IsQuaternionValid(imu.q[0], imu.q[1], imu.q[2], imu.q[3]) != 0U)
  {
    IMU_App_EulerFromQuaternion(imu.q[0],
                                imu.q[1],
                                imu.q[2],
                                imu.q[3],
                                &attitude_yaw_deg,
                                &attitude_pitch_deg,
                                &attitude_roll_deg);
    imuYawFallbackDeg = attitude_yaw_deg;
    imuLastRawYawDeg = attitude_yaw_deg;
    imuYawFallbackInit = 1U;
  }
  else
  {
    if (imuYawFallbackInit == 0U)
    {
      imuYawFallbackDeg = attitude_yaw_deg;
      imuLastRawYawDeg = attitude_yaw_deg;
      imuYawFallbackInit = 1U;
    }
    else
    {
      raw_yaw_delta_deg = IMU_App_WrapAngleDeg(attitude_yaw_deg - imuLastRawYawDeg);
      if (fabsf(raw_yaw_delta_deg) > 0.20f)
      {
        imuYawFallbackDeg = attitude_yaw_deg;
      }
      else
      {
        imuYawFallbackDeg += imu.gyro[2] * IMU_APP_DT_SEC * IMU_APP_RAD2DEG;
        imuYawFallbackDeg = IMU_App_WrapAngleDeg(imuYawFallbackDeg);
      }
      imuLastRawYawDeg = attitude_yaw_deg;
      attitude_yaw_deg = imuYawFallbackDeg;
    }
  }
#else
  (void)raw_yaw_delta_deg;
#endif
  IMU_App_TransformAccelToWorld(attitude_roll_deg,
                                attitude_pitch_deg,
                                attitude_yaw_deg,
                                body_accel_x_filt_mps2,
                                body_accel_y_filt_mps2,
                                body_accel_z_filt_mps2,
                                &accel_world_x_mps2,
                                &accel_world_y_mps2,
                                &accel_world_z_mps2);

  linear_accel_world_x_mps2 = accel_world_x_mps2;
  linear_accel_world_y_mps2 = accel_world_y_mps2;
  linear_accel_world_z_mps2 = accel_world_z_mps2 - IMU_APP_GRAVITY_MPS2;

  if (fabsf(body_accel_x_corr_mps2) < IMU_APP_INTEG_ACC_GATE_MPS2)
  {
    imu_acc_x_mms2 = 0.0f;
  }
  if (fabsf(body_accel_y_corr_mps2) < IMU_APP_INTEG_ACC_GATE_MPS2)
  {
    imu_acc_y_mms2 = 0.0f;
  }

  imuVelXFromAccMms += imu_acc_x_mms2 * IMU_APP_DT_SEC;
  imuVelYFromAccMms += imu_acc_y_mms2 * IMU_APP_DT_SEC;

  if (imu_static_locked != 0U)
  {
    imuVelXFromAccMms = 0.0f;
    imuVelYFromAccMms = 0.0f;
  }
  else if (imu_data_valid == 0U)
  {
    /* IMU 掉线时快速衰减积分速度，避免历史速度长期滞留。 */
    imuVelXFromAccMms *= 0.9f;
    imuVelYFromAccMms *= 0.9f;
  }
  else if ((fabsf(enc_state.vel_body_x_mms) < IMU_APP_STATIC_ENC_VEL_MMS) &&
           (fabsf(enc_state.vel_body_y_mms) < IMU_APP_STATIC_ENC_VEL_MMS))
  {
    imuVelXFromAccMms *= IMU_APP_VEL_DECAY_IDLE;
    imuVelYFromAccMms *= IMU_APP_VEL_DECAY_IDLE;
  }
  else
  {
    imuVelXFromAccMms *= IMU_APP_VEL_DECAY_MOVING;
    imuVelYFromAccMms *= IMU_APP_VEL_DECAY_MOVING;
  }

  if (imuVelXFromAccMms > IMU_APP_VEL_LIMIT_MMS)
  {
    imuVelXFromAccMms = IMU_APP_VEL_LIMIT_MMS;
  }
  else if (imuVelXFromAccMms < -IMU_APP_VEL_LIMIT_MMS)
  {
    imuVelXFromAccMms = -IMU_APP_VEL_LIMIT_MMS;
  }

  if (imuVelYFromAccMms > IMU_APP_VEL_LIMIT_MMS)
  {
    imuVelYFromAccMms = IMU_APP_VEL_LIMIT_MMS;
  }
  else if (imuVelYFromAccMms < -IMU_APP_VEL_LIMIT_MMS)
  {
    imuVelYFromAccMms = -IMU_APP_VEL_LIMIT_MMS;
  }

  diff_ax = enc_state.slip_acc_body_x_mms2 - imu_acc_x_mms2;
  diff_ay = enc_state.slip_acc_body_y_mms2 - imu_acc_y_mms2;
  diff_a_norm = sqrtf(diff_ax * diff_ax + diff_ay * diff_ay);
  slip_flag = ((enc_state.slip_flag != 0U) || (diff_a_norm > IMU_APP_ACC_DIFF_SLIP_MMS2)) ? 1U : 0U;
  alpha_enc = (slip_flag != 0U) ? IMU_APP_ALPHA_ENCODER_SLIP : IMU_APP_ALPHA_ENCODER_NORMAL;

  fused_vel_x_mms = alpha_enc * enc_state.vel_body_x_mms + (1.0f - alpha_enc) * imuVelXFromAccMms;
  fused_vel_y_mms = alpha_enc * enc_state.vel_body_y_mms + (1.0f - alpha_enc) * imuVelYFromAccMms;

  yaw_rad = attitude_yaw_deg * IMU_APP_DEG2RAD;
  yaw_rad_value = yaw_rad;
  pitch_rad_value = attitude_pitch_deg * IMU_APP_DEG2RAD;
  roll_rad_value = attitude_roll_deg * IMU_APP_DEG2RAD;

  if (imuStateMutex != NULL)
  {
    (void)osMutexAcquire(imuStateMutex, osWaitForever);
  }

  imuState.yaw_deg = attitude_yaw_deg;
  imuState.pitch_deg = attitude_pitch_deg;
  imuState.roll_deg = attitude_roll_deg;
  imuState.data_valid = imu_data_valid;
  imuState.accel_x_mps2 = body_accel_x_filt_mps2;
  imuState.accel_y_mps2 = body_accel_y_filt_mps2;
  imuState.accel_z_mps2 = body_accel_z_filt_mps2;
  imuState.gyro_x_rps = imu.gyro[0];
  imuState.gyro_y_rps = imu.gyro[1];
  imuState.gyro_z_rps = imu.gyro[2];
  imuState.quat_w = imu.q[0];
  imuState.quat_x = imu.q[1];
  imuState.quat_y = imu.q[2];
  imuState.quat_z = imu.q[3];
  imuState.yaw_rad = yaw_rad_value;
  imuState.pitch_rad = pitch_rad_value;
  imuState.roll_rad = roll_rad_value;
  imuState.accel_norm_mps2 = accel_norm_mps2;
  imuState.gyro_norm_rps = gyro_norm_rps;
  imuState.accel_world_x_mps2 = accel_world_x_mps2;
  imuState.accel_world_y_mps2 = accel_world_y_mps2;
  imuState.accel_world_z_mps2 = accel_world_z_mps2;
  imuState.linear_accel_world_x_mps2 = linear_accel_world_x_mps2;
  imuState.linear_accel_world_y_mps2 = linear_accel_world_y_mps2;
  imuState.linear_accel_world_z_mps2 = linear_accel_world_z_mps2;
  imuState.yaw_rate_rps = imu.gyro[2];
  imuState.yaw_rate_dps = imu.gyro[2] * (180.0f / IMU_APP_PI);
  imuState.fused_vel_body_x_mms = fused_vel_x_mms;
  imuState.fused_vel_body_y_mms = fused_vel_y_mms;
  imuState.imu_vel_body_x_mms = imuVelXFromAccMms;
  imuState.imu_vel_body_y_mms = imuVelYFromAccMms;
  imuState.fused_pos_world_x_mm = enc_state.pos_world_x_mm;
  imuState.fused_pos_world_y_mm = enc_state.pos_world_y_mm;
  imuState.slip_flag = slip_flag;
  imuState.motion_state = IMU_App_ClassifyMotion(body_accel_x_filt_mps2,
                                                 body_accel_y_filt_mps2,
                                                 enc_state.vel_body_x_mms,
                                                 enc_state.vel_body_y_mms,
                                                 slip_flag);
  imuState.last_rx_tick = imuLastRxTick;
  imuState.temperature_degC = imu.cur_temp;

  if (imuStateMutex != NULL)
  {
    (void)osMutexRelease(imuStateMutex);
  }

  (void)imu_acc_z_mms2;
}

void IMU_App_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  /* G4 version uses USART2 for the new IMU. Old CAN IMU frames are intentionally ignored. */
  (void)header;
  (void)data;
}

#if (APP_IMU_TASK_ENABLE == 0U)
static void IMU_App_BuildDirectState(imu_app_state_t *out_state)
{
  uint32_t now_tick;
  uint32_t last_rx_tick;
  uint8_t data_valid;
  float accel_x;
  float accel_y;
  float accel_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;

  if (out_state == NULL)
  {
    return;
  }

  now_tick = osKernelGetTickCount();
  last_rx_tick = imuRxTrace.last_update_tick;
  data_valid = ((imu.update != 0U) && ((now_tick - last_rx_tick) <= IMU_APP_RX_TIMEOUT_MS)) ? 1U : 0U;

  accel_x = imu.accel[0] * APP_IMU_BODY_X_SIGN;
  accel_y = imu.accel[1] * APP_IMU_BODY_Y_SIGN;
  accel_z = imu.accel[2] * APP_IMU_BODY_Z_SIGN;
  gyro_x = imu.gyro[0];
  gyro_y = imu.gyro[1];
  gyro_z = imu.gyro[2];

  (void)memset(out_state, 0, sizeof(*out_state));
  out_state->data_valid = data_valid;
  out_state->yaw_deg = imu.yaw;
  out_state->pitch_deg = imu.pitch;
  out_state->roll_deg = imu.roll;
  out_state->accel_x_mps2 = accel_x;
  out_state->accel_y_mps2 = accel_y;
  out_state->accel_z_mps2 = accel_z;
  out_state->gyro_x_rps = gyro_x;
  out_state->gyro_y_rps = gyro_y;
  out_state->gyro_z_rps = gyro_z;
  out_state->quat_w = imu.q[0];
  out_state->quat_x = imu.q[1];
  out_state->quat_y = imu.q[2];
  out_state->quat_z = imu.q[3];
  out_state->yaw_rad = imu.yaw * IMU_APP_DEG2RAD;
  out_state->pitch_rad = imu.pitch * IMU_APP_DEG2RAD;
  out_state->roll_rad = imu.roll * IMU_APP_DEG2RAD;
  out_state->accel_norm_mps2 = sqrtf((accel_x * accel_x) + (accel_y * accel_y) + (accel_z * accel_z));
  out_state->gyro_norm_rps = sqrtf((gyro_x * gyro_x) + (gyro_y * gyro_y) + (gyro_z * gyro_z));
  out_state->accel_world_x_mps2 = accel_x;
  out_state->accel_world_y_mps2 = accel_y;
  out_state->accel_world_z_mps2 = accel_z;
  out_state->linear_accel_world_x_mps2 = accel_x;
  out_state->linear_accel_world_y_mps2 = accel_y;
  out_state->linear_accel_world_z_mps2 = accel_z;
  out_state->yaw_rate_rps = gyro_z;
  out_state->yaw_rate_dps = gyro_z * (180.0f / IMU_APP_PI);
  out_state->motion_state = IMU_APP_MOTION_STATIONARY;
  out_state->last_rx_tick = last_rx_tick;
  out_state->temperature_degC = imu.cur_temp;
}
#endif
void IMU_App_GetState(imu_app_state_t *out_state)
{
  if (out_state == NULL)
  {
    return;
  }

#if (APP_IMU_TASK_ENABLE == 0U)
  IMU_App_BuildDirectState(out_state);
#else
  if (imuStateMutex != NULL)
  {
    (void)osMutexAcquire(imuStateMutex, osWaitForever);
  }

  (void)memcpy(out_state, (const void *)&imuState, sizeof(imu_app_state_t));

  if (imuStateMutex != NULL)
  {
    (void)osMutexRelease(imuStateMutex);
  }
#endif
}

void IMU_App_GetRawDriverState(imu_t *out_imu_raw)
{
  if (out_imu_raw == NULL)
  {
    return;
  }

  (void)memcpy((void *)out_imu_raw, (const void *)&imu, sizeof(imu_t));
}

HAL_StatusTypeDef IMU_App_SetTempControl(uint8_t enable, uint16_t target_temp_cdeg)
{
  if ((enable > 1U) || (target_temp_cdeg > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return HAL_ERROR;
  }

  if (imuStateMutex != NULL)
  {
    (void)osMutexAcquire(imuStateMutex, osWaitForever);
  }

  tempCtrlEnable = enable;
  tempCtrlTargetCdeg = target_temp_cdeg;

  if (imuStateMutex != NULL)
  {
    (void)osMutexRelease(imuStateMutex);
  }

#if (APP_VIRTUAL_SENSOR_ENABLE == 0U)
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_ENABLE, (uint32_t)enable);
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_TARGET, (uint32_t)target_temp_cdeg);
#endif

  return HAL_OK;
}

void IMU_App_GetTempControl(uint8_t *enable, uint16_t *target_temp_cdeg)
{
  if (imuStateMutex != NULL)
  {
    (void)osMutexAcquire(imuStateMutex, osWaitForever);
  }

  if (enable != NULL)
  {
    *enable = tempCtrlEnable;
  }

  if (target_temp_cdeg != NULL)
  {
    *target_temp_cdeg = tempCtrlTargetCdeg;
  }

  if (imuStateMutex != NULL)
  {
    (void)osMutexRelease(imuStateMutex);
  }
}

void IMU_App_Task(void *argument)
{
  uint32_t next_wake_tick;

  (void)argument;
  g_imu_task_entry_count++;
  next_wake_tick = osKernelGetTickCount();
  IMU_App_Init();

  for (;;)
  {
    IMU_App_TaskStep();
    next_wake_tick += IMU_APP_TASK_PERIOD_MS;
    (void)osDelayUntil(next_wake_tick);
  }
}
