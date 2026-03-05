#include "encode_app.h"

#include "AS5048.h"
#include "dm_imu.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* Encoder channel IDs and direction signs.
 * 编码器通道ID与方向符号约定。 */
#define ENCODE_APP_SENSOR_ID_1                 (1U)
#define ENCODE_APP_SENSOR_ID_2                 (2U)
#define ENCODE_APP_SENSOR1_SIGN                (+1.0f)
#define ENCODE_APP_SENSOR2_SIGN                (-1.0f)

/* Numeric constants.
 * 数值计算常量。 */
#define ENCODE_APP_PI                          (3.14159265359f)
#define ENCODE_APP_DEG2RAD                     (0.01745329252f)
#define ENCODE_APP_INV_DT                      (500.0f)   /* 1 / 0.002s */
#define ENCODE_APP_EPSILON                     (1e-5f)

/* AS5048 full/half range.
 * AS5048整圈/半圈计数范围。 */
#define ENCODE_APP_ENCODER_FULL_SCALE_CNT      (16384)
#define ENCODE_APP_ENCODER_HALF_SCALE_CNT      (8192)

/* Slip detection thresholds.
 * 打滑检测阈值。 */
#define ENCODE_APP_MIN_MOVE_SPEED_MMS          (20.0f)
#define ENCODE_APP_SLIP_ACC_DIFF_MMS2          (1800.0f)
#define ENCODE_APP_IMU_ACCEL_SCALE_MMS2        (1000.0f) /* m/s^2 -> mm/s^2 */

/* Shared runtime state.
 * 共享运行时状态。 */
static volatile encode_app_state_t g_encode_state;
/* Previous velocity for acceleration derivation.
 * 用于计算加速度的上一周期速度。 */
static float g_prev_vel_x_mms = 0.0f;
static float g_prev_vel_y_mms = 0.0f;
/* Mutex that protects g_encode_state and calibration parameters.
 * 保护状态与标定参数的互斥锁。 */
static osMutexId_t g_encode_state_mutex = NULL;

/* Runtime geometry calibration parameters.
 * 运行时几何标定参数。 */
static float g_radius_id1_mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
static float g_radius_id2_mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
static float g_wheel_angle_deg = ENCODE_APP_WHEEL_ANGLE_DEG;

/* Previous absolute angles (for wrap-safe delta).
 * 上一周期绝对角度（用于回卷安全差分）。 */
static int32_t g_prev_angle_cnt_id1 = 0;
static int32_t g_prev_angle_cnt_id2 = 0;
/* Whether previous angles are initialized.
 * 上一周期角度是否完成初始化。 */
static uint8_t g_angle_initialized = 0U;

/**
 * @brief Clamp float into [min_v, max_v].
 * @brief 浮点值钳制到[min_v, max_v]。
 */
static float Encode_App_ClampF(float value, float min_v, float max_v)
{
  /* Lower bound guard. / 下限保护。 */
  if (value < min_v)
  {
    return min_v;
  }

  /* Upper bound guard. / 上限保护。 */
  if (value > max_v)
  {
    return max_v;
  }

  /* Value in range. / 范围内直接返回。 */
  return value;
}

/**
 * @brief Normalize raw count delta into half-scale range.
 * @brief 将原始计数差归一化到半圈范围内。
 */
static int32_t Encode_App_NormalizeDeltaCount(int32_t raw_delta_cnt)
{
  /* If crossed zero in positive direction, subtract one full turn.
   * 若正向跨零导致差值过大，减去一圈计数。 */
  if (raw_delta_cnt > ENCODE_APP_ENCODER_HALF_SCALE_CNT)
  {
    return raw_delta_cnt - ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  /* If crossed zero in negative direction, add one full turn.
   * 若反向跨零导致差值过小，加上一圈计数。 */
  if (raw_delta_cnt < -ENCODE_APP_ENCODER_HALF_SCALE_CNT)
  {
    return raw_delta_cnt + ENCODE_APP_ENCODER_FULL_SCALE_CNT;
  }

  /* No wrap-around, keep original delta.
   * 未跨零，保持原差值。 */
  return raw_delta_cnt;
}

/**
 * @brief Convert one count into tangential mm displacement.
 * @brief 将1个计数转换为轮面切向位移（mm）。
 */
static float Encode_App_GetMmPerCount(float wheel_radius_mm)
{
  /* Circumference / counts_per_rev.
   * 每计数位移 = 轮周长 / 单圈计数。 */
  return (2.0f * ENCODE_APP_PI * wheel_radius_mm) / ENCODE_APP_COUNTS_PER_REV;
}

/**
 * @brief Map two wheel increments to body-frame X/Y increments.
 * @brief 将两路轮增量映射到机体系X/Y增量。
 *
 * Uses non-orthogonal dual-wheel model from the paper:
 * d1, d2 are projections along wheel directions.
 * 使用论文中的非正交双轮模型，d1/d2为轮方向投影位移。
 */
static void Encode_App_AuxToBody(float d_id1_mm,
                                 float d_id2_mm,
                                 float *dx_body_mm,
                                 float *dy_body_mm)
{
  /* Clamp angle to valid physical calibration range.
   * 对夹角做有效范围钳制。 */
  float angle_deg = Encode_App_ClampF(g_wheel_angle_deg,
                                      ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                      ENCODE_APP_WHEEL_ANGLE_MAX_DEG);
  /* Half included angle in radians.
   * 半夹角（弧度）。 */
  float half_rad = 0.5f * angle_deg * ENCODE_APP_DEG2RAD;
  float sin_half = sinf(half_rad);
  float cos_half = cosf(half_rad);

  /* Avoid divide-by-zero when calibration is near singular region.
   * 避免奇异角附近除零。 */
  if (fabsf(sin_half) < ENCODE_APP_EPSILON)
  {
    sin_half = (sin_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }
  if (fabsf(cos_half) < ENCODE_APP_EPSILON)
  {
    cos_half = (cos_half >= 0.0f) ? ENCODE_APP_EPSILON : -ENCODE_APP_EPSILON;
  }

  /* Engineering axis convention:
   * +Y is along the angle bisector of two wheel directions.
   * 工程坐标约定：
   * 机体+Y沿两编码器方向夹角平分线。 */
  *dx_body_mm = (d_id2_mm - d_id1_mm) / (2.0f * sin_half);
  *dy_body_mm = (d_id2_mm + d_id1_mm) / (2.0f * cos_half);
}

/**
 * @brief Rotate body-frame increment to world frame.
 * @brief 将机体系增量按航向角旋转到世界系。
 */
static void Encode_App_BodyToWorld(float yaw_deg,
                                   float dx_body_mm,
                                   float dy_body_mm,
                                   float *dx_world_mm,
                                   float *dy_world_mm)
{
  /* Degree -> radian.
   * 角度转弧度。 */
  float yaw_rad = yaw_deg * ENCODE_APP_DEG2RAD;
  /* Trigonometric cache.
   * 三角函数缓存。 */
  float c = cosf(yaw_rad);
  float s = sinf(yaw_rad);

  /* 2D rotation transform.
   * 二维旋转变换。 */
  *dx_world_mm = c * dx_body_mm - s * dy_body_mm;
  *dy_world_mm = s * dx_body_mm + c * dy_body_mm;
}

/**
 * @brief Evaluate slip via encoder-vs-IMU acceleration mismatch.
 * @brief 通过编码器与IMU加速度不一致性判定打滑。
 */
static uint8_t Encode_App_EvalSlip(float acc_enc_x_mms2,
                                   float acc_enc_y_mms2,
                                   float vel_enc_x_mms,
                                   float vel_enc_y_mms)
{
  /* Convert IMU acceleration from m/s^2 to mm/s^2.
   * 将IMU加速度从m/s^2换算到mm/s^2。 */
  float imu_ax_mms2 = imu.accel[0] * ENCODE_APP_IMU_ACCEL_SCALE_MMS2;
  float imu_ay_mms2 = imu.accel[1] * ENCODE_APP_IMU_ACCEL_SCALE_MMS2;

  /* Speed norm to avoid false positives while almost stationary.
   * 速度模长用于剔除近静止时误判。 */
  float speed_norm = sqrtf(vel_enc_x_mms * vel_enc_x_mms + vel_enc_y_mms * vel_enc_y_mms);

  /* Acceleration difference vector.
   * 加速度差向量。 */
  float diff_x = acc_enc_x_mms2 - imu_ax_mms2;
  float diff_y = acc_enc_y_mms2 - imu_ay_mms2;
  float acc_diff_norm = sqrtf(diff_x * diff_x + diff_y * diff_y);

  /* Slip condition:
   * - speed above minimum movement threshold
   * - accel mismatch above threshold
   * 打滑条件：
   * - 运动速度超过最小阈值
   * - 加速度不一致超过阈值 */
  if ((speed_norm > ENCODE_APP_MIN_MOVE_SPEED_MMS) &&
      (acc_diff_norm > ENCODE_APP_SLIP_ACC_DIFF_MMS2))
  {
    return 1U;
  }

  /* Otherwise no slip.
   * 否则判定不打滑。 */
  return 0U;
}

void Encode_App_Init(void)
{
  /* Create mutex once.
   * 仅首次创建互斥锁。 */
  if (g_encode_state_mutex == NULL)
  {
    g_encode_state_mutex = osMutexNew(NULL);
  }

  /* Lock before reset.
   * 重置前加锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_encode_state_mutex, osWaitForever);
  }

  /* Clear runtime state snapshot.
   * 清零运行状态快照。 */
  (void)memset((void *)&g_encode_state, 0, sizeof(g_encode_state));
  /* Reset derivative history.
   * 重置速度历史（用于加速度计算）。 */
  g_prev_vel_x_mms = 0.0f;
  g_prev_vel_y_mms = 0.0f;
  /* Restore default calibration.
   * 恢复默认几何标定。 */
  g_radius_id1_mm = ENCODE_APP_WHEEL_RADIUS_ID1_MM;
  g_radius_id2_mm = ENCODE_APP_WHEEL_RADIUS_ID2_MM;
  g_wheel_angle_deg = ENCODE_APP_WHEEL_ANGLE_DEG;
  /* Reset previous counts.
   * 清零上一帧角度。 */
  g_prev_angle_cnt_id1 = 0;
  g_prev_angle_cnt_id2 = 0;
  g_angle_initialized = 0U;

  /* Unlock after reset.
   * 重置完成后解锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexRelease(g_encode_state_mutex);
  }

  /* Trigger first sensor refresh.
   * 主动读取一次编码器数据。 */
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_1);
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_2);

  /* Seed previous angle with current absolute angle.
   * 用当前绝对角度初始化上一帧角度。 */
  g_prev_angle_cnt_id1 = AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].angle;
  g_prev_angle_cnt_id2 = AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].angle;
  g_angle_initialized = 1U;
}

void Encode_App_TaskStep(void)
{
  /* mm per count conversion for each sensor.
   * 两路编码器每计数对应位移。 */
  float mm_per_count_id1;
  float mm_per_count_id2;
  /* Raw wrapped count deltas.
   * 回卷修正后的计数增量。 */
  int32_t raw1;
  int32_t raw2;
  /* Current absolute angles.
   * 当前绝对角度计数。 */
  int32_t cur_angle_id1;
  int32_t cur_angle_id2;
  /* Wheel tangential increments.
   * 两轮切向位移增量。 */
  float d1_mm;
  float d2_mm;
  /* Body/world increments.
   * 机体系/世界系位移增量。 */
  float dx_body_mm;
  float dy_body_mm;
  float dx_world_mm;
  float dy_world_mm;
  /* Body velocity/acceleration.
   * 机体系速度与加速度。 */
  float vel_x_mms;
  float vel_y_mms;
  float acc_x_mms2;
  float acc_y_mms2;

  /* Refresh absolute angle from both AS5048 sensors.
   * 刷新两路AS5048绝对角度。 */
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_1);
  AS5048_getREGValue(ENCODE_APP_SENSOR_ID_2);

  /* Read current angles from driver shadow data.
   * 从驱动缓存读取当前角度。 */
  cur_angle_id1 = AS5048s[ENCODE_APP_SENSOR_ID_1 - 1].angle;
  cur_angle_id2 = AS5048s[ENCODE_APP_SENSOR_ID_2 - 1].angle;

  /* First-cycle guard: only seed history, no odometry output.
   * 首次保护：仅建立历史，不输出位移。 */
  if (g_angle_initialized == 0U)
  {
    g_prev_angle_cnt_id1 = cur_angle_id1;
    g_prev_angle_cnt_id2 = cur_angle_id2;
    g_angle_initialized = 1U;
    return;
  }

  /* Compute wrap-safe count deltas.
   * 计算抗回卷计数差分。 */
  raw1 = Encode_App_NormalizeDeltaCount(cur_angle_id1 - g_prev_angle_cnt_id1);
  raw2 = Encode_App_NormalizeDeltaCount(cur_angle_id2 - g_prev_angle_cnt_id2);
  /* Update previous absolute angle for next cycle.
   * 更新历史角度供下一周期使用。 */
  g_prev_angle_cnt_id1 = cur_angle_id1;
  g_prev_angle_cnt_id2 = cur_angle_id2;

  /* Compute scale from count to mm.
   * 计算计数到毫米的比例。 */
  mm_per_count_id1 = Encode_App_GetMmPerCount(g_radius_id1_mm);
  mm_per_count_id2 = Encode_App_GetMmPerCount(g_radius_id2_mm);

  /* Convert count delta to wheel displacement.
   * 计数增量转为轮位移，并应用方向符号。 */
  d1_mm = ((float)raw1) * mm_per_count_id1 * ENCODE_APP_SENSOR1_SIGN;
  d2_mm = ((float)raw2) * mm_per_count_id2 * ENCODE_APP_SENSOR2_SIGN;

  /* Project to body and then world frame.
   * 先投影到机体系，再旋转到世界系。 */
  Encode_App_AuxToBody(d1_mm, d2_mm, &dx_body_mm, &dy_body_mm);
  Encode_App_BodyToWorld(imu.yaw, dx_body_mm, dy_body_mm, &dx_world_mm, &dy_world_mm);

  /* Differentiate displacement to velocity/acceleration.
   * 对位移做离散差分得到速度与加速度。 */
  vel_x_mms = dx_body_mm * ENCODE_APP_INV_DT;
  vel_y_mms = dy_body_mm * ENCODE_APP_INV_DT;
  acc_x_mms2 = (vel_x_mms - g_prev_vel_x_mms) * ENCODE_APP_INV_DT;
  acc_y_mms2 = (vel_y_mms - g_prev_vel_y_mms) * ENCODE_APP_INV_DT;
  /* Store velocity history for next step.
   * 保存速度历史供下一周期计算加速度。 */
  g_prev_vel_x_mms = vel_x_mms;
  g_prev_vel_y_mms = vel_y_mms;

  /* Lock state before writing snapshot.
   * 写入共享状态前加锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_encode_state_mutex, osWaitForever);
  }

  /* Write raw and per-wheel increments.
   * 写入原始增量与轮增量。 */
  g_encode_state.raw_delta_cnt_id1 = raw1;
  g_encode_state.raw_delta_cnt_id2 = raw2;
  g_encode_state.delta_id1_mm = d1_mm;
  g_encode_state.delta_id2_mm = d2_mm;
  g_encode_state.delta_body_x_mm = dx_body_mm;
  g_encode_state.delta_body_y_mm = dy_body_mm;

  /* Integrate positions in both frames.
   * 在机体系与世界系做位置积分。 */
  g_encode_state.pos_body_x_mm += dx_body_mm;
  g_encode_state.pos_body_y_mm += dy_body_mm;
  g_encode_state.pos_world_x_mm += dx_world_mm;
  g_encode_state.pos_world_y_mm += dy_world_mm;

  /* Update velocity, acceleration, and slip flag.
   * 更新速度、加速度与打滑判定。 */
  g_encode_state.vel_body_x_mms = vel_x_mms;
  g_encode_state.vel_body_y_mms = vel_y_mms;
  g_encode_state.acc_body_x_mms2 = acc_x_mms2;
  g_encode_state.acc_body_y_mms2 = acc_y_mms2;
  g_encode_state.slip_flag = Encode_App_EvalSlip(acc_x_mms2, acc_y_mms2, vel_x_mms, vel_y_mms);

  /* Unlock after write.
   * 写入完成后解锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexRelease(g_encode_state_mutex);
  }
}

void Encode_App_GetState(encode_app_state_t *out_state)
{
  /* Null-guard for caller output pointer.
   * 输出指针空值保护。 */
  if (out_state == NULL)
  {
    return;
  }

  /* Lock before snapshot copy.
   * 复制快照前加锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_encode_state_mutex, osWaitForever);
  }

  /* Copy one full snapshot atomically under mutex.
   * 在互斥锁保护下一次性复制完整快照。 */
  (void)memcpy(out_state, (const void *)&g_encode_state, sizeof(encode_app_state_t));

  /* Unlock after copy.
   * 复制后解锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexRelease(g_encode_state_mutex);
  }
}

void Encode_App_SetGeometry(float radius_id1_mm, float radius_id2_mm, float wheel_angle_deg)
{
  /* Reject non-physical radius parameters.
   * 半径非正值时直接拒绝。 */
  if ((radius_id1_mm <= 0.0f) || (radius_id2_mm <= 0.0f))
  {
    return;
  }

  /* Lock before updating calibration.
   * 更新标定参数前加锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_encode_state_mutex, osWaitForever);
  }

  /* Update radii and clamp wheel angle.
   * 更新轮半径并钳制夹角范围。 */
  g_radius_id1_mm = radius_id1_mm;
  g_radius_id2_mm = radius_id2_mm;
  g_wheel_angle_deg = Encode_App_ClampF(wheel_angle_deg,
                                        ENCODE_APP_WHEEL_ANGLE_MIN_DEG,
                                        ENCODE_APP_WHEEL_ANGLE_MAX_DEG);

  /* Unlock after update.
   * 参数更新后解锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexRelease(g_encode_state_mutex);
  }
}

void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg)
{
  /* Lock before reading shared calibration.
   * 读取共享标定前加锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_encode_state_mutex, osWaitForever);
  }

  /* Return ID1 radius if pointer is valid.
   * 若输出指针有效，返回ID1半径。 */
  if (radius_id1_mm != NULL)
  {
    *radius_id1_mm = g_radius_id1_mm;
  }

  /* Return ID2 radius if pointer is valid.
   * 若输出指针有效，返回ID2半径。 */
  if (radius_id2_mm != NULL)
  {
    *radius_id2_mm = g_radius_id2_mm;
  }

  /* Return included angle if pointer is valid.
   * 若输出指针有效，返回夹角。 */
  if (wheel_angle_deg != NULL)
  {
    *wheel_angle_deg = g_wheel_angle_deg;
  }

  /* Unlock after read.
   * 读取结束后解锁。 */
  if (g_encode_state_mutex != NULL)
  {
    (void)osMutexRelease(g_encode_state_mutex);
  }
}
