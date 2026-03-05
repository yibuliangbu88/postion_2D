#include "fusion_app.h"

#include "encode_app.h"
#include "lidar_app.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* Fixed-step interval for 500Hz loop. / 500Hz固定步长（秒）。 */
#define FUSION_APP_DT_SEC                    (0.002f)

/* Terrain compensation tuning parameters. / 地形补偿调参参数。 */
#define FUSION_APP_HEIGHT_DEADBAND_MM        (3.0f)
#define FUSION_APP_HEIGHT_GAIN               (0.0025f)
#define FUSION_APP_SCALE_MIN                 (0.85f)
#define FUSION_APP_SCALE_MAX                 (1.15f)

/* Degree-to-radian factor. / 角度转弧度系数。 */
#define FUSION_APP_DEG2RAD                   (0.01745329252f)

/* Shared fusion output state. / 融合输出共享状态。 */
static volatile fusion_app_state_t g_fusion_state;
/* Mutex for protecting g_fusion_state. / 保护g_fusion_state的互斥锁。 */
static osMutexId_t g_fusion_state_mutex = NULL;

/* Previous yaw sample for midpoint-heading integration.
 * 用于中值航向积分的上一时刻航向角。 */
static float g_prev_yaw_deg = 0.0f;
/* Whether previous yaw is initialized. / 上一帧航向角是否已初始化。 */
static uint8_t g_prev_yaw_valid = 0U;

/**
 * @brief Clamp input value to [min_v, max_v].
 * @brief 将输入限制在[min_v, max_v]范围内。
 */
static float Fusion_App_Clamp(float value, float min_v, float max_v)
{
  /* If value below lower bound, return lower bound. / 低于下限则返回下限。 */
  if (value < min_v)
  {
    return min_v;
  }

  /* If value above upper bound, return upper bound. / 高于上限则返回上限。 */
  if (value > max_v)
  {
    return max_v;
  }

  /* Value already in range. / 范围内则原样返回。 */
  return value;
}

/**
 * @brief Wrap yaw delta into [-180, 180] degrees.
 * @brief 将航向角差归一化到[-180, 180]度。
 */
static float Fusion_App_WrapYawDelta(float delta_deg)
{
  /* Remove full turns until within upper bound. / 去除整圈直到不大于180度。 */
  while (delta_deg > 180.0f)
  {
    delta_deg -= 360.0f;
  }

  /* Add full turns until within lower bound. / 增加整圈直到不小于-180度。 */
  while (delta_deg < -180.0f)
  {
    delta_deg += 360.0f;
  }

  /* Return normalized delta. / 返回归一化结果。 */
  return delta_deg;
}

/**
 * @brief Compute terrain scale from lidar height.
 * @brief 根据ToF高度计算地形补偿缩放因子。
 */
static float Fusion_App_ComputeTerrainScale(const lidar_app_state_t *lidar_state)
{
  /* Default: no compensation. / 默认不补偿。 */
  float scale = 1.0f;

  /* Invalid input or invalid lidar sample -> keep default scale.
   * 无输入或激光数据无效时，保持1.0。 */
  if ((lidar_state == NULL) || (lidar_state->valid == 0U))
  {
    return scale;
  }

  {
    /* Height error relative to reference ground distance.
     * 当前高度相对参考高度的偏差。 */
    float height_err = lidar_state->filtered_distance_mm - FUSION_APP_REF_GROUND_MM;

    /* Ignore tiny fluctuation in deadband.
     * 死区内的小波动不参与补偿。 */
    if (fabsf(height_err) > FUSION_APP_HEIGHT_DEADBAND_MM)
    {
      /* Linear compensation model.
       * 线性缩放补偿模型。 */
      scale = 1.0f - (height_err * FUSION_APP_HEIGHT_GAIN);
    }
  }

  /* Hard-limit scale for stability.
   * 对补偿系数做上下限钳制，避免异常。 */
  return Fusion_App_Clamp(scale, FUSION_APP_SCALE_MIN, FUSION_APP_SCALE_MAX);
}

void Fusion_App_Init(void)
{
  /* Create mutex once.
   * 仅首次创建互斥锁。 */
  if (g_fusion_state_mutex == NULL)
  {
    g_fusion_state_mutex = osMutexNew(NULL);
  }

  /* Lock state before initialization if mutex exists.
   * 若互斥锁存在，先上锁再初始化状态。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_fusion_state_mutex, osWaitForever);
  }

  /* Clear all state fields.
   * 清零所有融合状态字段。 */
  (void)memset((void *)&g_fusion_state, 0, sizeof(g_fusion_state));
  /* Reset yaw history.
   * 重置航向角历史。 */
  g_prev_yaw_deg = 0.0f;
  g_prev_yaw_valid = 0U;

  /* Unlock after init.
   * 初始化结束后解锁。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexRelease(g_fusion_state_mutex);
  }
}

void Fusion_App_TaskStep(void)
{
  /* Local copy of encoder state.
   * 本周期编码器状态快照。 */
  encode_app_state_t enc_state;
  /* Local copy of IMU state.
   * 本周期IMU状态快照。 */
  imu_app_state_t imu_state;
  /* Local copy of lidar state.
   * 本周期ToF状态快照。 */
  lidar_app_state_t lidar_state;

  /* Terrain compensation scale.
   * 地形补偿系数。 */
  float terrain_scale;
  /* Compensated body-frame displacement increments.
   * 补偿后的机体系位移增量。 */
  float delta_x_comp_mm;
  float delta_y_comp_mm;

  /* Yaw delta and midpoint yaw for integration.
   * 航向差与中值航向角。 */
  float yaw_delta_deg;
  float yaw_mid_deg;

  /* Yaw in radians and trig cache.
   * 航向弧度值及三角函数缓存。 */
  float yaw_rad;
  float cos_yaw;
  float sin_yaw;

  /* Rotated world-frame increments.
   * 旋转到世界系后的位移增量。 */
  float delta_x_world_mm;
  float delta_y_world_mm;

  /* Final slip flag from IMU and encoder.
   * IMU与编码器联合打滑标志。 */
  uint8_t slip_flag;

  /* Read producer states once at task beginning.
   * 任务开始时读取各传感器状态快照。 */
  Encode_App_GetState(&enc_state);
  IMU_App_GetState(&imu_state);
  Lidar_App_GetState(&lidar_state);

  /* Paper-style step 1:
   * use odometer body increment and apply terrain compensation.
   * 论文步骤1：使用编码器机体系增量并进行地形高度补偿。 */
  terrain_scale = Fusion_App_ComputeTerrainScale(&lidar_state);
  delta_x_comp_mm = enc_state.delta_body_x_mm * terrain_scale;
  delta_y_comp_mm = enc_state.delta_body_y_mm * terrain_scale;

  /* Paper-style step 2:
   * use midpoint heading from two adjacent yaw samples.
   * 论文步骤2：使用相邻两帧航向角中值进行坐标旋转。 */
  if (g_prev_yaw_valid == 0U)
  {
    /* First valid sample: no delta available yet.
     * 首帧无历史差分，直接使用当前值。 */
    yaw_delta_deg = 0.0f;
    yaw_mid_deg = imu_state.yaw_deg;
    g_prev_yaw_deg = imu_state.yaw_deg;
    g_prev_yaw_valid = 1U;
  }
  else
  {
    /* Compute wrapped yaw delta to avoid 360deg jump.
     * 计算归一化航向角差，避免跨360度跳变。 */
    yaw_delta_deg = Fusion_App_WrapYawDelta(imu_state.yaw_deg - g_prev_yaw_deg);
    /* Midpoint heading for better incremental rotation.
     * 使用中值航向提升小步积分稳定性。 */
    yaw_mid_deg = g_prev_yaw_deg + (0.5f * yaw_delta_deg);
    /* Advance previous yaw by wrapped delta.
     * 用归一化差值推进历史航向。 */
    g_prev_yaw_deg = Fusion_App_WrapYawDelta(g_prev_yaw_deg + yaw_delta_deg);
  }

  /* Convert midpoint yaw to radians.
   * 中值航向角转弧度。 */
  yaw_rad = yaw_mid_deg * FUSION_APP_DEG2RAD;
  /* Cache trigonometric terms.
   * 预计算三角函数。 */
  cos_yaw = cosf(yaw_rad);
  sin_yaw = sinf(yaw_rad);

  /* Rotate body increments to world frame.
   * 将机体系增量旋转到世界系。 */
  delta_x_world_mm = cos_yaw * delta_x_comp_mm - sin_yaw * delta_y_comp_mm;
  delta_y_world_mm = sin_yaw * delta_x_comp_mm + cos_yaw * delta_y_comp_mm;

  /* Slip if either subsystem reports slip.
   * 任一子系统判定打滑则融合输出打滑。 */
  slip_flag = ((imu_state.slip_flag != 0U) || (enc_state.slip_flag != 0U)) ? 1U : 0U;

  /* Lock shared output state before write.
   * 写共享状态前先加锁。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_fusion_state_mutex, osWaitForever);
  }

  /* Update heading and terrain metrics.
   * 更新航向与地形相关量。 */
  g_fusion_state.yaw_deg = imu_state.yaw_deg;
  g_fusion_state.terrain_scale = terrain_scale;
  g_fusion_state.ground_distance_mm = lidar_state.filtered_distance_mm;
  g_fusion_state.ground_valid = lidar_state.valid;

  /* Update compensated body-frame increments.
   * 更新补偿后的机体系增量。 */
  g_fusion_state.delta_body_x_comp_mm = delta_x_comp_mm;
  g_fusion_state.delta_body_y_comp_mm = delta_y_comp_mm;

  /* Convert increment to body velocity.
   * 由位移增量计算机体系速度。 */
  g_fusion_state.vel_body_x_mms = delta_x_comp_mm / FUSION_APP_DT_SEC;
  g_fusion_state.vel_body_y_mms = delta_y_comp_mm / FUSION_APP_DT_SEC;

  /* Paper-style step 3:
   * integrate world-frame displacement to world position.
   * 论文步骤3：世界系位移增量积分到世界系位置。 */
  g_fusion_state.pos_world_x_mm += delta_x_world_mm;
  g_fusion_state.pos_world_y_mm += delta_y_world_mm;

  /* Update slip/motion/timestamp outputs.
   * 更新打滑标志、运动状态与时间戳。 */
  g_fusion_state.slip_flag = slip_flag;
  g_fusion_state.motion_state = imu_state.motion_state;
  g_fusion_state.update_tick = osKernelGetTickCount();

  /* Unlock shared output state.
   * 释放共享状态锁。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexRelease(g_fusion_state_mutex);
  }
}

void Fusion_App_GetState(fusion_app_state_t *out_state)
{
  /* Null-guard: caller must provide output buffer.
   * 空指针保护：调用者必须提供输出缓冲区。 */
  if (out_state == NULL)
  {
    return;
  }

  /* Lock before copy to keep snapshot consistency.
   * 复制前加锁，保证快照一致性。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_fusion_state_mutex, osWaitForever);
  }

  /* Copy entire state in one operation.
   * 一次性复制全部状态。 */
  (void)memcpy(out_state, (const void *)&g_fusion_state, sizeof(fusion_app_state_t));

  /* Unlock after copy.
   * 复制完成后解锁。 */
  if (g_fusion_state_mutex != NULL)
  {
    (void)osMutexRelease(g_fusion_state_mutex);
  }
}
