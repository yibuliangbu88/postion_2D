#include "fusion_app.h"

#include "encode_app.h"
#include "lidar_app.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/*
 * 固定周期步长，单位秒。
 * 融合任务固定以 2ms 运行，所以 dt = 0.002s。
 */
#define FUSION_APP_DT_SEC                         (0.002f)

/*
 * 固定周期倒数。
 * 用于把“位移增量”快速换算成“速度”。
 */
#define FUSION_APP_INV_DT                         (500.0f)

/*
 * 角度转弧度比例系数。
 * 所有三角函数都使用弧度，所以每次都要先换算。
 */
#define FUSION_APP_DEG2RAD                        (0.01745329252f)

/*
 * 标准重力加速度，单位 m/s^2。
 * 如果 IMU 加速度包含重力项，那么转到世界系后需要减掉它。
 */
#define FUSION_APP_GRAVITY_MPS2                   (9.80665f)

/*
 * 是否认为 IMU 加速度包含重力项。
 * 当前 DM_IMU 给出的量程是 ±235.2m/s^2，通常更像“原始加速度”而不是纯线加速度，
 * 因此这里默认开启重力补偿。
 */
#define FUSION_APP_IMU_ACCEL_INCLUDE_GRAVITY     (1U)

/*
 * ToF 垂向高度与 IMU_Z 融合时的高度校正权重。
 * 数值越大，ToF 对高度的校正越强。
 */
#define FUSION_APP_Z_HEIGHT_BLEND                 (0.25f)

/*
 * ToF 垂向高度对垂向速度的反馈修正增益。
 * 这个量用来抑制纯积分导致的垂向漂移。
 */
#define FUSION_APP_Z_VEL_CORR_GAIN                (2.0f)

/*
 * 地形补偿系数的下限。
 * 防止异常高度数据把平面位移压得过小。
 */
#define FUSION_APP_TERRAIN_SCALE_MIN              (0.75f)

/*
 * 地形补偿系数的上限。
 * 理论上投影补偿通常不应大于 1，
 * 但工程上给少量裕度，避免标定误差造成过硬截断。
 */
#define FUSION_APP_TERRAIN_SCALE_MAX              (1.05f)

/*
 * 判断“本周期平面位移足够大”的阈值，单位 mm。
 * 只有在平面位移不是极小量时，才有必要做基于坡面的投影补偿。
 */
#define FUSION_APP_PROJECTION_MIN_STEP_MM         (0.5f)

/*
 * 倾角投影系数的下限。
 * 用于避免 roll/pitch 极端异常时 cos(roll)*cos(pitch) 过小导致补偿发散。
 */
#define FUSION_APP_TILT_SCALE_MIN                 (0.50f)

/*
 * 打滑评分中速度残差的归一化阈值，单位 mm/s。
 * 编码器速度与 IMU 惯性传播速度差得越大，越像打滑。
 */
#define FUSION_APP_SLIP_VEL_RES_TH_MMS            (120.0f)

/*
 * 打滑评分中加速度残差的归一化阈值，单位 mm/s^2。
 * 这个量本质上在比较“编码器速度差分出来的加速度”与“IMU 世界系加速度”。
 */
#define FUSION_APP_SLIP_ACC_RES_TH_MMS2           (2200.0f)

/*
 * 打滑评分中 Z 向加速度的归一化阈值，单位 m/s^2。
 * 如果垂向冲击明显，说明轮地接触条件发生了变化。
 */
#define FUSION_APP_SLIP_Z_ACC_TH_MPS2             (2.0f)

/*
 * 打滑评分中相邻周期高度变化的归一化阈值，单位 mm。
 * 地形起伏剧烈时，编码器的平面约束可信度通常会下降。
 */
#define FUSION_APP_SLIP_DH_TH_MM                  (1.2f)

/*
 * 打滑评分中垂向速度的归一化阈值，单位 mm/s。
 * 垂向速度越大，说明地形变化或机体跳动越明显。
 */
#define FUSION_APP_SLIP_VZ_TH_MMS                 (60.0f)

/*
 * 打滑进入阈值。
 * 滑移评分高于该阈值时，进入打滑状态。
 */
#define FUSION_APP_SLIP_ENTER_TH                  (0.65f)

/*
 * 打滑退出阈值。
 * 使用双阈值是为了避免打滑标志在边界附近反复抖动。
 */
#define FUSION_APP_SLIP_EXIT_TH                   (0.35f)

/*
 * “编码器显示在动，但 IMU 几乎没有检测到平面加速度”时，
 * 认为更像是轮子空转/打滑，而不是机体真实发生了位移。
 * 该阈值用于识别这种工程上非常常见的假运动情况。
 */
#define FUSION_APP_SLIP_ENC_ONLY_MOVE_TH_MMS      (25.0f)

/*
 * 判定“IMU 没有检测到明显平面加速度”的阈值，单位 m/s^2。
 * 数值取得较小，避免把轻微噪声误当成真实运动响应。
 */
#define FUSION_APP_SLIP_IMU_QUIET_TH_MPS2         (0.08f)

/*
 * 融合时编码器权重的最大值。
 * 正常工况下应优先相信编码器。
 */
#define FUSION_APP_ENCODER_WEIGHT_MAX             (0.92f)

/*
 * 融合时编码器权重的最小值。
 * 打滑或强烈地形变化时，仍然保留少量编码器约束，但显著降低其权重。
 */
#define FUSION_APP_ENCODER_WEIGHT_MIN             (0.25f)

/*
 * 静止/运动状态判断时的最小速度阈值，单位 mm/s。
 * 用于把“几乎不动”和“确实在动”区分开。
 */
#define FUSION_APP_MOVE_SPEED_TH_MMS              (15.0f)

/*
 * 静止/运动状态判断时的最小平面加速度阈值，单位 m/s^2。
 * 当速度很小但刚开始起步时，也可以通过加速度判断为运动中。
 */
#define FUSION_APP_MOVE_ACC_TH_MPS2               (0.10f)

/*
 * 共享融合状态快照。
 * 其他模块只通过这一份状态结构读取融合结果。
 */
static volatile fusion_app_state_t fusionState;

/*
 * 保护融合状态快照的互斥锁。
 * 避免 message 任务在读取时碰到一半更新的数据。
 */
static osMutexId_t fusionStateMutex = NULL;

/*
 * 上一周期的航向角，单位度。
 * 用于按照论文思路做“相邻两帧航向角中值旋转”。
 */
static float prevYawDeg = 0.0f;

/*
 * 上一周期航向角是否已经初始化。
 * 第一帧没有历史值，所以需要单独处理。
 */
static uint8_t prevYawValid = 0U;

/*
 * IMU 在世界系中的传播速度 X，单位 mm/s。
 * 这是 IMU 分支的短时速度传播结果，不是最终输出。
 */
static float imuWorldVelXMms = 0.0f;

/*
 * IMU 在世界系中的传播速度 Y，单位 mm/s。
 * 同样仅用于融合内部传播与残差比较。
 */
static float imuWorldVelYMms = 0.0f;

/*
 * 上一周期编码器世界系速度 X，单位 mm/s。
 * 用于通过速度差分得到编码器世界系加速度。
 */
static float prevEncWorldVelXMms = 0.0f;

/*
 * 上一周期编码器世界系速度 Y，单位 mm/s。
 * 与上面的 X 一起构成编码器加速度计算历史量。
 */
static float prevEncWorldVelYMms = 0.0f;

/*
 * 融合得到的垂向高度，单位 mm。
 * 这是 ToF 与 IMU_Z 的组合结果。
 */
static float fusedHeightMm = 0.0f;

/*
 * 融合得到的垂向速度，单位 mm/s。
 * 由 IMU_Z 传播并受 ToF 反馈校正。
 */
static float fusedVerticalVelMms = 0.0f;

/*
 * 上一周期融合高度，单位 mm。
 * 用于计算本周期垂向增量 delta_h。
 */
static float prevFusedHeightMm = 0.0f;

/*
 * 打滑锁存标志。
 * 使用双阈值时，需要保存当前是否已经处于打滑状态。
 */
static uint8_t slipLatched = 0U;

/*
 * 把输入值限制在 [min_v, max_v] 范围内。
 * 这个工具函数会在补偿系数、评分归一化等多个地方用到。
 */
static float Fusion_App_Clamp(float value, float min_v, float max_v)
{
  /* 如果输入值小于下限，则直接返回下限。 */
  if (value < min_v)
  {
    return min_v;
  }

  /* 如果输入值大于上限，则直接返回上限。 */
  if (value > max_v)
  {
    return max_v;
  }

  /* 如果输入值本来就在范围内，则原样返回。 */
  return value;
}

/*
 * 把角度差限制在 [-180, 180] 范围内。
 * 这样可以避免跨越 ±180 度边界时出现 360 度跳变。
 */
static float Fusion_App_WrapYawDelta(float delta_deg)
{
  /* 如果角度差大于 180 度，就减去 360 度直到落入范围。 */
  while (delta_deg > 180.0f)
  {
    delta_deg -= 360.0f;
  }

  /* 如果角度差小于 -180 度，就加上 360 度直到落入范围。 */
  while (delta_deg < -180.0f)
  {
    delta_deg += 360.0f;
  }

  /* 返回归一化后的角度差。 */
  return delta_deg;
}

/*
 * 根据当前航向和上一周期航向，计算中值航向角。
 * 这是论文中常见的“小步长姿态中值旋转”思路。
 */
static float Fusion_App_GetMidYaw(float yaw_deg)
{
  /* 先定义当前周期的航向差。 */
  float yaw_delta_deg;

  /* 再定义当前周期用于坐标旋转的中值航向角。 */
  float yaw_mid_deg;

  /* 如果这是第一帧有效数据，那么没有历史航向可用。 */
  if (prevYawValid == 0U)
  {
    /* 第一帧直接使用当前航向。 */
    yaw_mid_deg = yaw_deg;

    /* 把当前航向保存为历史值，供下一周期使用。 */
    prevYawDeg = yaw_deg;

    /* 标记历史航向已经初始化。 */
    prevYawValid = 1U;

    /* 返回当前航向作为中值航向。 */
    return yaw_mid_deg;
  }

  /* 计算相邻两帧之间的归一化航向差。 */
  yaw_delta_deg = Fusion_App_WrapYawDelta(yaw_deg - prevYawDeg);

  /* 用相邻两帧航向角中值作为本周期坐标旋转角。 */
  yaw_mid_deg = prevYawDeg + (0.5f * yaw_delta_deg);

  /* 推进历史航向，供下一周期继续使用。 */
  prevYawDeg = Fusion_App_WrapYawDelta(prevYawDeg + yaw_delta_deg);

  /* 返回本周期使用的中值航向角。 */
  return yaw_mid_deg;
}

/*
 * 把机体系二维向量旋转到世界系。
 * 这里专门用于平面位移、速度的 B->W 变换。
 */
static void Fusion_App_RotateBodyToWorld(float yaw_deg,
                                         float body_x,
                                         float body_y,
                                         float *world_x,
                                         float *world_y)
{
  /* 把航向角从度转换成弧度。 */
  float yaw_rad = yaw_deg * FUSION_APP_DEG2RAD;

  /* 计算航向角余弦。 */
  float cos_yaw = cosf(yaw_rad);

  /* 计算航向角正弦。 */
  float sin_yaw = sinf(yaw_rad);

  /* 使用二维旋转矩阵把机体系 X/Y 转到世界系 X。 */
  *world_x = cos_yaw * body_x - sin_yaw * body_y;

  /* 使用二维旋转矩阵把机体系 X/Y 转到世界系 Y。 */
  *world_y = sin_yaw * body_x + cos_yaw * body_y;
}

/*
 * 把世界系二维向量旋转回机体系。
 * 融合完成后，需要把世界系融合速度再还原回机体系做状态输出。
 */
static void Fusion_App_RotateWorldToBody(float yaw_deg,
                                         float world_x,
                                         float world_y,
                                         float *body_x,
                                         float *body_y)
{
  /* 把航向角从度转换成弧度。 */
  float yaw_rad = yaw_deg * FUSION_APP_DEG2RAD;

  /* 计算航向角余弦。 */
  float cos_yaw = cosf(yaw_rad);

  /* 计算航向角正弦。 */
  float sin_yaw = sinf(yaw_rad);

  /* 由于世界到机体是反向旋转，所以这里使用转置矩阵。 */
  *body_x = cos_yaw * world_x + sin_yaw * world_y;

  /* 计算世界系向量在机体系 Y 轴上的投影。 */
  *body_y = -sin_yaw * world_x + cos_yaw * world_y;
}

/*
 * 把 IMU 机体系加速度转换到世界/惯性坐标系。
 * 同时在需要时执行重力补偿。
 */
static void Fusion_App_TransformImuAccelToWorld(const imu_app_state_t *imu_state,
                                                float *acc_world_x_mps2,
                                                float *acc_world_y_mps2,
                                                float *acc_world_z_mps2)
{
  /* 从 IMU 状态中读取横滚角并转换为弧度。 */
  float roll_rad = imu_state->roll_deg * FUSION_APP_DEG2RAD;

  /* 从 IMU 状态中读取俯仰角并转换为弧度。 */
  float pitch_rad = imu_state->pitch_deg * FUSION_APP_DEG2RAD;

  /* 从 IMU 状态中读取航向角并转换为弧度。 */
  float yaw_rad = imu_state->yaw_deg * FUSION_APP_DEG2RAD;

  /* 计算横滚角余弦。 */
  float cr = cosf(roll_rad);

  /* 计算横滚角正弦。 */
  float sr = sinf(roll_rad);

  /* 计算俯仰角余弦。 */
  float cp = cosf(pitch_rad);

  /* 计算俯仰角正弦。 */
  float sp = sinf(pitch_rad);

  /* 计算航向角余弦。 */
  float cy = cosf(yaw_rad);

  /* 计算航向角正弦。 */
  float sy = sinf(yaw_rad);

  /* 读取机体系 X 向加速度。 */
  float ax = imu_state->accel_x_mps2;

  /* 读取机体系 Y 向加速度。 */
  float ay = imu_state->accel_y_mps2;

  /* 读取机体系 Z 向加速度。 */
  float az = imu_state->accel_z_mps2;

  /*
   * 按照 R_IB = Rz(yaw) * Ry(pitch) * Rx(roll) 的形式，
   * 计算机体系加速度在世界系 X 方向上的分量。
   */
  *acc_world_x_mps2 = cy * cp * ax + (cy * sp * sr - sy * cr) * ay + (cy * sp * cr + sy * sr) * az;

  /*
   * 计算机体系加速度在世界系 Y 方向上的分量。
   */
  *acc_world_y_mps2 = sy * cp * ax + (sy * sp * sr + cy * cr) * ay + (sy * sp * cr - cy * sr) * az;

  /*
   * 计算机体系加速度在世界系 Z 方向上的分量。
   */
  *acc_world_z_mps2 = -sp * ax + cp * sr * ay + cp * cr * az;

#if (FUSION_APP_IMU_ACCEL_INCLUDE_GRAVITY != 0U)
  /*
   * 如果 IMU 输出包含重力项，那么转到世界系后减掉标准重力。
   * 这里采用世界系 Z 轴向上为正的约定，所以静止时理论值应接近 0。
   */
  *acc_world_z_mps2 -= FUSION_APP_GRAVITY_MPS2;
#endif
}

/*
 * 根据 ToF 滤波距离和姿态角，估计当前垂向地面距离。
 * 如果 ToF 光轴基本沿机体 Z 轴，则可用 cos(roll)*cos(pitch) 做一阶倾角补偿。
 */
static float Fusion_App_ComputeVerticalGroundDistance(const imu_app_state_t *imu_state,
                                                      const lidar_app_state_t *lidar_state)
{
  /* 把横滚角转换为弧度。 */
  float roll_rad = imu_state->roll_deg * FUSION_APP_DEG2RAD;

  /* 把俯仰角转换为弧度。 */
  float pitch_rad = imu_state->pitch_deg * FUSION_APP_DEG2RAD;

  /* 计算横滚投影余弦。 */
  float cos_roll = cosf(roll_rad);

  /* 计算俯仰投影余弦。 */
  float cos_pitch = cosf(pitch_rad);

  /* 计算总的倾角补偿比例。 */
  float tilt_projection = cos_roll * cos_pitch;

  /*
   * 高度是标量，不关心机体 Z 轴当前朝上还是朝下。
   * 若 IMU 倒装，cos(roll)*cos(pitch) 可能为负；
   * 此时直接钳到 0 会让有效 ToF 距离被错误清零，所以先取绝对值。
   */
  tilt_projection = fabsf(tilt_projection);

  /* 把投影比例限制在合理范围内，避免极端姿态导致补偿异常。 */
  tilt_projection = Fusion_App_Clamp(tilt_projection, 0.0f, 1.0f);

  /* 返回倾角补偿后的垂向地面距离。 */
  return lidar_state->filtered_distance_mm * tilt_projection;
}

/*
 * 更新 ToF + IMU_Z 的垂向辅助滤波器。
 * 这里采用“IMU 积分传播 + ToF 高度校正”的简化互补滤波思想。
 */
static void Fusion_App_UpdateVerticalEstimator(float acc_world_z_mps2,
                                               uint8_t ground_valid,
                                               float ground_height_tof_mm,
                                               float *ground_height_fused_mm,
                                               float *vertical_vel_mms,
                                               float *delta_height_mm)
{
  /* 先把世界系 Z 向加速度从 m/s^2 转为 mm/s^2。 */
  float acc_world_z_mms2 = acc_world_z_mps2 * 1000.0f;

  /* 使用 IMU_Z 传播垂向速度。 */
  fusedVerticalVelMms += acc_world_z_mms2 * FUSION_APP_DT_SEC;

  /* 使用传播后的垂向速度预测本周期高度。 */
  fusedHeightMm += fusedVerticalVelMms * FUSION_APP_DT_SEC;

  /* 如果当前 ToF 高度有效，则用它来校正 IMU 积分结果。 */
  if (ground_valid != 0U)
  {
    /* 计算 ToF 高度与 IMU 传播高度之间的残差。 */
    float height_residual_mm = ground_height_tof_mm - fusedHeightMm;

    /* 用残差修正融合高度。 */
    fusedHeightMm += FUSION_APP_Z_HEIGHT_BLEND * height_residual_mm;

    /* 用残差同步修正垂向速度，抑制长时间积分漂移。 */
    fusedVerticalVelMms += FUSION_APP_Z_VEL_CORR_GAIN * height_residual_mm;
  }

  /* 计算本周期融合高度相对上一周期的增量。 */
  *delta_height_mm = fusedHeightMm - prevFusedHeightMm;

  /* 刷新上一周期融合高度，为下一次增量计算做准备。 */
  prevFusedHeightMm = fusedHeightMm;

  /* 输出当前融合高度。 */
  *ground_height_fused_mm = fusedHeightMm;

  /* 输出当前融合垂向速度。 */
  *vertical_vel_mms = fusedVerticalVelMms;
}

/*
 * 根据垂向高度变化和姿态投影，计算地形补偿系数。
 * 思想来自“表面路径长度投影到水平面的长度应更短”。
 */
static float Fusion_App_ComputeTerrainScale(const imu_app_state_t *imu_state,
                                            const lidar_app_state_t *lidar_state,
                                            float delta_body_x_mm,
                                            float delta_body_y_mm,
                                            float delta_height_mm)
{
  /* 机体系平面位移模长。 */
  float surface_step_mm;

  /* 基于坡面投影得到的补偿比例。 */
  float projection_scale;

  /* 基于姿态投影得到的补偿比例。 */
  float tilt_scale;

  /* 最终地形补偿系数。 */
  float terrain_scale;

  /* 把横滚角转为弧度。 */
  float roll_rad = imu_state->roll_deg * FUSION_APP_DEG2RAD;

  /* 把俯仰角转为弧度。 */
  float pitch_rad = imu_state->pitch_deg * FUSION_APP_DEG2RAD;

  /* 计算本周期机体系平面位移长度。 */
  surface_step_mm = sqrtf(delta_body_x_mm * delta_body_x_mm + delta_body_y_mm * delta_body_y_mm);

  /* 先默认不做基于坡面长度的投影补偿。 */
  projection_scale = 1.0f;

  /*
   * 只有当地面距离有效，且本周期位移足够大时，
   * 才使用 delta_h 做坡面投影补偿。
   */
  if ((lidar_state->valid != 0U) && (surface_step_mm > FUSION_APP_PROJECTION_MIN_STEP_MM))
  {
    /* 如果垂向增量小于表面路径长度，则可近似按直角三角形投影关系修正。 */
    if (fabsf(delta_height_mm) < surface_step_mm)
    {
      /* 根据水平投影长度 / 表面长度 计算缩放比例。 */
      projection_scale = sqrtf((surface_step_mm * surface_step_mm) - (delta_height_mm * delta_height_mm)) / surface_step_mm;
    }
  }

  /* 用姿态角的余弦投影作为另一个补偿项。 */
  tilt_scale = cosf(roll_rad) * cosf(pitch_rad);

  /* 对姿态投影做下限保护，避免异常姿态把平面位移压成接近 0。 */
  tilt_scale = Fusion_App_Clamp(tilt_scale, FUSION_APP_TILT_SCALE_MIN, 1.0f);

  /* 最终补偿系数取“坡面投影”和“姿态投影”的乘积。 */
  terrain_scale = projection_scale * tilt_scale;

  /* 对最终补偿系数再做全局钳制。 */
  terrain_scale = Fusion_App_Clamp(terrain_scale,
                                   FUSION_APP_TERRAIN_SCALE_MIN,
                                   FUSION_APP_TERRAIN_SCALE_MAX);

  /* 返回最终补偿系数。 */
  return terrain_scale;
}

/*
 * 把多个残差量统一映射成打滑评分。
 * 评分不是某个坐标系下的“真实物理量”，而是对“轮地接触约束是否失效”的量化判断。
 */
static float Fusion_App_ComputeSlipScore(float vel_residual_mms,
                                         float acc_residual_mms2,
                                         float acc_world_z_mps2,
                                         float delta_height_mm,
                                         float vertical_vel_mms)
{
  /* 速度残差归一化项。 */
  float score_vel;

  /* 加速度残差归一化项。 */
  float score_acc;

  /* Z 向冲击归一化项。 */
  float score_z_acc;

  /* 垂向位移变化归一化项。 */
  float score_delta_h;

  /* 垂向速度归一化项。 */
  float score_vz;

  /* 最终综合评分。 */
  float score_total;

  /* 根据速度残差阈值做 0~1 归一化。 */
  score_vel = Fusion_App_Clamp(vel_residual_mms / FUSION_APP_SLIP_VEL_RES_TH_MMS, 0.0f, 1.0f);

  /* 根据加速度残差阈值做 0~1 归一化。 */
  score_acc = Fusion_App_Clamp(acc_residual_mms2 / FUSION_APP_SLIP_ACC_RES_TH_MMS2, 0.0f, 1.0f);

  /* 根据 Z 向加速度绝对值做 0~1 归一化。 */
  score_z_acc = Fusion_App_Clamp(fabsf(acc_world_z_mps2) / FUSION_APP_SLIP_Z_ACC_TH_MPS2, 0.0f, 1.0f);

  /* 根据相邻周期高度变化绝对值做 0~1 归一化。 */
  score_delta_h = Fusion_App_Clamp(fabsf(delta_height_mm) / FUSION_APP_SLIP_DH_TH_MM, 0.0f, 1.0f);

  /* 根据垂向速度绝对值做 0~1 归一化。 */
  score_vz = Fusion_App_Clamp(fabsf(vertical_vel_mms) / FUSION_APP_SLIP_VZ_TH_MMS, 0.0f, 1.0f);

  /*
   * 采用加权求和得到综合评分。
   * 权重设计思路是：
   * - 速度残差最重要
   * - 加速度残差次之
   * - Z 向动态和地形变化用于提高异常工况敏感度
   */
  score_total = 0.35f * score_vel +
                0.25f * score_acc +
                0.15f * score_z_acc +
                0.10f * score_delta_h +
                0.15f * score_vz;

  /* 返回综合打滑评分。 */
  return score_total;
}

/*
 * 根据综合打滑评分更新打滑锁存状态。
 * 这里使用进入阈值和退出阈值不同的双阈值机制，避免抖动。
 */
static uint8_t Fusion_App_UpdateSlipLatch(float slip_score,
                                          float fused_speed_norm_mms)
{
  /* 如果当前速度很小，则认为系统更接近静止，不保留打滑状态。 */
  if (fused_speed_norm_mms < FUSION_APP_MOVE_SPEED_TH_MMS)
  {
    slipLatched = 0U;
    return slipLatched;
  }

  /* 如果当前未处于打滑状态，且评分高于进入阈值，则进入打滑。 */
  if ((slipLatched == 0U) && (slip_score >= FUSION_APP_SLIP_ENTER_TH))
  {
    slipLatched = 1U;
  }
  /* 如果当前已处于打滑状态，且评分低于退出阈值，则退出打滑。 */
  else if ((slipLatched != 0U) && (slip_score <= FUSION_APP_SLIP_EXIT_TH))
  {
    slipLatched = 0U;
  }

  /* 返回当前锁存后的打滑状态。 */
  return slipLatched;
}

/*
 * 根据当前打滑评分生成编码器权重。
 * 无打滑时让编码器权重高，打滑越明显就越降低编码器权重。
 */
static float Fusion_App_ComputeEncoderWeight(float slip_score)
{
  /* 先根据评分做线性退权。 */
  float weight = FUSION_APP_ENCODER_WEIGHT_MAX -
                 slip_score * (FUSION_APP_ENCODER_WEIGHT_MAX - FUSION_APP_ENCODER_WEIGHT_MIN);

  /* 如果已经锁存为打滑状态，则再额外压低一点编码器权重。 */
  if (slipLatched != 0U)
  {
    weight -= 0.10f;
  }

  /* 对最终权重做上下限限制。 */
  weight = Fusion_App_Clamp(weight,
                            FUSION_APP_ENCODER_WEIGHT_MIN,
                            FUSION_APP_ENCODER_WEIGHT_MAX);

  /* 返回最终编码器权重。 */
  return weight;
}

/*
 * 检测“编码器在动，但 IMU 几乎没有检测到平面加速度”的硬打滑条件。
 * 这是对综合评分逻辑的补充，用来快速识别轮子空转类问题。
 */
static uint8_t Fusion_App_IsEncoderOnlySlip(float encoder_speed_norm_mms,
                                            const imu_app_state_t *imu_state,
                                            uint8_t imu_valid)
{
  float linear_accel_xy_norm_mps2;

  /* IMU 无效或调用参数为空时，不使用这条判据。 */
  if ((imu_valid == 0U) || (imu_state == NULL))
  {
    return 0U;
  }

  /* 编码器速度本身太小，则不认为是有效的“轮在动”。 */
  if (encoder_speed_norm_mms < FUSION_APP_SLIP_ENC_ONLY_MOVE_TH_MMS)
  {
    return 0U;
  }

  /* 计算 IMU 世界系线加速度在水平面的模长。 */
  linear_accel_xy_norm_mps2 =
      sqrtf(imu_state->linear_accel_world_x_mps2 * imu_state->linear_accel_world_x_mps2 +
            imu_state->linear_accel_world_y_mps2 * imu_state->linear_accel_world_y_mps2);

  /* 编码器明显在动，但 IMU 几乎没有平面响应，则判为打滑。 */
  if (linear_accel_xy_norm_mps2 < FUSION_APP_SLIP_IMU_QUIET_TH_MPS2)
  {
    return 1U;
  }

  return 0U;
}

/*
 * 根据融合后的速度与加速度，生成运动状态枚举。
 * 这里不再直接复用 IMU_app 的状态，而是在融合层重新定义当前状态。
 */
static imu_app_motion_state_t Fusion_App_ClassifyMotion(uint8_t slip_flag,
                                                        float fused_speed_norm_mms,
                                                        float accel_world_x_mps2,
                                                        float accel_world_y_mps2)
{
  /* 定义当前平面加速度模长。 */
  float accel_norm_mps2;

  /* 如果当前已经判定为打滑，则优先输出打滑状态。 */
  if (slip_flag != 0U)
  {
    return IMU_APP_MOTION_SLIP;
  }

  /* 计算当前世界系平面加速度模长。 */
  accel_norm_mps2 = sqrtf(accel_world_x_mps2 * accel_world_x_mps2 +
                          accel_world_y_mps2 * accel_world_y_mps2);

  /* 如果速度或加速度超过阈值，则认为当前处于运动状态。 */
  if ((fused_speed_norm_mms > FUSION_APP_MOVE_SPEED_TH_MMS) ||
      (accel_norm_mps2 > FUSION_APP_MOVE_ACC_TH_MPS2))
  {
    return IMU_APP_MOTION_MOVING;
  }

  /* 否则认为当前处于静止状态。 */
  return IMU_APP_MOTION_STATIONARY;
}

void Fusion_App_Init(void)
{
  /* 如果互斥锁还没有创建，则先创建一次。 */
  if (fusionStateMutex == NULL)
  {
    fusionStateMutex = osMutexNew(NULL);
  }

  /* 如果互斥锁创建成功，则先加锁，再进行状态清零。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexAcquire(fusionStateMutex, osWaitForever);
  }

  /* 把对外共享的融合状态结构体全部清零。 */
  (void)memset((void *)&fusionState, 0, sizeof(fusionState));

  /* 清零上一周期航向角。 */
  prevYawDeg = 0.0f;

  /* 标记历史航向尚未初始化。 */
  prevYawValid = 0U;

  /* 清零 IMU 世界系传播速度 X。 */
  imuWorldVelXMms = 0.0f;

  /* 清零 IMU 世界系传播速度 Y。 */
  imuWorldVelYMms = 0.0f;

  /* 清零上一周期编码器世界系速度 X。 */
  prevEncWorldVelXMms = 0.0f;

  /* 清零上一周期编码器世界系速度 Y。 */
  prevEncWorldVelYMms = 0.0f;

  /* 清零融合高度。 */
  fusedHeightMm = 0.0f;

  /* 清零融合垂向速度。 */
  fusedVerticalVelMms = 0.0f;

  /* 清零上一周期融合高度。 */
  prevFusedHeightMm = 0.0f;

  /* 清零打滑锁存状态。 */
  slipLatched = 0U;

  /* 如果互斥锁存在，则在初始化结束后释放。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexRelease(fusionStateMutex);
  }
}

void Fusion_App_TaskStep(void)
{
  /* 读取编码器任务输出的状态快照。 */
  encode_app_state_t enc_state;

  /* 读取 IMU 任务输出的状态快照。 */
  imu_app_state_t imu_state;

  /* 读取 ToF 任务输出的状态快照。 */
  lidar_app_state_t lidar_state;

  /* 当前周期用于旋转的中值航向角。 */
  float yaw_mid_deg;

  /* IMU 转到世界系后的 X 向加速度。 */
  float acc_world_x_mps2;

  /* IMU 转到世界系后的 Y 向加速度。 */
  float acc_world_y_mps2;

  /* IMU 转到世界系后的 Z 向加速度。 */
  float acc_world_z_mps2;

  /* ToF 倾角补偿后的垂向地面距离。 */
  float ground_height_tof_mm;

  /* ToF 与 IMU_Z 融合得到的垂向高度。 */
  float ground_height_fused_mm;

  /* 融合得到的垂向速度。 */
  float vertical_vel_mms;

  /* 相邻两周期高度变化量。 */
  float delta_height_mm;

  /* 当前周期地形补偿系数。 */
  float terrain_scale;

  /* 补偿后的机体系 X 位移增量。 */
  float delta_body_x_comp_mm;

  /* 补偿后的机体系 Y 位移增量。 */
  float delta_body_y_comp_mm;

  /* 补偿后的世界系 X 位移增量。 */
  float delta_world_x_comp_mm;

  /* 补偿后的世界系 Y 位移增量。 */
  float delta_world_y_comp_mm;

  /* 编码器给出的世界系 X 速度。 */
  float vel_world_x_enc_mms;

  /* 编码器给出的世界系 Y 速度。 */
  float vel_world_y_enc_mms;

  /* 编码器差分得到的世界系 X 加速度。 */
  float acc_world_x_enc_mms2;

  /* 编码器差分得到的世界系 Y 加速度。 */
  float acc_world_y_enc_mms2;

  /* 速度残差在世界系中的 X 分量。 */
  float vel_residual_x_mms;

  /* 速度残差在世界系中的 Y 分量。 */
  float vel_residual_y_mms;

  /* 速度残差模长。 */
  float vel_residual_mms;

  /* 加速度残差在世界系中的 X 分量。 */
  float acc_residual_x_mms2;

  /* 加速度残差在世界系中的 Y 分量。 */
  float acc_residual_y_mms2;

  /* 加速度残差模长。 */
  float acc_residual_mms2;

  /* 综合打滑评分。 */
  float slip_score;

  /* 当前周期编码器权重。 */
  float encoder_weight;

  /* 当前周期融合前的 IMU 世界系 X 传播速度。 */
  float vel_world_x_imu_pred_mms;

  /* 当前周期融合前的 IMU 世界系 Y 传播速度。 */
  float vel_world_y_imu_pred_mms;

  /* 当前周期融合后的世界系 X 速度。 */
  float vel_world_x_fused_mms;

  /* 当前周期融合后的世界系 Y 速度。 */
  float vel_world_y_fused_mms;

  /* 当前周期融合后的机体系 X 速度。 */
  float vel_body_x_fused_mms;

  /* 当前周期融合后的机体系 Y 速度。 */
  float vel_body_y_fused_mms;

  /* 当前周期融合后的世界系速度模长。 */
  float fused_speed_norm_mms;

  /* 当前周期最终打滑标志。 */
  uint8_t slip_flag;
  uint8_t encoder_only_slip;
  uint8_t imu_valid;
  uint8_t zupt_active;

  /* 当前周期最终运动状态。 */
  imu_app_motion_state_t motion_state;

  /* 先读取编码器状态快照。 */
  Encode_App_GetState(&enc_state);

  /* 再读取 IMU 状态快照。 */
  IMU_App_GetState(&imu_state);

  /* 最后读取 ToF 状态快照。 */
  Lidar_App_GetState(&lidar_state);

  /*
   * ToF 判定当前离地高度超限时，冻结融合输出。
   * 这样在机体离地/悬空时，编码器空转不会继续把位置积分拉走。
   */
  if (lidar_state.hold_update_active != 0U)
  {
    imuWorldVelXMms = 0.0f;
    imuWorldVelYMms = 0.0f;
    prevEncWorldVelXMms = 0.0f;
    prevEncWorldVelYMms = 0.0f;
    fusedVerticalVelMms = 0.0f;
    prevFusedHeightMm = fusedHeightMm;
    prevYawDeg = imu_state.yaw_deg;
    prevYawValid = 1U;
    slipLatched = 0U;
    return;
  }

  /* 根据当前航向和上一周期航向，得到本周期坐标旋转用的中值航向。 */
  yaw_mid_deg = Fusion_App_GetMidYaw(imu_state.yaw_deg);

  /*
   * 先缓存 IMU 当前是否有效。
   * 后面很多分支都要靠这个标志决定“现在更该信编码器还是更该信 IMU”。
   */
  imu_valid = imu_state.data_valid;
  zupt_active = enc_state.static_lock_active;

  if (imu_valid != 0U)
  {
    /* 把 IMU 机体系加速度旋转到世界系，并执行重力补偿。 */
    Fusion_App_TransformImuAccelToWorld(&imu_state,
                                        &acc_world_x_mps2,
                                        &acc_world_y_mps2,
                                        &acc_world_z_mps2);
  }
  else
  {
    /*
     * IMU 失联/超时时，先把世界系加速度清零。
     * 这样本周期就不会再用无效 IMU 数据继续拉偏速度传播和打滑评分。
     */
    acc_world_x_mps2 = 0.0f;
    acc_world_y_mps2 = 0.0f;
    acc_world_z_mps2 = 0.0f;
  }

  /* 如果 ToF 当前有效，则计算倾角补偿后的垂向地面距离。 */
  if (lidar_state.valid != 0U)
  {
    ground_height_tof_mm = Fusion_App_ComputeVerticalGroundDistance(&imu_state, &lidar_state);
  }
  else
  {
    /* 如果 ToF 无效，则当前周期的 ToF 垂向高度置 0，仅表示“无可用观测”。 */
    ground_height_tof_mm = 0.0f;
  }

  /* 用 IMU_Z 传播 + ToF 高度观测，更新垂向高度与垂向速度。 */
  Fusion_App_UpdateVerticalEstimator(acc_world_z_mps2,
                                     lidar_state.valid,
                                     ground_height_tof_mm,
                                     &ground_height_fused_mm,
                                     &vertical_vel_mms,
                                     &delta_height_mm);

  /* 根据姿态和高度变化，计算当前周期的地形补偿系数。 */
  terrain_scale = Fusion_App_ComputeTerrainScale(&imu_state,
                                                 &lidar_state,
                                                 enc_state.delta_body_x_mm,
                                                 enc_state.delta_body_y_mm,
                                                 delta_height_mm);

  /* 使用地形补偿系数修正编码器机体系 X 位移。 */
  delta_body_x_comp_mm = enc_state.delta_body_x_mm * terrain_scale;

  /* 使用地形补偿系数修正编码器机体系 Y 位移。 */
  delta_body_y_comp_mm = enc_state.delta_body_y_mm * terrain_scale;

  /* 再把补偿后的机体系位移增量旋转到世界系。 */
  Fusion_App_RotateBodyToWorld(yaw_mid_deg,
                               delta_body_x_comp_mm,
                               delta_body_y_comp_mm,
                               &delta_world_x_comp_mm,
                               &delta_world_y_comp_mm);

  /* 用补偿后的世界系位移增量换算编码器世界系 X 速度。 */
  vel_world_x_enc_mms = delta_world_x_comp_mm * FUSION_APP_INV_DT;

  /* 用补偿后的世界系位移增量换算编码器世界系 Y 速度。 */
  vel_world_y_enc_mms = delta_world_y_comp_mm * FUSION_APP_INV_DT;

  /* 用编码器世界系速度差分得到编码器世界系 X 加速度。 */
  acc_world_x_enc_mms2 = (vel_world_x_enc_mms - prevEncWorldVelXMms) * FUSION_APP_INV_DT;

  /* 用编码器世界系速度差分得到编码器世界系 Y 加速度。 */
  acc_world_y_enc_mms2 = (vel_world_y_enc_mms - prevEncWorldVelYMms) * FUSION_APP_INV_DT;

  /* 保存当前编码器世界系 X 速度，供下一周期差分。 */
  prevEncWorldVelXMms = vel_world_x_enc_mms;

  /* 保存当前编码器世界系 Y 速度，供下一周期差分。 */
  prevEncWorldVelYMms = vel_world_y_enc_mms;

  /*
   * 编码器静止锁定生效时，直接执行零速更新。
   * 这样可以阻断静止状态下由 IMU 微小噪声带来的位置漂移。
   */
  if (zupt_active != 0U)
  {
    vel_world_x_enc_mms = 0.0f;
    vel_world_y_enc_mms = 0.0f;
    acc_world_x_enc_mms2 = 0.0f;
    acc_world_y_enc_mms2 = 0.0f;
    prevEncWorldVelXMms = 0.0f;
    prevEncWorldVelYMms = 0.0f;
    imuWorldVelXMms = 0.0f;
    imuWorldVelYMms = 0.0f;
  }

  if (imu_valid != 0U)
  {
    /* 用 IMU 世界系 X 加速度传播 IMU 世界系 X 速度。 */
    imuWorldVelXMms += (acc_world_x_mps2 * 1000.0f) * FUSION_APP_DT_SEC;

    /* 用 IMU 世界系 Y 加速度传播 IMU 世界系 Y 速度。 */
    imuWorldVelYMms += (acc_world_y_mps2 * 1000.0f) * FUSION_APP_DT_SEC;
  }
  else
  {
    /*
     * IMU 不可用时，内部 IMU 速度传播直接跟随编码器速度。
     * 这样对外的位置积分就退化成“编码器主导”，便于先验证轮系距离链路。
     */
    imuWorldVelXMms = vel_world_x_enc_mms;
    imuWorldVelYMms = vel_world_y_enc_mms;
  }

  /* 在融合修正前，先保存本周期纯 IMU 传播得到的世界系 X 速度。 */
  vel_world_x_imu_pred_mms = imuWorldVelXMms;

  /* 在融合修正前，先保存本周期纯 IMU 传播得到的世界系 Y 速度。 */
  vel_world_y_imu_pred_mms = imuWorldVelYMms;

  /* 计算编码器与 IMU 在世界系 X 速度上的残差。 */
  vel_residual_x_mms = vel_world_x_enc_mms - vel_world_x_imu_pred_mms;

  /* 计算编码器与 IMU 在世界系 Y 速度上的残差。 */
  vel_residual_y_mms = vel_world_y_enc_mms - vel_world_y_imu_pred_mms;

  /* 计算世界系速度残差模长。 */
  vel_residual_mms = sqrtf(vel_residual_x_mms * vel_residual_x_mms +
                           vel_residual_y_mms * vel_residual_y_mms);

  /* 把 IMU 世界系 X 加速度转换为 mm/s^2 后，与编码器世界系 X 加速度比较。 */
  acc_residual_x_mms2 = acc_world_x_enc_mms2 - (acc_world_x_mps2 * 1000.0f);

  /* 把 IMU 世界系 Y 加速度转换为 mm/s^2 后，与编码器世界系 Y 加速度比较。 */
  acc_residual_y_mms2 = acc_world_y_enc_mms2 - (acc_world_y_mps2 * 1000.0f);

  /* 计算世界系加速度残差模长。 */
  acc_residual_mms2 = sqrtf(acc_residual_x_mms2 * acc_residual_x_mms2 +
                            acc_residual_y_mms2 * acc_residual_y_mms2);

  /* 先根据编码器速度计算本周期是否满足“轮在动”的条件。 */
  fused_speed_norm_mms = sqrtf(vel_world_x_enc_mms * vel_world_x_enc_mms +
                               vel_world_y_enc_mms * vel_world_y_enc_mms);

  /* 再检查是否出现“编码器在动但 IMU 几乎没响应”的硬打滑条件。 */
  encoder_only_slip = Fusion_App_IsEncoderOnlySlip(fused_speed_norm_mms,
                                                   &imu_state,
                                                   imu_valid);

  if (zupt_active != 0U)
  {
    slip_score = 0.0f;
    slip_flag = 0U;
    encoder_weight = 1.0f;
  }
  else if (imu_valid != 0U)
  {
    /* 根据速度残差、加速度残差、Z 向冲击、地形变化等量计算综合打滑评分。 */
    slip_score = Fusion_App_ComputeSlipScore(vel_residual_mms,
                                             acc_residual_mms2,
                                             acc_world_z_mps2,
                                             delta_height_mm,
                                             vertical_vel_mms);

    /* 如果命中“编码器在动但 IMU 没响应”的硬条件，直接把评分拉满。 */
    if (encoder_only_slip != 0U)
    {
      slip_score = 1.0f;
    }

    /* 根据综合打滑评分更新打滑锁存状态。 */
    slip_flag = Fusion_App_UpdateSlipLatch(slip_score, fused_speed_norm_mms);

    /* 根据打滑评分和打滑锁存状态，生成当前编码器权重。 */
    encoder_weight = Fusion_App_ComputeEncoderWeight(slip_score);
  }
  else
  {
    /*
     * IMU 当前不可用时，不再用 IMU 残差去误判打滑。
     * 这里把系统明确退化成“编码器主导模式”，优先验证距离累计是否正确。
     */
    slip_score = 0.0f;
    slip_flag = 0U;
    encoder_weight = 1.0f;
  }

  /* 用编码器世界系速度和 IMU 世界系速度做自适应融合，得到世界系 X 融合速度。 */
  vel_world_x_fused_mms = encoder_weight * vel_world_x_enc_mms +
                          (1.0f - encoder_weight) * vel_world_x_imu_pred_mms;

  /* 用编码器世界系速度和 IMU 世界系速度做自适应融合，得到世界系 Y 融合速度。 */
  vel_world_y_fused_mms = encoder_weight * vel_world_y_enc_mms +
                          (1.0f - encoder_weight) * vel_world_y_imu_pred_mms;

  /* 进一步用融合后的世界系速度反向约束 IMU 传播速度，抑制长期漂移。 */
  imuWorldVelXMms = vel_world_x_fused_mms;

  /* 同步用融合后的 Y 速度更新 IMU 传播速度。 */
  imuWorldVelYMms = vel_world_y_fused_mms;

  /* 把融合后的世界系速度再旋转回机体系，供状态输出和调试使用。 */
  Fusion_App_RotateWorldToBody(imu_state.yaw_deg,
                               vel_world_x_fused_mms,
                               vel_world_y_fused_mms,
                               &vel_body_x_fused_mms,
                               &vel_body_y_fused_mms);

  /* 重新计算融合后世界系速度模长。 */
  fused_speed_norm_mms = sqrtf(vel_world_x_fused_mms * vel_world_x_fused_mms +
                               vel_world_y_fused_mms * vel_world_y_fused_mms);

  if (zupt_active != 0U)
  {
    vel_world_x_imu_pred_mms = 0.0f;
    vel_world_y_imu_pred_mms = 0.0f;
    vel_world_x_fused_mms = 0.0f;
    vel_world_y_fused_mms = 0.0f;
    vel_body_x_fused_mms = 0.0f;
    vel_body_y_fused_mms = 0.0f;
    vel_residual_x_mms = 0.0f;
    vel_residual_y_mms = 0.0f;
    vel_residual_mms = 0.0f;
    acc_residual_x_mms2 = 0.0f;
    acc_residual_y_mms2 = 0.0f;
    acc_residual_mms2 = 0.0f;
    fused_speed_norm_mms = 0.0f;
    motion_state = IMU_APP_MOTION_STATIONARY;
  }
  else
  {
    /* 根据融合结果重新判断当前运动状态。 */
    motion_state = Fusion_App_ClassifyMotion(slip_flag,
                                             fused_speed_norm_mms,
                                             acc_world_x_mps2,
                                             acc_world_y_mps2);
  }

  /* 如果互斥锁存在，则在写共享状态前先加锁。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexAcquire(fusionStateMutex, osWaitForever);
  }

  /* 写入当前航向角。 */
  fusionState.yaw_deg = imu_state.yaw_deg;

  /* 写入当前俯仰角。 */
  fusionState.pitch_deg = imu_state.pitch_deg;

  /* 写入当前横滚角。 */
  fusionState.roll_deg = imu_state.roll_deg;

  /* 写入 IMU 世界系 X 加速度。 */
  fusionState.accel_world_x_mps2 = acc_world_x_mps2;

  /* 写入 IMU 世界系 Y 加速度。 */
  fusionState.accel_world_y_mps2 = acc_world_y_mps2;

  /* 写入 IMU 世界系 Z 加速度。 */
  fusionState.accel_world_z_mps2 = acc_world_z_mps2;

  /* 写入 ToF 原始滤波距离。 */
  fusionState.ground_distance_raw_mm = lidar_state.filtered_distance_mm;

  /* 写入倾角补偿后的垂向地面距离。 */
  fusionState.ground_distance_mm = ground_height_tof_mm;

  /* 写入当前 ToF 有效标志。 */
  fusionState.ground_valid = lidar_state.valid;

  /* 写入 ToF + IMU_Z 融合后的相对地面高度。 */
  fusionState.ground_height_fused_mm = ground_height_fused_mm;

  /* 写入融合后的垂向速度。 */
  fusionState.vertical_vel_mms = vertical_vel_mms;

  /* 写入相邻两周期的高度变化。 */
  fusionState.delta_height_mm = delta_height_mm;

  /* 写入当前地形补偿系数。 */
  fusionState.terrain_scale = terrain_scale;

  /* 写入补偿后的机体系 X 位移增量。 */
  fusionState.delta_body_x_comp_mm = delta_body_x_comp_mm;

  /* 写入补偿后的机体系 Y 位移增量。 */
  fusionState.delta_body_y_comp_mm = delta_body_y_comp_mm;

  /* 写入编码器世界系 X 速度。 */
  fusionState.vel_world_x_enc_mms = vel_world_x_enc_mms;

  /* 写入编码器世界系 Y 速度。 */
  fusionState.vel_world_y_enc_mms = vel_world_y_enc_mms;

  /* 写入 IMU 世界系传播 X 速度。 */
  fusionState.vel_world_x_imu_mms = vel_world_x_imu_pred_mms;

  /* 写入 IMU 世界系传播 Y 速度。 */
  fusionState.vel_world_y_imu_mms = vel_world_y_imu_pred_mms;

  /* 写入融合后的世界系 X 速度。 */
  fusionState.vel_world_x_fused_mms = vel_world_x_fused_mms;

  /* 写入融合后的世界系 Y 速度。 */
  fusionState.vel_world_y_fused_mms = vel_world_y_fused_mms;

  /* 写入融合后的机体系 X 速度。 */
  fusionState.vel_body_x_mms = vel_body_x_fused_mms;

  /* 写入融合后的机体系 Y 速度。 */
  fusionState.vel_body_y_mms = vel_body_y_fused_mms;

  /* 用融合后的世界系 X 速度积分得到最终世界系 X 位置。 */
  fusionState.pos_world_x_mm += vel_world_x_fused_mms * FUSION_APP_DT_SEC;

  /* 用融合后的世界系 Y 速度积分得到最终世界系 Y 位置。 */
  fusionState.pos_world_y_mm += vel_world_y_fused_mms * FUSION_APP_DT_SEC;

  /* 写入速度残差模长。 */
  fusionState.vel_residual_mms = vel_residual_mms;

  /* 写入加速度残差模长。 */
  fusionState.acc_residual_mms2 = acc_residual_mms2;

  /* 写入综合打滑评分。 */
  fusionState.slip_score = slip_score;

  /* 写入当前编码器权重。 */
  fusionState.encoder_weight = encoder_weight;

  /* 写入最终打滑标志。 */
  fusionState.slip_flag = slip_flag;

  /* 写入最终运动状态。 */
  fusionState.motion_state = motion_state;

  /* 写入最近一次更新时间戳。 */
  fusionState.update_tick = osKernelGetTickCount();

  /* 如果互斥锁存在，则在写完共享状态后释放。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexRelease(fusionStateMutex);
  }
}

void Fusion_App_ResetPosition(void)
{
  imuWorldVelXMms = 0.0f;
  imuWorldVelYMms = 0.0f;
  prevEncWorldVelXMms = 0.0f;
  prevEncWorldVelYMms = 0.0f;
  slipLatched = 0U;

  if (fusionStateMutex != NULL)
  {
    (void)osMutexAcquire(fusionStateMutex, osWaitForever);
  }

  fusionState.pos_world_x_mm = 0.0f;
  fusionState.pos_world_y_mm = 0.0f;
  fusionState.vel_world_x_enc_mms = 0.0f;
  fusionState.vel_world_y_enc_mms = 0.0f;
  fusionState.vel_world_x_imu_mms = 0.0f;
  fusionState.vel_world_y_imu_mms = 0.0f;
  fusionState.vel_world_x_fused_mms = 0.0f;
  fusionState.vel_world_y_fused_mms = 0.0f;
  fusionState.vel_body_x_mms = 0.0f;
  fusionState.vel_body_y_mms = 0.0f;
  fusionState.vel_residual_mms = 0.0f;
  fusionState.acc_residual_mms2 = 0.0f;
  fusionState.slip_score = 0.0f;
  fusionState.encoder_weight = FUSION_APP_ENCODER_WEIGHT_MAX;
  fusionState.slip_flag = 0U;
  fusionState.motion_state = IMU_APP_MOTION_STATIONARY;
  fusionState.update_tick = osKernelGetTickCount();

  if (fusionStateMutex != NULL)
  {
    (void)osMutexRelease(fusionStateMutex);
  }
}

void Fusion_App_GetState(fusion_app_state_t *out_state)
{
  /* 如果调用方没有给输出指针，则直接返回。 */
  if (out_state == NULL)
  {
    return;
  }

  /* 如果互斥锁存在，则在复制共享状态前先加锁。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexAcquire(fusionStateMutex, osWaitForever);
  }

  /* 把当前融合状态完整复制给调用方。 */
  (void)memcpy(out_state, (const void *)&fusionState, sizeof(fusion_app_state_t));

  /* 如果互斥锁存在，则复制完成后释放。 */
  if (fusionStateMutex != NULL)
  {
    (void)osMutexRelease(fusionStateMutex);
  }
}
