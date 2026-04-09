/**
 * @file fusion_app.h
 * @brief 多传感器融合接口定义。
 *
 * 本模块负责把：
 * 1. IMU 的姿态角与机体系加速度
 * 2. 双磁编码器的机体系位移/速度
 * 3. ToF 的机体到地面距离
 * 统一融合到同一个导航坐标系中。
 *
 * 这里采用的工程约定是：
 * - 世界坐标系 W 与惯性坐标系 I 视为同一个坐标系。
 * - 编码器先在机体系 B 中求位移，再旋转到 W 系。
 * - IMU 先把加速度从 B 系转到 W 系，再参与传播与残差检测。
 */
#ifndef FUSION_APP_H
#define FUSION_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "IMU_app.h"

/*
 * 融合任务周期固定为 2ms。
 * 这个周期同时对应 500Hz 融合频率。
 */
#define FUSION_APP_TASK_PERIOD_MS            (2U)

/*
 * 标称机体离地参考高度，单位 mm。
 * 这个值用于地形补偿和高度偏差判断。
 */
#define FUSION_APP_REF_GROUND_MM             (120.0f)

/**
 * @brief 融合结果状态快照。
 *
 * 说明：
 * - 该结构体既包含最终对外输出量，
 *   也包含调试非常关键的中间量。
 * - 这样调试时不需要反复翻代码推断“当前到底是哪一级出了问题”。
 */
typedef struct
{
  /* 当前航向角，单位度。 */
  float yaw_deg;

  /* 当前俯仰角，单位度。 */
  float pitch_deg;

  /* 当前横滚角，单位度。 */
  float roll_deg;

  /* IMU 从机体系转换到惯性/世界系后的 X 向加速度，单位 m/s^2。 */
  float accel_world_x_mps2;

  /* IMU 从机体系转换到惯性/世界系后的 Y 向加速度，单位 m/s^2。 */
  float accel_world_y_mps2;

  /* IMU 从机体系转换到惯性/世界系后的 Z 向加速度，单位 m/s^2。 */
  float accel_world_z_mps2;

  /* ToF 原始滤波距离，单位 mm。 */
  float ground_distance_raw_mm;

  /* 倾角补偿后的垂向地面距离，单位 mm。 */
  float ground_distance_mm;

  /* 地面距离当前是否有效。 */
  uint8_t ground_valid;

  /* ToF 与 IMU_Z 融合得到的相对地面高度，单位 mm。 */
  float ground_height_fused_mm;

  /* 融合得到的垂向速度，单位 mm/s。 */
  float vertical_vel_mms;

  /* 相邻两周期的融合高度增量，单位 mm。 */
  float delta_height_mm;

  /* 基于地形起伏与姿态投影得到的最终地形补偿系数。 */
  float terrain_scale;

  /* 补偿后的机体系 X 向位移增量，单位 mm。 */
  float delta_body_x_comp_mm;

  /* 补偿后的机体系 Y 向位移增量，单位 mm。 */
  float delta_body_y_comp_mm;

  /* 编码器给出的世界系 X 向速度，单位 mm/s。 */
  float vel_world_x_enc_mms;

  /* 编码器给出的世界系 Y 向速度，单位 mm/s。 */
  float vel_world_y_enc_mms;

  /* IMU 惯性传播得到的世界系 X 向速度，单位 mm/s。 */
  float vel_world_x_imu_mms;

  /* IMU 惯性传播得到的世界系 Y 向速度，单位 mm/s。 */
  float vel_world_y_imu_mms;

  /* 融合后的世界系 X 向速度，单位 mm/s。 */
  float vel_world_x_fused_mms;

  /* 融合后的世界系 Y 向速度，单位 mm/s。 */
  float vel_world_y_fused_mms;

  /* 融合后的机体系 X 向速度，单位 mm/s。 */
  float vel_body_x_mms;

  /* 融合后的机体系 Y 向速度，单位 mm/s。 */
  float vel_body_y_mms;

  /* 最终世界系 X 位置，单位 mm。 */
  float pos_world_x_mm;

  /* 最终世界系 Y 位置，单位 mm。 */
  float pos_world_y_mm;

  /* 编码器世界系速度与 IMU 世界系速度之间的残差模长，单位 mm/s。 */
  float vel_residual_mms;

  /* 编码器世界系加速度与 IMU 世界系加速度之间的残差模长，单位 mm/s^2。 */
  float acc_residual_mms2;

  /* 综合打滑评分，范围建议理解为 0.0 ~ 1.0。 */
  float slip_score;

  /* 当前周期使用的编码器权重。 */
  float encoder_weight;

  /* 当前是否判定为打滑。 */
  uint8_t slip_flag;

  /* 当前运动状态。 */
  imu_app_motion_state_t motion_state;

  /* 最近一次更新对应的 RTOS tick。 */
  uint32_t update_tick;
} fusion_app_state_t;

/* 初始化融合模块运行时状态。 */
void Fusion_App_Init(void);

/* 执行一次融合周期计算。 */
void Fusion_App_TaskStep(void);

/* 清零当前平面位置与相关平面速度积分状态。 */
void Fusion_App_ResetPosition(void);

/* 读取一份最新融合状态快照。 */
void Fusion_App_GetState(fusion_app_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* FUSION_APP_H */
