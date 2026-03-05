/**
 * @file fusion_app.h
 * @brief Multi-sensor fusion interfaces: IMU + encoder + ToF compensation.
 * @brief 多传感器融合接口：IMU + 磁编码器 + ToF地形补偿。
 *
 * Design intent / 设计意图：
 * - Keep one consistent fusion snapshot for other APP modules.
 *   为其他APP模块提供一致的融合状态快照。
 * - Execute at fixed period (500Hz) for deterministic integration.
 *   固定500Hz运行，保证积分计算的确定性。
 * - Protect shared state with RTOS mutex.
 *   使用RTOS互斥锁保护共享状态。
 */
#ifndef FUSION_APP_H
#define FUSION_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "IMU_app.h"

/* 2 ms task period = 500 Hz. / 任务周期2ms，即500Hz。 */
#define FUSION_APP_TASK_PERIOD_MS            (2U)

/* Reference body-to-ground distance for terrain compensation.
 * 地形补偿的机体离地参考高度。 */
#define FUSION_APP_REF_GROUND_MM             (120.0f)

/**
 * @brief Fusion output state snapshot.
 * @brief 融合输出状态快照。
 */
typedef struct
{
  /* Heading angle in degree. / 航向角（度）。 */
  float yaw_deg;

  /* Terrain compensation factor. / 地形补偿系数。 */
  float terrain_scale;
  /* Filtered ground distance in mm. / 滤波后的地面距离（mm）。 */
  float ground_distance_mm;
  /* 1: valid, 0: invalid. / 1有效，0无效。 */
  uint8_t ground_valid;

  /* Body-frame velocity in mm/s. / 机体系速度（mm/s）。 */
  float vel_body_x_mms;
  float vel_body_y_mms;

  /* World-frame integrated position in mm. / 世界系积分位置（mm）。 */
  float pos_world_x_mm;
  float pos_world_y_mm;

  /* Terrain-compensated body increment in mm. / 地形补偿后的机体系位移增量（mm）。 */
  float delta_body_x_comp_mm;
  float delta_body_y_comp_mm;

  /* Slip flag from IMU/encoder fusion. / IMU与编码器联合判定打滑标志。 */
  uint8_t slip_flag;
  /* Motion state from IMU classifier. / IMU运动状态分类。 */
  imu_app_motion_state_t motion_state;
  /* Last update RTOS tick. / 最近一次更新的系统Tick。 */
  uint32_t update_tick;
} fusion_app_state_t;

/**
 * @brief Initialize fusion runtime context.
 * @brief 初始化融合模块运行时上下文。
 */
void Fusion_App_Init(void);

/**
 * @brief Execute one fusion cycle.
 * @brief 执行一次融合周期计算。
 */
void Fusion_App_TaskStep(void);

/**
 * @brief Get a copy of latest fusion state.
 * @brief 获取最新融合状态副本。
 * @param[out] out_state Output pointer / 输出状态指针
 */
void Fusion_App_GetState(fusion_app_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif // FUSION_APP_H
