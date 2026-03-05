/**
 * @file encode_app.h
 * @brief Encoder odometry interfaces and state definitions.
 * @brief 磁编码器里程计接口与状态定义。
 */
#ifndef ENCODE_APP_H
#define ENCODE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"

/* 2 ms task period = 500 Hz. / 任务周期2ms（500Hz）。 */
#define ENCODE_APP_TASK_PERIOD_MS      (2U)

/* Wheel geometry defaults. / 默认轮系几何参数。 */
#define ENCODE_APP_WHEEL_DIAMETER_MM    (70.0f)
#define ENCODE_APP_WHEEL_RADIUS_ID1_MM  (35.0f)
#define ENCODE_APP_WHEEL_RADIUS_ID2_MM  (35.0f)
#define ENCODE_APP_WHEEL_ANGLE_DEG      (90.0f)
#define ENCODE_APP_WHEEL_ANGLE_MIN_DEG  (60.0f)
#define ENCODE_APP_WHEEL_ANGLE_MAX_DEG  (120.0f)

/* AS5048 counts per revolution. / AS5048单圈计数。 */
#define ENCODE_APP_COUNTS_PER_REV      (16384.0f)

/**
 * @brief Encoder odometry runtime snapshot.
 * @brief 编码器里程计运行态快照。
 */
typedef struct
{
  /* Raw count increment of two sensors. / 两路传感器原始计数增量。 */
  int32_t raw_delta_cnt_id1;
  int32_t raw_delta_cnt_id2;

  /* Wheel tangential increments in mm. / 两轮切向位移增量（mm）。 */
  float delta_id1_mm;
  float delta_id2_mm;

  /* Body-frame increment in mm. / 机体系位移增量（mm）。 */
  float delta_body_x_mm;
  float delta_body_y_mm;

  /* Integrated body-frame position in mm. / 机体系积分位置（mm）。 */
  float pos_body_x_mm;
  float pos_body_y_mm;

  /* Integrated world-frame position in mm. / 世界系积分位置（mm）。 */
  float pos_world_x_mm;
  float pos_world_y_mm;

  /* Body-frame velocity in mm/s. / 机体系速度（mm/s）。 */
  float vel_body_x_mms;
  float vel_body_y_mms;

  /* Body-frame acceleration in mm/s^2. / 机体系加速度（mm/s^2）。 */
  float acc_body_x_mms2;
  float acc_body_y_mms2;

  /* 1: slip detected, 0: normal. / 1打滑，0正常。 */
  uint8_t slip_flag;
} encode_app_state_t;

/**
 * @brief Initialize encoder app.
 * @brief 初始化编码器APP模块。
 */
void Encode_App_Init(void);

/**
 * @brief Execute one odometry update cycle.
 * @brief 执行一次里程计更新周期。
 */
void Encode_App_TaskStep(void);

/**
 * @brief Get latest encoder state snapshot.
 * @brief 获取最新编码器状态快照。
 * @param[out] out_state output buffer / 输出缓冲区
 */
void Encode_App_GetState(encode_app_state_t *out_state);

/**
 * @brief Set runtime geometry calibration.
 * @brief 设置运行时几何参数标定值。
 */
void Encode_App_SetGeometry(float radius_id1_mm, float radius_id2_mm, float wheel_angle_deg);

/**
 * @brief Get current runtime geometry calibration.
 * @brief 读取当前运行时几何参数标定值。
 */
void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg);

#ifdef __cplusplus
}
#endif

#endif // ENCODE_APP_H
