/**
 * @file IMU_app.h
 * @brief IMU 应用层接口与状态定义。
 *
 * 本模块位于底层 IMU 驱动和上层融合算法之间，
 * 主要负责把底层姿态、角速度、线加速度等原始数据整理成上层可直接使用的状态量。
 */
#ifndef IMU_APP_H
#define IMU_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32f4xx_hal.h"
#include "dm_imu.h"

/* IMU 任务周期，2ms 对应 500Hz。 */
#define IMU_APP_TASK_PERIOD_MS            (2U)

/**
 * @brief 运动状态分类结果。
 */
typedef enum
{
  /* 机体静止或近似静止。 */
  IMU_APP_MOTION_STATIONARY = 0U,

  /* 机体在运动，但当前没有明显打滑特征。 */
  IMU_APP_MOTION_MOVING     = 1U,

  /* 当前检测到打滑风险或打滑行为。 */
  IMU_APP_MOTION_SLIP       = 2U
} imu_app_motion_state_t;

/**
 * @brief IMU 应用层输出状态。
 */
typedef struct
{
  /* 1 表示当前周期内 IMU 数据在超时窗口内有效，0 表示当前只能视为失联/过期。 */
  uint8_t data_valid;

  /* 欧拉角，单位 degree。 */
  float yaw_deg;
  float pitch_deg;
  float roll_deg;

  /* IMU 原始线加速度，单位 m/s^2。 */
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;

  /* IMU 原始角速度，单位 rad/s。 */
  float gyro_x_rps;
  float gyro_y_rps;
  float gyro_z_rps;

  /* IMU 原始四元数。 */
  float quat_w;
  float quat_x;
  float quat_y;
  float quat_z;

  /* 欧拉角弧度制，便于上层直接做三角函数运算。 */
  float yaw_rad;
  float pitch_rad;
  float roll_rad;

  /* 原始机体系加速度模长，单位 m/s^2。 */
  float accel_norm_mps2;

  /* 原始机体系角速度模长，单位 rad/s。 */
  float gyro_norm_rps;

  /* 机体系加速度转世界系后的结果，未做重力补偿，单位 m/s^2。 */
  float accel_world_x_mps2;
  float accel_world_y_mps2;
  float accel_world_z_mps2;

  /* 世界系加速度去重力后的结果，便于直接做平动分析，单位 m/s^2。 */
  float linear_accel_world_x_mps2;
  float linear_accel_world_y_mps2;
  float linear_accel_world_z_mps2;

  /* 常用派生量，直接给上层调试和控制使用。 */
  float yaw_rate_rps;
  float yaw_rate_dps;

  /* 融合后的机体系速度，单位 mm/s。 */
  float fused_vel_body_x_mms;
  float fused_vel_body_y_mms;

  /* 积分得到的世界系位置，单位 mm。 */
  float fused_pos_world_x_mm;
  float fused_pos_world_y_mm;

  /* IMU/编码器一致性逻辑给出的打滑标志。 */
  uint8_t slip_flag;

  /* 当前运动状态分类。 */
  imu_app_motion_state_t motion_state;

  /* 最近一次收到有效 IMU 数据时对应的 RTOS tick。 */
  uint32_t last_rx_tick;

  /* IMU 当前温度，单位摄氏度。当前驱动若未解析到温度帧，则该值仅作缓存展示。 */
  float temperature_degC;
} imu_app_state_t;

/*
 * IMU 温控目标范围，单位为 0.01 摄氏度。
 * 例如 3500 表示 35.00 摄氏度。
 */
#define IMU_APP_TEMP_CTRL_MIN_CDEG        (0U)
#define IMU_APP_TEMP_CTRL_MAX_CDEG        (6000U)
#define IMU_APP_TEMP_CTRL_DEFAULT_CDEG    (3500U)

/* 初始化 IMU 应用层运行时上下文。 */
void IMU_App_Init(void);

/* 执行一次 IMU 周期处理。 */
void IMU_App_TaskStep(void);

/* 主动请求一轮 IMU 全量数据：欧拉角、加速度、角速度、四元数。 */
void IMU_App_RequestAll(void);

/* 把一帧 CAN 数据送入 IMU 解析路径。 */
void IMU_App_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/* 读取最新 IMU 状态。 */
void IMU_App_GetState(imu_app_state_t *out_state);

/* 读取底层原始 IMU 驱动对象，便于直接查看协议解析结果。 */
void IMU_App_GetRawDriverState(imu_t *out_imu_raw);

/*
 * 设置 IMU 温控参数。
 * `enable` 为 1 表示开启温控，0 表示关闭温控。
 * `target_temp_cdeg` 为目标温度，单位 0.01 摄氏度。
 */
HAL_StatusTypeDef IMU_App_SetTempControl(uint8_t enable, uint16_t target_temp_cdeg);

/* 读取最近一次配置的 IMU 温控参数。 */
void IMU_App_GetTempControl(uint8_t *enable, uint16_t *target_temp_cdeg);

#ifdef __cplusplus
}
#endif

#endif /* IMU_APP_H */
