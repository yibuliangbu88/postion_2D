/**
 * @file IMU_app.h
 * @brief IMU ????????
 *
 * ????????? IMU ????????????/???????
 * ??????????????????
 */
#ifndef IMU_APP_H
#define IMU_APP_H
#ifdef __cplusplus
extern "C" {
#endif
#include "stdint.h"
#include "stm32f4xx_hal.h"
#include "dm_imu.h"
/* IMU ?????2ms ?? 500Hz? */
#define IMU_APP_TASK_PERIOD_MS            (2U)
/**
 * @brief IMU ?????
 */
typedef enum
{
  IMU_APP_MOTION_STATIONARY = 0U,
  IMU_APP_MOTION_MOVING     = 1U,
  IMU_APP_MOTION_SLIP       = 2U
} imu_app_motion_state_t;
/**
 * @brief IMU ????????
 */
typedef struct
{
  uint8_t data_valid;
  float yaw_deg;
  float pitch_deg;
  float roll_deg;
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;
  float gyro_x_rps;
  float gyro_y_rps;
  float gyro_z_rps;
  float quat_w;
  float quat_x;
  float quat_y;
  float quat_z;
  float yaw_rad;
  float pitch_rad;
  float roll_rad;
  float accel_norm_mps2;
  float gyro_norm_rps;
  float accel_world_x_mps2;
  float accel_world_y_mps2;
  float accel_world_z_mps2;
  float linear_accel_world_x_mps2;
  float linear_accel_world_y_mps2;
  float linear_accel_world_z_mps2;
  float yaw_rate_rps;
  float yaw_rate_dps;
  float fused_vel_body_x_mms;
  float fused_vel_body_y_mms;
  float imu_vel_body_x_mms;
  float imu_vel_body_y_mms;
  float fused_pos_world_x_mm;
  float fused_pos_world_y_mm;
  uint8_t slip_flag;
  imu_app_motion_state_t motion_state;
  uint32_t last_rx_tick;
  float temperature_degC;
} imu_app_state_t;
#define IMU_APP_TEMP_CTRL_MIN_CDEG        (0U)
#define IMU_APP_TEMP_CTRL_MAX_CDEG        (6000U)
#define IMU_APP_TEMP_CTRL_DEFAULT_CDEG    (3500U)
void IMU_App_Init(void);
void IMU_App_TaskStep(void);
void IMU_App_Task(void *argument);
void IMU_App_RequestAll(void);
void IMU_App_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void IMU_App_GetState(imu_app_state_t *out_state);
void IMU_App_GetRawDriverState(imu_t *out_imu_raw);
HAL_StatusTypeDef IMU_App_SetTempControl(uint8_t enable, uint16_t target_temp_cdeg);
void IMU_App_GetTempControl(uint8_t *enable, uint16_t *target_temp_cdeg);
#ifdef __cplusplus
}
#endif
#endif /* IMU_APP_H */

