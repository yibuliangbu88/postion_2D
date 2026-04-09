/**
 * @file virtual_sensor_app.h
 * @brief 虚拟传感器接口，用于在没有真实 IMU/磁编码器时验证融合链路。
 */
#ifndef VIRTUAL_SENSOR_APP_H
#define VIRTUAL_SENSOR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"

typedef struct
{
  /* 当前虚拟时刻，单位 ms。 */
  uint32_t tick_ms;

  /* 机体系真实位置与速度，供调试观察。 */
  float body_pos_x_mm;
  float body_pos_y_mm;
  float body_vel_x_mms;
  float body_vel_y_mms;

  /* 虚拟 IMU 输出。 */
  float yaw_deg;
  float pitch_deg;
  float roll_deg;
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;

  /* 两个虚拟编码器的绝对角度计数与累计计数。 */
  uint16_t encoder_angle_cnt[2];
  int32_t encoder_total_cnt[2];

  /* 1 表示当前人为注入打滑窗口。 */
  uint8_t slip_flag;
} virtual_sensor_snapshot_t;

void VirtualSensor_App_Init(void);
void VirtualSensor_App_GetSnapshot(virtual_sensor_snapshot_t *out_snapshot);

#ifdef __cplusplus
}
#endif

#endif /* VIRTUAL_SENSOR_APP_H */
