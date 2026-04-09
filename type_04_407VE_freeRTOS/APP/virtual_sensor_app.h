/**
 * @file virtual_sensor_app.h
 * @brief ????????????????? IMU/?????????
 */
#ifndef VIRTUAL_SENSOR_APP_H
#define VIRTUAL_SENSOR_APP_H
#ifdef __cplusplus
extern "C" {
#endif
#include "stdint.h"
typedef struct
{
  uint32_t tick_ms;
  float body_pos_x_mm;
  float body_pos_y_mm;
  float body_vel_x_mms;
  float body_vel_y_mms;
  float yaw_deg;
  float pitch_deg;
  float roll_deg;
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;
  uint16_t encoder_angle_cnt[2];
  int32_t encoder_total_cnt[2];
  uint8_t slip_flag;
} virtual_sensor_snapshot_t;
void VirtualSensor_App_Init(void);
void VirtualSensor_App_GetSnapshot(virtual_sensor_snapshot_t *out_snapshot);
#ifdef __cplusplus
}
#endif

#endif /* VIRTUAL_SENSOR_APP_H */
