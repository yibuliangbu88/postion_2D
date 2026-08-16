#ifndef FUSION_APP_H
#define FUSION_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "IMU_app.h"

#define FUSION_APP_TASK_PERIOD_MS            (1U)
#define FUSION_APP_REF_GROUND_MM             (120.0f)

typedef struct
{
  float yaw_deg;
  float pitch_deg;
  float roll_deg;

  float accel_world_x_mps2;
  float accel_world_y_mps2;
  float accel_world_z_mps2;

  float ground_distance_raw_mm;
  float ground_distance_mm;
  uint8_t ground_valid;

  float ground_height_fused_mm;
  float vertical_vel_mms;
  float delta_height_mm;
  float terrain_scale;

  float delta_body_x_comp_mm;
  float delta_body_y_comp_mm;

  float vel_world_x_enc_mms;
  float vel_world_y_enc_mms;
  float vel_world_x_imu_mms;
  float vel_world_y_imu_mms;
  float vel_world_x_fused_mms;
  float vel_world_y_fused_mms;

  float vel_body_x_mms;
  float vel_body_y_mms;

  float pos_world_x_mm;
  float pos_world_y_mm;

  float vel_residual_mms;
  float acc_residual_mms2;
  float slip_score;
  float encoder_weight;

  uint8_t slip_flag;
  uint8_t slip_x_active;
  uint8_t slip_y_active;
  imu_app_motion_state_t motion_state;
  uint32_t update_tick;
} fusion_app_state_t;

void Fusion_App_Init(void);
void Fusion_App_TaskStep(void);
void Fusion_App_Task(void *argument);
void Fusion_App_ResetPosition(void);
void Fusion_App_GetState(fusion_app_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* FUSION_APP_H */
