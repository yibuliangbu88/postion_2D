#include "fusion_app.h"

#include "app_build_config.h"
#include "encode_app.h"
#include "lidar_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

#include <math.h>
#include <string.h>

#define FUSION_APP_MOVE_SPEED_TH_MMS          (APP_FUSION_MOVE_SPEED_TH_MMS)
#define FUSION_APP_IMU_SLIP_CONFIRM_CNT       (APP_FUSION_IMU_SLIP_CONFIRM_CNT)
#define FUSION_APP_IMU_SLIP_RELEASE_CNT       (APP_FUSION_IMU_SLIP_RELEASE_CNT)
#define FUSION_APP_IMU_SLIP_CONFIRM_X_CNT     (APP_FUSION_IMU_SLIP_CONFIRM_X_CNT)
#define FUSION_APP_IMU_SLIP_RELEASE_X_CNT     (APP_FUSION_IMU_SLIP_RELEASE_X_CNT)
#define FUSION_APP_IMU_VEL_COMPARE_SCALE_X    (APP_FUSION_IMU_VEL_COMPARE_SCALE_X)
#define FUSION_APP_IMU_VEL_COMPARE_SCALE_Y    (APP_FUSION_IMU_VEL_COMPARE_SCALE_Y)
#define FUSION_APP_IMU_VEL_DIFF_X_MMS         (APP_FUSION_IMU_SLIP_VEL_DIFF_X_MMS)
#define FUSION_APP_IMU_VEL_DIFF_Y_MMS         (APP_FUSION_IMU_SLIP_VEL_DIFF_Y_MMS)
#define FUSION_APP_IMU_VEL_RATIO_X            (APP_FUSION_IMU_SLIP_VEL_RATIO_X)
#define FUSION_APP_IMU_VEL_RATIO_Y            (APP_FUSION_IMU_SLIP_VEL_RATIO_Y)
#define FUSION_APP_IMU_VEL_RATIO_EPS_MMS      (APP_FUSION_IMU_SLIP_VEL_RATIO_EPS_MMS)
#define FUSION_APP_IMU_STATIC_ENC_X_MMS       (APP_FUSION_IMU_STATIC_ENC_X_MMS)
#define FUSION_APP_IMU_STATIC_ENC_Y_MMS       (APP_FUSION_IMU_STATIC_ENC_Y_MMS)
#define FUSION_APP_IMU_STATIC_VEL_X_MMS       (APP_FUSION_IMU_STATIC_VEL_X_MMS)
#define FUSION_APP_IMU_STATIC_VEL_Y_MMS       (APP_FUSION_IMU_STATIC_VEL_Y_MMS)
#define FUSION_APP_SLIP_ENC_LPF_ALPHA         (APP_FUSION_SLIP_ENC_VEL_LPF_ALPHA)
#define FUSION_APP_SLIP_IMU_LPF_ALPHA         (APP_FUSION_SLIP_IMU_VEL_LPF_ALPHA)
#define FUSION_APP_SLIP_BASELINE_LPF_ALPHA    (APP_FUSION_SLIP_BASELINE_LPF_ALPHA)
#define FUSION_APP_SLIP_SCORE_FULL_SCALE_MMS  (APP_FUSION_SLIP_SCORE_FULL_SCALE_MMS)
#define FUSION_APP_ENCODER_WEIGHT_NORMAL      (APP_FUSION_ENCODER_WEIGHT_NORMAL)
#define FUSION_APP_ENCODER_WEIGHT_SLIP        (APP_FUSION_ENCODER_WEIGHT_SLIP)
#define FUSION_APP_HEIGHT_OFFSET_MM           (APP_FUSION_HEIGHT_OFFSET_MM)

static volatile fusion_app_state_t fusionState;
volatile uint32_t g_fusion_task_entry_count = 0U;
volatile uint32_t g_fusion_task_loop_count = 0U;
static SemaphoreHandle_t fusionStateMutex = NULL;
static float s_fused_pos_x_mm = 0.0f;
static float s_fused_pos_y_mm = 0.0f;
static uint8_t s_slip_x_latched = 0U;
static uint8_t s_slip_y_latched = 0U;
static uint8_t s_slip_x_confirm_cnt = 0U;
static uint8_t s_slip_y_confirm_cnt = 0U;
static uint8_t s_slip_x_release_cnt = 0U;
static uint8_t s_slip_y_release_cnt = 0U;
static float s_slip_enc_vx_lpf_mms = 0.0f;
static float s_slip_enc_vy_lpf_mms = 0.0f;
static float s_slip_imu_vx_lpf_mms = 0.0f;
static float s_slip_imu_vy_lpf_mms = 0.0f;
static float s_slip_enc_vx_base_mms = 0.0f;
static float s_slip_enc_vy_base_mms = 0.0f;
static float s_slip_imu_vx_base_mms = 0.0f;
static float s_slip_imu_vy_base_mms = 0.0f;
static float s_prev_yaw_deg = 0.0f;
static uint8_t s_prev_yaw_valid = 0U;

static float Fusion_App_AbsF(float value)
{
  return (value >= 0.0f) ? value : -value;
}

static float Fusion_App_ClampNonNegative(float value)
{
  if (value < 0.0f)
  {
    return 0.0f;
  }

  return value;
}

static float Fusion_App_ClampF(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }

  if (value > max_value)
  {
    return max_value;
  }

  return value;
}

static float Fusion_App_LpfUpdate(float prev_value, float input_value, float alpha)
{
  if (alpha <= 0.0f)
  {
    return prev_value;
  }
  if (alpha >= 1.0f)
  {
    return input_value;
  }
  return prev_value + alpha * (input_value - prev_value);
}


static float Fusion_App_NormalizeYawDeg(float yaw_deg)
{
  while (yaw_deg >= 180.0f)
  {
    yaw_deg -= 360.0f;
  }
  while (yaw_deg < -180.0f)
  {
    yaw_deg += 360.0f;
  }
  return yaw_deg;
}

static float Fusion_App_GetYawMidDeg(float current_yaw_deg)
{
  float yaw_mid_deg;
  float yaw_delta_deg;

  current_yaw_deg = Fusion_App_NormalizeYawDeg(current_yaw_deg);
  if (s_prev_yaw_valid == 0U)
  {
    s_prev_yaw_deg = current_yaw_deg;
    s_prev_yaw_valid = 1U;
    return current_yaw_deg;
  }

  yaw_delta_deg = Fusion_App_NormalizeYawDeg(current_yaw_deg - s_prev_yaw_deg);
  yaw_mid_deg = Fusion_App_NormalizeYawDeg(s_prev_yaw_deg + 0.5f * yaw_delta_deg);
  s_prev_yaw_deg = current_yaw_deg;
  return yaw_mid_deg;
}
static void Fusion_App_ResetSlipDetector(void)
{
  s_slip_x_latched = 0U;
  s_slip_y_latched = 0U;
  s_slip_x_confirm_cnt = 0U;
  s_slip_y_confirm_cnt = 0U;
  s_slip_x_release_cnt = 0U;
  s_slip_y_release_cnt = 0U;
  s_slip_enc_vx_lpf_mms = 0.0f;
  s_slip_enc_vy_lpf_mms = 0.0f;
  s_slip_imu_vx_lpf_mms = 0.0f;
  s_slip_imu_vy_lpf_mms = 0.0f;
  s_slip_enc_vx_base_mms = 0.0f;
  s_slip_enc_vy_base_mms = 0.0f;
  s_slip_imu_vx_base_mms = 0.0f;
  s_slip_imu_vy_base_mms = 0.0f;
}

void Fusion_App_Init(void)
{
  if (fusionStateMutex == NULL)
  {
    fusionStateMutex = xSemaphoreCreateMutex();
  }

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreTake(fusionStateMutex, portMAX_DELAY);
  }

  (void)memset((void *)&fusionState, 0, sizeof(fusionState));
  s_fused_pos_x_mm = 0.0f;
  s_fused_pos_y_mm = 0.0f;
  Fusion_App_ResetSlipDetector();
  s_prev_yaw_deg = 0.0f;
  s_prev_yaw_valid = 0U;

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreGive(fusionStateMutex);
  }
}

void Fusion_App_TaskStep(void)
{
  encode_app_state_t enc_state;
  lidar_app_state_t lidar_state;
  imu_app_state_t imu_state;
  float fused_dx_mm;
  float fused_dy_mm;
  float fused_dx_world_mm;
  float fused_dy_world_mm;
  float yaw_mid_deg;
  float yaw_mid_rad;
  float cos_yaw;
  float sin_yaw;
  float enc_vel_world_x_mms;
  float enc_vel_world_y_mms;
  float ground_raw_mm;
  float ground_filtered_mm;
  float enc_vel_cmp_x_mms;
  float enc_vel_cmp_y_mms;
  float imu_vel_cmp_x_mms;
  float imu_vel_cmp_y_mms;
  float vel_diff_x_mms;
  float vel_diff_y_mms;
  float vel_gap_x_mms;
  float vel_gap_y_mms;
  float vel_ratio_x;
  float vel_ratio_y;
  float enc_vel_hp_x_mms;
  float enc_vel_hp_y_mms;
  float imu_vel_hp_x_mms;
  float imu_vel_hp_y_mms;
  float slip_score_x;
  float slip_score_y;
  float slip_score;
  float encoder_weight;
  uint8_t tof_hold_active;
  uint8_t clamp_x_active;
  uint8_t clamp_y_active;
  uint8_t slip_x_suspect;
  uint8_t slip_y_suspect;
  uint8_t slip_x_active;
  uint8_t slip_y_active;
  uint8_t slip_x_release_ready;
  uint8_t slip_y_release_ready;
  uint8_t slip_flag;

#if (APP_FUSION_ENCODER_WINDOW_ONLY_ENABLE != 0U)
  /* Encoder window mode: IMU/slip/ToF never scale or clamp planar displacement. */
  Encode_App_GetState(&enc_state);
  IMU_App_GetState(&imu_state);
  Lidar_App_GetState(&lidar_state);

  fused_dx_mm = enc_state.delta_body_x_mm;
  fused_dy_mm = enc_state.delta_body_y_mm;
  yaw_mid_deg = Fusion_App_GetYawMidDeg(imu_state.yaw_deg);
  yaw_mid_rad = yaw_mid_deg * 0.0174532925199433f;
  cos_yaw = cosf(yaw_mid_rad);
  sin_yaw = sinf(yaw_mid_rad);
  fused_dx_world_mm = (cos_yaw * fused_dx_mm) - (sin_yaw * fused_dy_mm);
  fused_dy_world_mm = (sin_yaw * fused_dx_mm) + (cos_yaw * fused_dy_mm);
  enc_vel_world_x_mms = (fused_dx_world_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  enc_vel_world_y_mms = (fused_dy_world_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  s_fused_pos_x_mm += fused_dx_world_mm;
  s_fused_pos_y_mm += fused_dy_world_mm;

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreTake(fusionStateMutex, portMAX_DELAY);
  }

  /* Yaw rotates the window-filtered body displacement into the world frame. */
  fusionState.yaw_deg = imu_state.yaw_deg;
  fusionState.pitch_deg = imu_state.pitch_deg;
  fusionState.roll_deg = imu_state.roll_deg;
  fusionState.accel_world_x_mps2 = 0.0f;
  fusionState.accel_world_y_mps2 = 0.0f;
  fusionState.accel_world_z_mps2 = 0.0f;
  fusionState.ground_distance_raw_mm = (float)lidar_state.raw_distance_mm;
  fusionState.ground_distance_mm = lidar_state.filtered_distance_mm;
  fusionState.ground_valid = lidar_state.valid;
  fusionState.ground_height_fused_mm = lidar_state.filtered_distance_mm;
  fusionState.vertical_vel_mms = 0.0f;
  fusionState.delta_height_mm = 0.0f;
  fusionState.terrain_scale = 1.0f;
  fusionState.delta_body_x_comp_mm = fused_dx_mm;
  fusionState.delta_body_y_comp_mm = fused_dy_mm;
  fusionState.vel_world_x_enc_mms = enc_vel_world_x_mms;
  fusionState.vel_world_y_enc_mms = enc_vel_world_y_mms;
  fusionState.vel_world_x_imu_mms = 0.0f;
  fusionState.vel_world_y_imu_mms = 0.0f;
  fusionState.vel_world_x_fused_mms = enc_vel_world_x_mms;
  fusionState.vel_world_y_fused_mms = enc_vel_world_y_mms;
  fusionState.vel_body_x_mms = enc_state.vel_body_x_mms;
  fusionState.vel_body_y_mms = enc_state.vel_body_y_mms;
  fusionState.pos_world_x_mm = s_fused_pos_x_mm;
  fusionState.pos_world_y_mm = s_fused_pos_y_mm;
  fusionState.vel_residual_mms = 0.0f;
  fusionState.acc_residual_mms2 = 0.0f;
  fusionState.slip_score = 0.0f;
  fusionState.encoder_weight = 1.0f;
  fusionState.slip_flag = 0U;
  fusionState.slip_x_active = 0U;
  fusionState.slip_y_active = 0U;
  fusionState.motion_state = (enc_state.static_lock_active != 0U) ?
                               IMU_APP_MOTION_STATIONARY : IMU_APP_MOTION_MOVING;
  fusionState.update_tick = (uint32_t)xTaskGetTickCount();

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreGive(fusionStateMutex);
  }
  return;
#endif

  Encode_App_GetState(&enc_state);
  Lidar_App_GetState(&lidar_state);
  IMU_App_GetState(&imu_state);
  yaw_mid_deg = Fusion_App_GetYawMidDeg(imu_state.yaw_deg);
  yaw_mid_rad = yaw_mid_deg * 0.0174532925199433f;
  cos_yaw = cosf(yaw_mid_rad);
  sin_yaw = sinf(yaw_mid_rad);

  tof_hold_active = ((lidar_state.hold_update_active != 0U) ||
                     ((lidar_state.valid != 0U) &&
                      (lidar_state.max_hold_height_mm != 0U) &&
                      (lidar_state.filtered_distance_mm > (float)lidar_state.max_hold_height_mm))) ? 1U : 0U;

  s_slip_enc_vx_lpf_mms = Fusion_App_LpfUpdate(s_slip_enc_vx_lpf_mms,
                                               enc_state.slip_vel_body_x_mms,
                                               FUSION_APP_SLIP_ENC_LPF_ALPHA);
  s_slip_enc_vy_lpf_mms = Fusion_App_LpfUpdate(s_slip_enc_vy_lpf_mms,
                                               enc_state.slip_vel_body_y_mms,
                                               FUSION_APP_SLIP_ENC_LPF_ALPHA);
  s_slip_imu_vx_lpf_mms = Fusion_App_LpfUpdate(s_slip_imu_vx_lpf_mms,
                                               imu_state.imu_vel_body_x_mms * FUSION_APP_IMU_VEL_COMPARE_SCALE_X,
                                               FUSION_APP_SLIP_IMU_LPF_ALPHA);
  s_slip_imu_vy_lpf_mms = Fusion_App_LpfUpdate(s_slip_imu_vy_lpf_mms,
                                               imu_state.imu_vel_body_y_mms * FUSION_APP_IMU_VEL_COMPARE_SCALE_Y,
                                               FUSION_APP_SLIP_IMU_LPF_ALPHA);

  enc_vel_cmp_x_mms = s_slip_enc_vx_lpf_mms;
  enc_vel_cmp_y_mms = s_slip_enc_vy_lpf_mms;
  imu_vel_cmp_x_mms = s_slip_imu_vx_lpf_mms;
  imu_vel_cmp_y_mms = s_slip_imu_vy_lpf_mms;

  s_slip_enc_vx_base_mms = Fusion_App_LpfUpdate(s_slip_enc_vx_base_mms,
                                                enc_vel_cmp_x_mms,
                                                FUSION_APP_SLIP_BASELINE_LPF_ALPHA);
  s_slip_enc_vy_base_mms = Fusion_App_LpfUpdate(s_slip_enc_vy_base_mms,
                                                enc_vel_cmp_y_mms,
                                                FUSION_APP_SLIP_BASELINE_LPF_ALPHA);
  s_slip_imu_vx_base_mms = Fusion_App_LpfUpdate(s_slip_imu_vx_base_mms,
                                                imu_vel_cmp_x_mms,
                                                FUSION_APP_SLIP_BASELINE_LPF_ALPHA);
  s_slip_imu_vy_base_mms = Fusion_App_LpfUpdate(s_slip_imu_vy_base_mms,
                                                imu_vel_cmp_y_mms,
                                                FUSION_APP_SLIP_BASELINE_LPF_ALPHA);

  enc_vel_hp_x_mms = enc_vel_cmp_x_mms - s_slip_enc_vx_base_mms;
  enc_vel_hp_y_mms = enc_vel_cmp_y_mms - s_slip_enc_vy_base_mms;
  imu_vel_hp_x_mms = imu_vel_cmp_x_mms - s_slip_imu_vx_base_mms;
  imu_vel_hp_y_mms = imu_vel_cmp_y_mms - s_slip_imu_vy_base_mms;

  vel_diff_x_mms = Fusion_App_AbsF(enc_vel_hp_x_mms - imu_vel_hp_x_mms);
  vel_diff_y_mms = Fusion_App_AbsF(enc_vel_hp_y_mms - imu_vel_hp_y_mms);
  vel_gap_x_mms = Fusion_App_AbsF(enc_vel_hp_x_mms) - Fusion_App_AbsF(imu_vel_hp_x_mms);
  vel_gap_y_mms = Fusion_App_AbsF(enc_vel_hp_y_mms) - Fusion_App_AbsF(imu_vel_hp_y_mms);
  vel_ratio_x = Fusion_App_ClampNonNegative(vel_gap_x_mms) / (Fusion_App_AbsF(enc_vel_hp_x_mms) + FUSION_APP_IMU_VEL_RATIO_EPS_MMS);
  vel_ratio_y = Fusion_App_ClampNonNegative(vel_gap_y_mms) / (Fusion_App_AbsF(enc_vel_hp_y_mms) + FUSION_APP_IMU_VEL_RATIO_EPS_MMS);
  slip_score_x = Fusion_App_ClampF(Fusion_App_ClampNonNegative(vel_gap_x_mms) / FUSION_APP_SLIP_SCORE_FULL_SCALE_MMS,
                                   0.0f,
                                   1.0f);
  slip_score_y = Fusion_App_ClampF(Fusion_App_ClampNonNegative(vel_gap_y_mms) / FUSION_APP_SLIP_SCORE_FULL_SCALE_MMS,
                                   0.0f,
                                   1.0f);
  slip_score = (slip_score_x >= slip_score_y) ? slip_score_x : slip_score_y;

  slip_x_suspect = 0U;
  slip_y_suspect = 0U;
  slip_x_release_ready = 0U;
  slip_y_release_ready = 0U;

  if (imu_state.data_valid != 0U)
  {
    if ((Fusion_App_AbsF(enc_vel_hp_x_mms) >= APP_FUSION_IMU_SLIP_MIN_VEL_X_MMS) &&
        (vel_gap_x_mms >= FUSION_APP_IMU_VEL_DIFF_X_MMS) &&
        (vel_ratio_x >= FUSION_APP_IMU_VEL_RATIO_X))
    {
      slip_x_suspect = 1U;
    }

    if ((Fusion_App_AbsF(enc_vel_hp_y_mms) >= APP_FUSION_IMU_SLIP_MIN_VEL_Y_MMS) &&
        (vel_gap_y_mms >= FUSION_APP_IMU_VEL_DIFF_Y_MMS) &&
        (vel_ratio_y >= FUSION_APP_IMU_VEL_RATIO_Y))
    {
      slip_y_suspect = 1U;
    }

    if ((Fusion_App_AbsF(enc_vel_cmp_x_mms) < FUSION_APP_IMU_STATIC_ENC_X_MMS) &&
        (Fusion_App_AbsF(imu_vel_cmp_x_mms) < FUSION_APP_IMU_STATIC_VEL_X_MMS))
    {
      slip_x_release_ready = 1U;
    }

    if ((Fusion_App_AbsF(enc_vel_cmp_y_mms) < FUSION_APP_IMU_STATIC_ENC_Y_MMS) &&
        (Fusion_App_AbsF(imu_vel_cmp_y_mms) < FUSION_APP_IMU_STATIC_VEL_Y_MMS))
    {
      slip_y_release_ready = 1U;
    }
  }

  if (slip_x_suspect != 0U)
  {
    if (s_slip_x_confirm_cnt < FUSION_APP_IMU_SLIP_CONFIRM_X_CNT)
    {
      s_slip_x_confirm_cnt++;
    }
    s_slip_x_release_cnt = 0U;
    if (s_slip_x_confirm_cnt >= FUSION_APP_IMU_SLIP_CONFIRM_X_CNT)
    {
      s_slip_x_latched = 1U;
    }
  }
  else
  {
    s_slip_x_confirm_cnt = 0U;
    if (s_slip_x_latched != 0U)
    {
      if (slip_x_release_ready != 0U)
      {
        if (s_slip_x_release_cnt < FUSION_APP_IMU_SLIP_RELEASE_X_CNT)
        {
          s_slip_x_release_cnt++;
        }
        if (s_slip_x_release_cnt >= FUSION_APP_IMU_SLIP_RELEASE_X_CNT)
        {
          s_slip_x_latched = 0U;
          s_slip_x_release_cnt = 0U;
        }
      }
      else
      {
        s_slip_x_release_cnt = 0U;
      }
    }
  }

  if (slip_y_suspect != 0U)
  {
    if (s_slip_y_confirm_cnt < FUSION_APP_IMU_SLIP_CONFIRM_CNT)
    {
      s_slip_y_confirm_cnt++;
    }
    s_slip_y_release_cnt = 0U;
    if (s_slip_y_confirm_cnt >= FUSION_APP_IMU_SLIP_CONFIRM_CNT)
    {
      s_slip_y_latched = 1U;
    }
  }
  else
  {
    s_slip_y_confirm_cnt = 0U;
    if (s_slip_y_latched != 0U)
    {
      if (slip_y_release_ready != 0U)
      {
        if (s_slip_y_release_cnt < FUSION_APP_IMU_SLIP_RELEASE_CNT)
        {
          s_slip_y_release_cnt++;
        }
        if (s_slip_y_release_cnt >= FUSION_APP_IMU_SLIP_RELEASE_CNT)
        {
          s_slip_y_latched = 0U;
          s_slip_y_release_cnt = 0U;
        }
      }
      else
      {
        s_slip_y_release_cnt = 0U;
      }
    }
  }

  slip_x_active = s_slip_x_latched;
  slip_y_active = s_slip_y_latched;

  slip_flag = (uint8_t)((enc_state.slip_flag != 0U) ||
                        (imu_state.slip_flag != 0U) ||
                        (imu_state.motion_state == IMU_APP_MOTION_SLIP) ||
                        (slip_x_active != 0U) ||
                        (slip_y_active != 0U));

  encoder_weight = FUSION_APP_ENCODER_WEIGHT_NORMAL;
  if (slip_flag != 0U)
  {
    encoder_weight = FUSION_APP_ENCODER_WEIGHT_SLIP;
  }
  if (tof_hold_active != 0U)
  {
    encoder_weight = 0.0f;
  }

  clamp_x_active = (uint8_t)((tof_hold_active != 0U) ||
                             (slip_x_active != 0U));
  clamp_y_active = (uint8_t)((tof_hold_active != 0U) ||
                             (slip_y_active != 0U));

  fused_dx_mm = enc_state.delta_body_x_mm * encoder_weight;
  fused_dy_mm = enc_state.delta_body_y_mm * encoder_weight;

  if (clamp_x_active != 0U)
  {
    fused_dx_mm = 0.0f;
  }
  if (clamp_y_active != 0U)
  {
    fused_dy_mm = 0.0f;
  }

  fused_dx_world_mm = (cos_yaw * fused_dx_mm) - (sin_yaw * fused_dy_mm);
  fused_dy_world_mm = (sin_yaw * fused_dx_mm) + (cos_yaw * fused_dy_mm);
  enc_vel_world_x_mms = (cos_yaw * enc_vel_cmp_x_mms) - (sin_yaw * enc_vel_cmp_y_mms);
  enc_vel_world_y_mms = (sin_yaw * enc_vel_cmp_x_mms) + (cos_yaw * enc_vel_cmp_y_mms);
  s_fused_pos_x_mm += fused_dx_world_mm;
  s_fused_pos_y_mm += fused_dy_world_mm;

  ground_raw_mm = Fusion_App_ClampNonNegative((float)lidar_state.raw_distance_mm - FUSION_APP_HEIGHT_OFFSET_MM);
  ground_filtered_mm = Fusion_App_ClampNonNegative(lidar_state.filtered_distance_mm - FUSION_APP_HEIGHT_OFFSET_MM);

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreTake(fusionStateMutex, portMAX_DELAY);
  }

  fusionState.yaw_deg = imu_state.yaw_deg;
  fusionState.pitch_deg = imu_state.pitch_deg;
  fusionState.roll_deg = imu_state.roll_deg;
  fusionState.accel_world_x_mps2 = imu_state.accel_x_mps2;
  fusionState.accel_world_y_mps2 = imu_state.accel_y_mps2;
  fusionState.accel_world_z_mps2 = imu_state.accel_z_mps2;
  fusionState.ground_distance_raw_mm = ground_raw_mm;
  fusionState.ground_distance_mm = ground_filtered_mm;
  fusionState.ground_valid = lidar_state.valid;
  fusionState.ground_height_fused_mm = ground_filtered_mm;
  fusionState.vertical_vel_mms = 0.0f;
  fusionState.delta_height_mm = 0.0f;
  fusionState.terrain_scale = 1.0f;
  fusionState.delta_body_x_comp_mm = fused_dx_mm;
  fusionState.delta_body_y_comp_mm = fused_dy_mm;
  fusionState.vel_world_x_enc_mms = enc_vel_world_x_mms;
  fusionState.vel_world_y_enc_mms = enc_vel_world_y_mms;
  fusionState.vel_world_x_imu_mms = (cos_yaw * imu_vel_cmp_x_mms) - (sin_yaw * imu_vel_cmp_y_mms);
  fusionState.vel_world_y_imu_mms = (sin_yaw * imu_vel_cmp_x_mms) + (cos_yaw * imu_vel_cmp_y_mms);
  fusionState.vel_world_x_fused_mms = (fused_dx_world_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  fusionState.vel_world_y_fused_mms = (fused_dy_world_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  fusionState.vel_body_x_mms = (fused_dx_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  fusionState.vel_body_y_mms = (fused_dy_mm * 1000.0f) / (float)FUSION_APP_TASK_PERIOD_MS;
  fusionState.pos_world_x_mm = s_fused_pos_x_mm;
  fusionState.pos_world_y_mm = s_fused_pos_y_mm;
  fusionState.vel_residual_mms = (vel_diff_x_mms >= vel_diff_y_mms) ? vel_diff_x_mms : vel_diff_y_mms;
  fusionState.acc_residual_mms2 = 0.0f;
  fusionState.slip_score = slip_score;
  fusionState.encoder_weight = encoder_weight;
  fusionState.slip_flag = slip_flag;
  fusionState.slip_x_active = slip_x_active;
  fusionState.slip_y_active = slip_y_active;
  fusionState.motion_state = IMU_APP_MOTION_STATIONARY;
  if (slip_flag != 0U)
  {
    fusionState.motion_state = IMU_APP_MOTION_SLIP;
  }
  else if ((tof_hold_active == 0U) &&
           ((Fusion_App_AbsF(fusionState.vel_body_x_mms) >= FUSION_APP_MOVE_SPEED_TH_MMS) ||
            (Fusion_App_AbsF(fusionState.vel_body_y_mms) >= FUSION_APP_MOVE_SPEED_TH_MMS)))
  {
    fusionState.motion_state = IMU_APP_MOTION_MOVING;
  }
  fusionState.update_tick = ((uint32_t)xTaskGetTickCount());

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreGive(fusionStateMutex);
  }
}

void Fusion_App_ResetPosition(void)
{
  Encode_App_ResetPosition();

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreTake(fusionStateMutex, portMAX_DELAY);
  }

  s_fused_pos_x_mm = 0.0f;
  s_fused_pos_y_mm = 0.0f;
  Fusion_App_ResetSlipDetector();
  s_prev_yaw_deg = 0.0f;
  s_prev_yaw_valid = 0U;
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
  fusionState.delta_body_x_comp_mm = 0.0f;
  fusionState.delta_body_y_comp_mm = 0.0f;
  fusionState.vel_residual_mms = 0.0f;
  fusionState.slip_score = 0.0f;
  fusionState.encoder_weight = FUSION_APP_ENCODER_WEIGHT_NORMAL;
  fusionState.slip_flag = 0U;
  fusionState.slip_x_active = 0U;
  fusionState.slip_y_active = 0U;
  fusionState.motion_state = IMU_APP_MOTION_STATIONARY;
  fusionState.update_tick = ((uint32_t)xTaskGetTickCount());

  if (fusionStateMutex != NULL)
  {
    (void)xSemaphoreGive(fusionStateMutex);
  }
}

void Fusion_App_GetState(fusion_app_state_t *out_state)
{
  BaseType_t lock_taken = pdFALSE;

  if (out_state == NULL)
  {
    return;
  }

  if (fusionStateMutex != NULL)
  {
    /* The producer updates the structure field by field.  Only copy a
     * complete snapshot while holding the producer's mutex. */
    lock_taken = xSemaphoreTake(fusionStateMutex, portMAX_DELAY);
  }

  if ((fusionStateMutex == NULL) || (lock_taken == pdTRUE))
  {
    out_state->yaw_deg = fusionState.yaw_deg;
    out_state->pitch_deg = fusionState.pitch_deg;
    out_state->roll_deg = fusionState.roll_deg;
    out_state->accel_world_x_mps2 = fusionState.accel_world_x_mps2;
    out_state->accel_world_y_mps2 = fusionState.accel_world_y_mps2;
    out_state->accel_world_z_mps2 = fusionState.accel_world_z_mps2;
    out_state->ground_distance_raw_mm = fusionState.ground_distance_raw_mm;
    out_state->ground_distance_mm = fusionState.ground_distance_mm;
    out_state->ground_valid = fusionState.ground_valid;
    out_state->ground_height_fused_mm = fusionState.ground_height_fused_mm;
    out_state->vertical_vel_mms = fusionState.vertical_vel_mms;
    out_state->delta_height_mm = fusionState.delta_height_mm;
    out_state->terrain_scale = fusionState.terrain_scale;
    out_state->delta_body_x_comp_mm = fusionState.delta_body_x_comp_mm;
    out_state->delta_body_y_comp_mm = fusionState.delta_body_y_comp_mm;
    out_state->vel_world_x_enc_mms = fusionState.vel_world_x_enc_mms;
    out_state->vel_world_y_enc_mms = fusionState.vel_world_y_enc_mms;
    out_state->vel_world_x_imu_mms = fusionState.vel_world_x_imu_mms;
    out_state->vel_world_y_imu_mms = fusionState.vel_world_y_imu_mms;
    out_state->vel_world_x_fused_mms = fusionState.vel_world_x_fused_mms;
    out_state->vel_world_y_fused_mms = fusionState.vel_world_y_fused_mms;
    out_state->vel_body_x_mms = fusionState.vel_body_x_mms;
    out_state->vel_body_y_mms = fusionState.vel_body_y_mms;
    out_state->pos_world_x_mm = fusionState.pos_world_x_mm;
    out_state->pos_world_y_mm = fusionState.pos_world_y_mm;
    out_state->vel_residual_mms = fusionState.vel_residual_mms;
    out_state->acc_residual_mms2 = fusionState.acc_residual_mms2;
    out_state->slip_score = fusionState.slip_score;
    out_state->encoder_weight = fusionState.encoder_weight;
    out_state->slip_flag = fusionState.slip_flag;
    out_state->slip_x_active = fusionState.slip_x_active;
    out_state->slip_y_active = fusionState.slip_y_active;
    out_state->motion_state = fusionState.motion_state;
    out_state->update_tick = fusionState.update_tick;
  }

  if ((fusionStateMutex != NULL) && (lock_taken == pdTRUE))
  {
    (void)xSemaphoreGive(fusionStateMutex);
  }
}

void Fusion_App_Task(void *argument)
{
  TickType_t last_wake_tick;
  TickType_t period_tick;

  (void)argument;
  g_fusion_task_entry_count++;
  Fusion_App_Init();

  period_tick = pdMS_TO_TICKS(FUSION_APP_TASK_PERIOD_MS);
  if (period_tick == 0U)
  {
    period_tick = 1U;
  }
  last_wake_tick = xTaskGetTickCount();

  for (;;)
  {
    g_fusion_task_loop_count++;
    Fusion_App_TaskStep();
    if (xTaskDelayUntil(&last_wake_tick, period_tick) == pdFALSE)
    {
      last_wake_tick = xTaskGetTickCount();
      vTaskDelay(1U);
    }
  }
}
