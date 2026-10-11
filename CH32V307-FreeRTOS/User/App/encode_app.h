/**
 * @file encode_app.h
 *
 * ??????
 * 1. ???? AS5048 ?????????
 */
#ifndef ENCODE_APP_H
#define ENCODE_APP_H
#ifdef __cplusplus
extern "C" {
#endif
#include "stdint.h"
#include "app_build_config.h"
/* ????????2ms ?? 500Hz? */
#define ENCODE_APP_TASK_PERIOD_MS            (1U)
/* ??????? */
#define ENCODE_APP_WHEEL_DIAMETER_MM    (APP_ENCODE_WHEEL_DIAMETER_MM)
#define ENCODE_APP_WHEEL_RADIUS_ID1_MM  (APP_ENCODE_WHEEL_RADIUS_ID1_MM)
#define ENCODE_APP_WHEEL_RADIUS_ID2_MM  (APP_ENCODE_WHEEL_RADIUS_ID2_MM)
#define ENCODE_APP_WHEEL_ANGLE_DEG      (APP_ENCODE_WHEEL_ANGLE_DEG)
#define ENCODE_APP_WHEEL_ANGLE_MIN_DEG  (60.0f)
#define ENCODE_APP_WHEEL_ANGLE_MAX_DEG  (120.0f)
/* AS5048 ?????14bit ? 16384 ??? */
#define ENCODE_APP_COUNTS_PER_REV       ((float)APP_MAG_ENCODER_CPR)
#define ENCODE_APP_CAL_STATE_IDLE        (0U)
#define ENCODE_APP_CAL_STATE_RUNNING     (1U)
#define ENCODE_APP_CAL_STATE_DONE        (2U)
#define ENCODE_APP_CAL_STATE_FAILED      (3U)
#define ENCODE_APP_CAL_FAIL_NONE         (0U)
#define ENCODE_APP_CAL_FAIL_NO_SENSOR    (1U)
#define ENCODE_APP_CAL_FAIL_TIMEOUT      (2U)
/**
 * @brief ???????????
 */
typedef struct
{
  int32_t raw_delta_cnt_id1;
  int32_t raw_delta_cnt_id2;
  float delta_id1_mm;
  float delta_id2_mm;
  /* ??? X/Y ????? mm? */
  float delta_body_x_mm;
  float delta_body_y_mm;
  /* ?????????? mm? */
  float pos_body_x_mm;
  float pos_body_y_mm;
  /* ?????????? mm? */
  float pos_world_x_mm;
  float pos_world_y_mm;
  /* 两路编码器各自的累计位移，未经过正交变换和航向旋转。 */
  float raw_pos_id1_mm;
  float raw_pos_id2_mm;
  /* ???????? mm/s? */
  float vel_body_x_mms;
  float vel_body_y_mms;
  /* ????????? mm/s^2? */
  float acc_body_x_mms2;
  float acc_body_y_mms2;
  /* ????????????????????????? mm? */
  float slip_delta_body_x_mm;
  float slip_delta_body_y_mm;
  /* ?????????????????????? mm/s? */
  float slip_vel_body_x_mms;
  float slip_vel_body_y_mms;
  /* Encoder measurement velocity before deadband, for telemetry. */
  float telemetry_vel_body_x_mms;
  float telemetry_vel_body_y_mms;
  float telemetry_acc_body_x_mms2;
  float telemetry_acc_body_y_mms2;
  /* ????????????????????? mm/s^2? */
  float slip_acc_body_x_mms2;
  float slip_acc_body_y_mms2;
  /* ???????1 ???????? */
  uint8_t slip_flag;
  /* ???????1 ??????????? */
  uint8_t static_lock_active;
  /* ????????? */
  uint32_t static_lock_count;
  /* ????????? */
  uint32_t static_unlock_count;
} encode_app_state_t;

typedef struct
{
  uint8_t active;
  uint8_t use_enable;
  uint8_t state;
  uint8_t fail_reason;
  uint8_t valid_mask;
  uint8_t pending_mask;
  uint8_t done_mask;
  uint8_t reserved0;
  uint32_t start_tick;
  uint32_t sample_count_id1;
  uint32_t sample_count_id2;
  uint32_t covered_bins_id1;
  uint32_t covered_bins_id2;
  uint32_t accumulated_count_id1;
  uint32_t accumulated_count_id2;
  int16_t sin_corr_cnt_id1;
  int16_t cos_corr_cnt_id1;
  int16_t sin_corr_cnt_id2;
  int16_t cos_corr_cnt_id2;
} encode_app_calib_state_t;

/* ?????????? */
void Encode_App_Init(void);
/* ???????? */
void Encode_App_TaskStep(void);
/* FreeRTOS ?????? */
void Encode_App_Task(void *argument);
/* ?????????? */
void Encode_App_GetState(encode_app_state_t *out_state);
/* ???? X/Y ??? */
void Encode_App_ResetPosition(void);
/* ?????????? */
void Encode_App_SetGeometry(float radius_id1_mm, float radius_id2_mm, float wheel_angle_deg);
void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg);
/* 杩愯鏃惰缃煭绐楅潤姝㈠垽瀹氬弬鏁般€?*/
/* 璇诲彇褰撳墠鐭獥闈欐鍒ゅ畾鍙傛暟銆?*/
uint8_t Encode_App_StartCalibration(void);
void Encode_App_ClearCalibration(void);
void Encode_App_GetCalibrationState(encode_app_calib_state_t *out_state);
void Encode_App_SetCalibrationUseEnable(uint8_t enable);
uint8_t Encode_App_GetCalibrationUseEnable(void);
void Encode_App_SetCalibrationCoeffs(uint8_t valid_mask,
                                     int16_t sin_corr_cnt_id1,
                                     int16_t cos_corr_cnt_id1,
                                     int16_t sin_corr_cnt_id2,
                                     int16_t cos_corr_cnt_id2);
void Encode_App_GetCalibrationCoeffs(uint8_t *valid_mask,
                                     int16_t *sin_corr_cnt_id1,
                                     int16_t *cos_corr_cnt_id1,
                                     int16_t *sin_corr_cnt_id2,
                                     int16_t *cos_corr_cnt_id2);
#ifdef __cplusplus
}
#endif
#endif /* ENCODE_APP_H */



