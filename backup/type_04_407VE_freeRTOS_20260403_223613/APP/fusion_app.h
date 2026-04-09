/**
 * @file fusion_app.h
 * @brief �ഫ�����ںϽӿڶ��塣
 *
 * ��ģ�鸺��ѣ�
 * 1. IMU ����̬�������ϵ���ٶ�
 * 2. ˫�ű������Ļ���ϵλ��/�ٶ�
 * 3. ToF �Ļ��嵽�������
 * ͳһ�ںϵ�ͬһ����������ϵ�С�
 *
 * ������õĹ���Լ���ǣ�
 * - ��������ϵ W ���������ϵ I ��Ϊͬһ������ϵ��
 * - ���������ڻ���ϵ B ����λ�ƣ�����ת�� W ϵ��
 * - IMU �ȰѼ��ٶȴ� B ϵת�� W ϵ���ٲ��봫����в��⡣
 */
#ifndef FUSION_APP_H
#define FUSION_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "IMU_app.h"

/*
 * �ں��������ڹ̶�Ϊ 2ms��
 * �������ͬʱ��Ӧ 500Hz �ں�Ƶ�ʡ�
 */
#define FUSION_APP_TASK_PERIOD_MS            (2U)

/*
 * ��ƻ�����زο��߶ȣ���λ mm��
 * ���ֵ���ڵ��β����͸߶�ƫ���жϡ�
 */
#define FUSION_APP_REF_GROUND_MM             (120.0f)

/**
 * @brief �ںϽ��״̬���ա�
 *
 * ˵����
 * - �ýṹ��Ȱ������ն����������
 *   Ҳ�������Էǳ��ؼ����м�����
 * - ��������ʱ����Ҫ�����������ƶϡ���ǰ��������һ���������⡱��
 */
typedef struct
{
  /* ��ǰ����ǣ���λ�ȡ� */
  float yaw_deg;

  /* ��ǰ�����ǣ���λ�ȡ� */
  float pitch_deg;

  /* ��ǰ����ǣ���λ�ȡ� */
  float roll_deg;

  /* IMU �ӻ���ϵת��������/����ϵ��� X ����ٶȣ���λ m/s^2�� */
  float accel_world_x_mps2;

  /* IMU �ӻ���ϵת��������/����ϵ��� Y ����ٶȣ���λ m/s^2�� */
  float accel_world_y_mps2;

  /* IMU �ӻ���ϵת��������/����ϵ��� Z ����ٶȣ���λ m/s^2�� */
  float accel_world_z_mps2;

  /* ToF ԭʼ�˲����룬��λ mm�� */
  float ground_distance_raw_mm;

  /* ��ǲ�����Ĵ��������룬��λ mm�� */
  float ground_distance_mm;

  /* ������뵱ǰ�Ƿ���Ч�� */
  uint8_t ground_valid;

  /* ToF �� IMU_Z �ںϵõ�����Ե���߶ȣ���λ mm�� */
  float ground_height_fused_mm;

  /* �ںϵõ��Ĵ����ٶȣ���λ mm/s�� */
  float vertical_vel_mms;

  /* ���������ڵ��ںϸ߶���������λ mm�� */
  float delta_height_mm;

  /* ���ڵ����������̬ͶӰ�õ������յ��β���ϵ���� */
  float terrain_scale;

  /* ������Ļ���ϵ X ��λ����������λ mm�� */
  float delta_body_x_comp_mm;

  /* ������Ļ���ϵ Y ��λ����������λ mm�� */
  float delta_body_y_comp_mm;

  /* ����������������ϵ X ���ٶȣ���λ mm/s�� */
  float vel_world_x_enc_mms;

  /* ����������������ϵ Y ���ٶȣ���λ mm/s�� */
  float vel_world_y_enc_mms;

  /* IMU ���Դ����õ�������ϵ X ���ٶȣ���λ mm/s�� */
  float vel_world_x_imu_mms;

  /* IMU ���Դ����õ�������ϵ Y ���ٶȣ���λ mm/s�� */
  float vel_world_y_imu_mms;

  /* �ںϺ������ϵ X ���ٶȣ���λ mm/s�� */
  float vel_world_x_fused_mms;

  /* �ںϺ������ϵ Y ���ٶȣ���λ mm/s�� */
  float vel_world_y_fused_mms;

  /* �ںϺ�Ļ���ϵ X ���ٶȣ���λ mm/s�� */
  float vel_body_x_mms;

  /* �ںϺ�Ļ���ϵ Y ���ٶȣ���λ mm/s�� */
  float vel_body_y_mms;

  /* ��������ϵ X λ�ã���λ mm�� */
  float pos_world_x_mm;

  /* ��������ϵ Y λ�ã���λ mm�� */
  float pos_world_y_mm;

  /* ����������ϵ�ٶ��� IMU ����ϵ�ٶ�֮��Ĳв�ģ������λ mm/s�� */
  float vel_residual_mms;

  /* ����������ϵ���ٶ��� IMU ����ϵ���ٶ�֮��Ĳв�ģ������λ mm/s^2�� */
  float acc_residual_mms2;

  /* �ۺϴ����֣���Χ�������Ϊ 0.0 ~ 1.0�� */
  float slip_score;

  /* ��ǰ����ʹ�õı�����Ȩ�ء� */
  float encoder_weight;

  /* ��ǰ�Ƿ��ж�Ϊ�򻬡� */
  uint8_t slip_flag;

  /* ��ǰ�˶�״̬�� */
  imu_app_motion_state_t motion_state;

  /* ���һ�θ��¶�Ӧ�� RTOS tick�� */
  uint32_t update_tick;
} fusion_app_state_t;

/* ��ʼ���ں�ģ������ʱ״̬�� */
void Fusion_App_Init(void);

/* ִ��һ���ں����ڼ��㡣 */
void Fusion_App_TaskStep(void);

/* ���㵱ǰƽ��λ�������ƽ���ٶȻ���״̬�� */
void Fusion_App_ResetPosition(void);

/* ��ȡһ�������ں�״̬���ա� */
void Fusion_App_GetState(fusion_app_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* FUSION_APP_H */
