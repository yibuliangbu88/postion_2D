/**
 * @file encode_app.h
 * @brief 双磁编码器里程计应用层接口。
 *
 * 本模块负责完成以下工作：
 * 1. 读取两路磁编码器的累计角度变化；
 * 2. 结合轮半径和安装夹角换算出机体系位移；
 * 3. 进一步积分得到机体系/世界系位置与速度；
 * 4. 给融合层提供编码器侧的位移、速度和打滑判据。
 */
#ifndef ENCODE_APP_H
#define ENCODE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"

/* 编码器任务周期固定为 2ms，对应 500Hz。 */
#define ENCODE_APP_TASK_PERIOD_MS       (2U)

/*
 * 默认轮系几何参数。
 * 这些宏用于上电初始值，后续也可以在运行时通过接口重新标定。
 */
#define ENCODE_APP_WHEEL_DIAMETER_MM    (70.0f)
#define ENCODE_APP_WHEEL_RADIUS_ID1_MM  (35.0f)
#define ENCODE_APP_WHEEL_RADIUS_ID2_MM  (35.0f)
#define ENCODE_APP_WHEEL_ANGLE_DEG      (90.0f)
#define ENCODE_APP_WHEEL_ANGLE_MIN_DEG  (60.0f)
#define ENCODE_APP_WHEEL_ANGLE_MAX_DEG  (120.0f)

/* AS5048 单圈分辨率为 14bit，即 16384 计数。 */
#define ENCODE_APP_COUNTS_PER_REV       (16384.0f)

/**
 * @brief 编码器应用层输出的状态快照。
 */
typedef struct
{
  /* 两路编码器在当前周期内的原始计数增量。 */
  int32_t raw_delta_cnt_id1;
  int32_t raw_delta_cnt_id2;

  /* 两路测量轮沿各自切向方向的位移增量，单位 mm。 */
  float delta_id1_mm;
  float delta_id2_mm;

  /* 换算后的机体系 X/Y 位移增量，单位 mm。 */
  float delta_body_x_mm;
  float delta_body_y_mm;

  /* 在机体系下积分得到的位置，单位 mm。 */
  float pos_body_x_mm;
  float pos_body_y_mm;

  /* 旋转到世界坐标系后积分得到的位置，单位 mm。 */
  float pos_world_x_mm;
  float pos_world_y_mm;

  /* 机体系速度，单位 mm/s。 */
  float vel_body_x_mms;
  float vel_body_y_mms;

  /* 机体系加速度，单位 mm/s^2。 */
  float acc_body_x_mms2;
  float acc_body_y_mms2;

  /* 1 表示当前怀疑存在打滑，0 表示正常。 */
  uint8_t slip_flag;

  /* 1 表示当前已经进入静止锁定，0 表示未锁定。 */
  uint8_t static_lock_active;

  /* 连续静止样本计数，方便调试静止锁定是否生效。 */
  uint32_t static_lock_count;

  /* 静止锁定后的释放计数，方便判断是否被异常毛刺打掉锁定。 */
  uint32_t static_unlock_count;
} encode_app_state_t;

/* 初始化编码器应用层运行时状态。 */
void Encode_App_Init(void);

/* 执行一次编码器周期更新。 */
void Encode_App_TaskStep(void);

/* 读取一份最新的编码器状态快照。 */
void Encode_App_GetState(encode_app_state_t *out_state);

/* 设置运行时几何参数标定值。 */
void Encode_App_SetGeometry(float radius_id1_mm, float radius_id2_mm, float wheel_angle_deg);

/* 读取当前运行时几何参数。 */
void Encode_App_GetGeometry(float *radius_id1_mm, float *radius_id2_mm, float *wheel_angle_deg);

#ifdef __cplusplus
}
#endif

#endif /* ENCODE_APP_H */
