/**
 * @file IMU_app.h
 * @brief IMU application interfaces and fused-state definition.
 * @brief IMU应用层接口与融合状态定义。
 */
#ifndef IMU_APP_H
#define IMU_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32f4xx_hal.h"

/* IMU task period in milliseconds.
 * IMU任务周期，单位毫秒。
 * Value 2 means 500Hz update rate.
 * 取值2表示500Hz更新频率。 */
#define IMU_APP_TASK_PERIOD_MS           (2U)

/* Motion state classification enum.
 * 运动状态分类枚举。 */
typedef enum
{
  /* Body is considered stationary.
     机体判定为静止。 */
  IMU_APP_MOTION_STATIONARY = 0U,

  /* Body is moving but no slip is currently detected.
     机体在运动且当前未检测到打滑。 */
  IMU_APP_MOTION_MOVING     = 1U,

  /* Slip behavior is detected.
     检测到打滑行为。 */
  IMU_APP_MOTION_SLIP       = 2U
} imu_app_motion_state_t;

/* IMU fusion output snapshot.
 * IMU融合输出快照。 */
typedef struct
{
  /* Euler angles from IMU in degree.
     IMU欧拉角，单位度。 */
  float yaw_deg;
  float pitch_deg;
  float roll_deg;

  /* Raw acceleration from IMU in m/s^2.
     IMU原始加速度，单位m/s^2。 */
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;

  /* Fused body-frame velocity in mm/s.
     融合后的机体系速度，单位mm/s。 */
  float fused_vel_body_x_mms;
  float fused_vel_body_y_mms;

  /* Integrated world-frame position in mm.
     积分得到的世界系位置，单位mm。 */
  float fused_pos_world_x_mm;
  float fused_pos_world_y_mm;

  /* Slip flag from IMU/encoder consistency logic.
     来自IMU/编码器一致性逻辑的打滑标志。 */
  uint8_t slip_flag;

  /* Motion-state classification result.
     运动状态分类结果。 */
  imu_app_motion_state_t motion_state;
} imu_app_state_t;

/* IMU temperature-control target range in 0.01 degC (cdeg).
 * IMU温控目标范围，单位0.01摄氏度（cdeg）。 */
#define IMU_APP_TEMP_CTRL_MIN_CDEG        (0U)
#define IMU_APP_TEMP_CTRL_MAX_CDEG        (6000U)
#define IMU_APP_TEMP_CTRL_DEFAULT_CDEG    (3500U)

/* Initialize IMU app runtime context.
 * 初始化IMU应用运行时上下文。 */
void IMU_App_Init(void);

/* Execute one IMU periodic processing step.
 * 执行一次IMU周期处理步进。
 * Should be called every IMU_APP_TASK_PERIOD_MS.
 * 应按IMU_APP_TASK_PERIOD_MS周期调用。 */
void IMU_App_TaskStep(void);

/* Feed one CAN frame to IMU parser path.
 * 向IMU解析路径输入一帧CAN数据。 */
void IMU_App_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/* Copy latest IMU fused state to caller buffer.
 * 将最新IMU融合状态拷贝到调用方缓冲区。 */
void IMU_App_GetState(imu_app_state_t *out_state);

/* Set IMU temperature-control command parameters.
 * 设置IMU温控命令参数。
 * enable: 1 enable control, 0 disable.
 * enable: 1开启温控，0关闭温控。
 * target_temp_cdeg: target in 0.01 degC.
 * target_temp_cdeg: 目标温度，单位0.01摄氏度。 */
HAL_StatusTypeDef IMU_App_SetTempControl(uint8_t enable, uint16_t target_temp_cdeg);

/* Get last configured IMU temperature-control parameters.
 * 获取最近一次配置的IMU温控参数。 */
void IMU_App_GetTempControl(uint8_t *enable, uint16_t *target_temp_cdeg);

#ifdef __cplusplus
}
#endif

#endif /* IMU_APP_H */
