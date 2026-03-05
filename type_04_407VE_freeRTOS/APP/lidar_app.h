/**
 * @file lidar_app.h
 * @brief LiDAR(ToF) application for body-to-ground distance acquisition.
 * @brief LiDAR(ToF)应用层，用于机体到地面距离采集。
 */
#ifndef LIDAR_APP_H
#define LIDAR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"

/* LiDAR task period in milliseconds.
 * LiDAR任务周期，单位毫秒。
 * Value 2 means 500Hz update rate.
 * 取值2表示500Hz更新频率。 */
#define LIDAR_APP_TASK_PERIOD_MS            (2U)

/* Minimum valid measured ground distance in mm.
 * 最小有效地距，单位mm。 */
#define LIDAR_APP_RANGE_MIN_MM              (10U)

/* Maximum valid measured ground distance in mm.
 * 最大有效地距，单位mm。 */
#define LIDAR_APP_RANGE_MAX_MM              (2000U)

/* LiDAR state snapshot.
 * LiDAR状态快照。 */
typedef struct
{
  /* Raw one-shot distance reading in mm.
     原始单次测距值，单位mm。 */
  uint16_t raw_distance_mm;

  /* Filtered distance output in mm.
     滤波后的距离输出，单位mm。 */
  float filtered_distance_mm;

  /* 1 means current sample is valid.
     1表示当前样本有效。 */
  uint8_t valid;

  /* Kernel tick when latest valid sample is updated.
     最新有效样本更新时间对应的内核tick。 */
  uint32_t update_tick;

  /* Number of valid samples accumulated since init.
     自初始化以来累计的有效样本数。 */
  uint32_t sample_count;
} lidar_app_state_t;

/* Initialize LiDAR app runtime context.
 * 初始化LiDAR应用运行时上下文。 */
void Lidar_App_Init(void);

/* Execute one LiDAR periodic processing step.
 * 执行一次LiDAR周期处理步进。
 * Should be called every LIDAR_APP_TASK_PERIOD_MS.
 * 应按LIDAR_APP_TASK_PERIOD_MS周期调用。 */
void Lidar_App_TaskStep(void);

/* Copy latest LiDAR state to caller buffer.
 * 将最新LiDAR状态拷贝到调用方缓冲区。 */
void Lidar_App_GetState(lidar_app_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_APP_H */
