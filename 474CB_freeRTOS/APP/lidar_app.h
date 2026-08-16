#ifndef LIDAR_APP_H
#define LIDAR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define LIDAR_APP_TASK_PERIOD_MS         (20U)
#define LIDAR_APP_RANGE_MIN_MM           (5U)
#define LIDAR_APP_RANGE_MAX_MM           (2000U)

typedef struct
{
  uint16_t raw_distance_mm;
  float filtered_distance_mm;
  uint8_t valid;
  uint8_t hold_update_active;
  uint32_t update_tick;
  uint32_t sample_count;
  uint8_t device_ready;
  uint8_t init_ok;
  uint16_t model_id;
  uint8_t int_status_gpio;
  uint32_t restart_count;
  uint8_t scan_found_count;
  uint8_t scan_first_addr;
  uint32_t scan_tick;
  uint16_t max_hold_height_mm;
} lidar_app_state_t;

extern volatile uint32_t g_lidar_task_create_ok;
extern volatile uint32_t g_lidar_task_entry_cnt;
extern volatile uint32_t g_lidar_task_heartbeat;
extern volatile uint32_t g_lidar_task_last_tick;

void Lidar_App_Init(void);
void Lidar_App_TaskStep(void);
void Lidar_App_Task(void *argument);
void Lidar_App_GetState(lidar_app_state_t *out_state);
void Lidar_App_SetMaxHoldHeightMm(uint16_t max_height_mm);
uint16_t Lidar_App_GetMaxHoldHeightMm(void);

#ifdef __cplusplus
}
#endif

#endif
