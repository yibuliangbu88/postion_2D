#include "lidar_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include <string.h>

volatile uint32_t g_lidar_task_create_ok;
volatile uint32_t g_lidar_task_entry_cnt;
volatile uint32_t g_lidar_task_heartbeat;
volatile uint32_t g_lidar_task_last_tick;

static lidar_app_state_t g_lidar_state;
static uint16_t g_lidar_max_hold_height_mm = 150U;

void Lidar_App_Init(void)
{
  (void)memset(&g_lidar_state, 0, sizeof(g_lidar_state));
  g_lidar_state.max_hold_height_mm = g_lidar_max_hold_height_mm;
}

void Lidar_App_TaskStep(void)
{
  g_lidar_task_entry_cnt++;
  g_lidar_task_heartbeat++;
  g_lidar_task_last_tick = ((uint32_t)xTaskGetTickCount());
}

void Lidar_App_Task(void *argument)
{
  TickType_t last_wake_tick;
  TickType_t period_tick;

  (void)argument;
  g_lidar_task_create_ok = 1U;

  period_tick = pdMS_TO_TICKS(LIDAR_APP_TASK_PERIOD_MS);
  if (period_tick == 0U)
  {
    period_tick = 1U;
  }
  last_wake_tick = xTaskGetTickCount();

  for (;;)
  {
    Lidar_App_TaskStep();
    if (xTaskDelayUntil(&last_wake_tick, period_tick) == pdFALSE)
    {
      last_wake_tick = xTaskGetTickCount();
      vTaskDelay(1U);
    }
  }
}

void Lidar_App_GetState(lidar_app_state_t *out_state)
{
  if (out_state != NULL)
  {
    *out_state = g_lidar_state;
  }
}

void Lidar_App_SetMaxHoldHeightMm(uint16_t max_height_mm)
{
  g_lidar_max_hold_height_mm = max_height_mm;
  g_lidar_state.max_hold_height_mm = max_height_mm;
}

uint16_t Lidar_App_GetMaxHoldHeightMm(void)
{
  return g_lidar_max_hold_height_mm;
}

