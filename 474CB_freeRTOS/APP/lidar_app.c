#include "lidar_app.h"

#include "VL53L0X_BSP.h"
#include "cmsis_os.h"

#include <string.h>

#define LIDAR_APP_FILTER_ALPHA           (0.30f)
#define LIDAR_APP_MEASURE_INTERVAL_MS    (20U)
#define LIDAR_APP_REINIT_FAIL_LIMIT      (5U)
#define LIDAR_APP_SCAN_INTERVAL_MS       (1000U)
#define LIDAR_APP_MAX_HOLD_HEIGHT_DEFAULT_MM  (150U)

static volatile lidar_app_state_t g_lidar_state;
static osMutexId_t g_lidar_mutex = NULL;
static uint32_t g_last_measure_tick = 0U;
static uint32_t g_last_scan_tick = 0U;
static uint32_t g_fail_count = 0U;
static uint16_t g_max_hold_height_mm = LIDAR_APP_MAX_HOLD_HEIGHT_DEFAULT_MM;
static uint8_t g_hold_update_active = 0U;

static void Lidar_App_Lock(void)
{
  if (g_lidar_mutex != NULL)
  {
    (void)osMutexAcquire(g_lidar_mutex, osWaitForever);
  }
}

static void Lidar_App_Unlock(void)
{
  if (g_lidar_mutex != NULL)
  {
    (void)osMutexRelease(g_lidar_mutex);
  }
}

static void Lidar_App_SetHoldState(uint8_t active)
{
  Lidar_App_Lock();
  g_hold_update_active = (active != 0U) ? 1U : 0U;
  g_lidar_state.hold_update_active = g_hold_update_active;
  g_lidar_state.max_hold_height_mm = g_max_hold_height_mm;
  Lidar_App_Unlock();
}

static void Lidar_App_UpdateDiag(const vl53l0x_bsp_diag_t *diag)
{
  if (diag == NULL)
  {
    return;
  }

  Lidar_App_Lock();
  g_lidar_state.device_ready = diag->device_ready;
  g_lidar_state.init_ok = diag->init_ok;
  g_lidar_state.model_id = diag->model_id;
  g_lidar_state.int_status_gpio = diag->range_status;
  g_lidar_state.sample_count = diag->sample_count;
  g_lidar_state.restart_count = diag->restart_count;
  g_lidar_state.scan_found_count = diag->scan_found_count;
  g_lidar_state.scan_first_addr = diag->scan_first_addr;
  g_lidar_state.scan_tick = diag->scan_tick;
  g_lidar_state.max_hold_height_mm = g_max_hold_height_mm;
  g_lidar_state.hold_update_active = g_hold_update_active;
  Lidar_App_Unlock();
}

static void Lidar_App_UpdateMeasure(uint16_t distance_mm, uint8_t valid, uint32_t now_tick)
{
  Lidar_App_Lock();
  g_lidar_state.raw_distance_mm = distance_mm;
  g_lidar_state.valid = valid;

  if (valid != 0U)
  {
    if (g_lidar_state.sample_count <= 1U)
    {
      g_lidar_state.filtered_distance_mm = (float)distance_mm;
    }
    else
    {
      g_lidar_state.filtered_distance_mm +=
          ((float)distance_mm - g_lidar_state.filtered_distance_mm) * LIDAR_APP_FILTER_ALPHA;
    }

    g_lidar_state.update_tick = now_tick;
  }
  Lidar_App_Unlock();
}

static void Lidar_App_ScanBus(uint32_t now_tick)
{
  vl53l0x_bsp_diag_t diag;

  VL53L0X_BSP_ScanI2cBus(NULL, NULL, now_tick);
  VL53L0X_BSP_GetDiag(&diag);
  Lidar_App_UpdateDiag(&diag);
  g_last_scan_tick = now_tick;
}

static void Lidar_App_TryInit(uint32_t now_tick)
{
  vl53l0x_bsp_diag_t diag;

  (void)VL53L0X_BSP_Init();
  VL53L0X_BSP_GetDiag(&diag);
  Lidar_App_UpdateDiag(&diag);

  if ((diag.init_ok == 0U) &&
      ((g_last_scan_tick == 0U) || ((now_tick - g_last_scan_tick) >= LIDAR_APP_SCAN_INTERVAL_MS)))
  {
    Lidar_App_ScanBus(now_tick);
  }
}

void Lidar_App_Init(void)
{
  if (g_lidar_mutex == NULL)
  {
    g_lidar_mutex = osMutexNew(NULL);
  }

  Lidar_App_Lock();
  memset((void *)&g_lidar_state, 0, sizeof(g_lidar_state));
  Lidar_App_Unlock();

  g_last_measure_tick = 0U;
  g_last_scan_tick = 0U;
  g_fail_count = 0U;
  g_max_hold_height_mm = LIDAR_APP_MAX_HOLD_HEIGHT_DEFAULT_MM;
  Lidar_App_SetHoldState(0U);
}

void Lidar_App_TaskStep(void)
{
  uint32_t now_tick = osKernelGetTickCount();
  uint16_t distance_mm = 0U;
  uint8_t driver_valid = 0U;
  uint8_t final_valid = 0U;
  vl53l0x_bsp_diag_t diag;

  if ((g_last_measure_tick != 0U) &&
      ((now_tick - g_last_measure_tick) < LIDAR_APP_MEASURE_INTERVAL_MS))
  {
    return;
  }

  g_last_measure_tick = now_tick;

  if (VL53L0X_BSP_ReadDistanceMm(&distance_mm, &driver_valid) == 0U)
  {
    g_fail_count++;
    /* ToF ģ���ڲ�˵�� */
    Lidar_App_UpdateMeasure(g_lidar_state.raw_distance_mm, 0U, now_tick);

    if (g_fail_count >= LIDAR_APP_REINIT_FAIL_LIMIT)
    {
      VL53L0X_BSP_IncRestartCount();
      g_fail_count = 0U;
      Lidar_App_TryInit(now_tick);
    }
    else if ((g_last_scan_tick == 0U) || ((now_tick - g_last_scan_tick) >= LIDAR_APP_SCAN_INTERVAL_MS))
    {
      Lidar_App_ScanBus(now_tick);
    }

    VL53L0X_BSP_GetDiag(&diag);
    Lidar_App_UpdateDiag(&diag);
    return;
  }

  g_fail_count = 0U;
  /* ToF ģ���ڲ�˵�� */
  final_valid = 1U;

  if ((final_valid != 0U) &&
      (g_max_hold_height_mm != 0U) &&
      (distance_mm > g_max_hold_height_mm))
  {
    Lidar_App_UpdateMeasure(distance_mm, final_valid, now_tick);
    Lidar_App_SetHoldState(1U);
    VL53L0X_BSP_GetDiag(&diag);
    Lidar_App_UpdateDiag(&diag);
    return;
  }

  if ((g_hold_update_active != 0U) &&
      (final_valid != 0U) &&
      ((g_max_hold_height_mm == 0U) || (distance_mm <= g_max_hold_height_mm)))
  {
    Lidar_App_SetHoldState(0U);
  }

  Lidar_App_UpdateMeasure(distance_mm, final_valid, now_tick);

  VL53L0X_BSP_GetDiag(&diag);
  Lidar_App_UpdateDiag(&diag);
}

void Lidar_App_GetState(lidar_app_state_t *out_state)
{
  if (out_state == NULL)
  {
    return;
  }

  Lidar_App_Lock();
  memcpy(out_state, (const void *)&g_lidar_state, sizeof(g_lidar_state));
  Lidar_App_Unlock();
}

void Lidar_App_SetMaxHoldHeightMm(uint16_t max_height_mm)
{
  uint8_t clear_hold = 0U;

  if (max_height_mm > LIDAR_APP_RANGE_MAX_MM)
  {
    max_height_mm = LIDAR_APP_RANGE_MAX_MM;
  }

  Lidar_App_Lock();
  g_max_hold_height_mm = max_height_mm;
  g_lidar_state.max_hold_height_mm = g_max_hold_height_mm;
  if (g_max_hold_height_mm == 0U)
  {
    g_lidar_state.hold_update_active = 0U;
    clear_hold = 1U;
  }
  Lidar_App_Unlock();

  if (clear_hold != 0U)
  {
    Lidar_App_SetHoldState(0U);
  }
}

uint16_t Lidar_App_GetMaxHoldHeightMm(void)
{
  uint16_t max_height_mm;

  Lidar_App_Lock();
  max_height_mm = g_max_hold_height_mm;
  Lidar_App_Unlock();

  return max_height_mm;
}

volatile uint32_t g_lidar_task_create_ok = 0U;
volatile uint32_t g_lidar_task_entry_cnt = 0U;
volatile uint32_t g_lidar_task_heartbeat = 0U;
volatile uint32_t g_lidar_task_last_tick = 0U;

void Lidar_App_Task(void *argument)
{
  uint32_t next_wake_tick;

  (void)argument;
  next_wake_tick = osKernelGetTickCount();
  g_lidar_task_entry_cnt++;
  g_lidar_task_last_tick = osKernelGetTickCount();
  g_lidar_task_heartbeat++;
  Lidar_App_Init();

  for (;;)
  {
    g_lidar_task_heartbeat++;
    g_lidar_task_last_tick = osKernelGetTickCount();
    Lidar_App_TaskStep();
    next_wake_tick += LIDAR_APP_TASK_PERIOD_MS;
    (void)osDelayUntil(next_wake_tick);
  }
}
