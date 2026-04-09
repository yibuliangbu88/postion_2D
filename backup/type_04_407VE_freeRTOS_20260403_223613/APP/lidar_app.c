#include "lidar_app.h"

#include "TOF050C.h"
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

static uint8_t Lidar_App_IsDistanceValid(uint16_t mm)
{
  return ((mm >= LIDAR_APP_RANGE_MIN_MM) && (mm <= LIDAR_APP_RANGE_MAX_MM)) ? 1U : 0U;
}

static void Lidar_App_SetHoldState(uint8_t active)
{
  Lidar_App_Lock();
  g_hold_update_active = (active != 0U) ? 1U : 0U;
  g_lidar_state.hold_update_active = g_hold_update_active;
  g_lidar_state.max_hold_height_mm = g_max_hold_height_mm;
  Lidar_App_Unlock();
}

static void Lidar_App_UpdateDiag(const tof050c_diag_t *diag)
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
  tof050c_diag_t diag;

  TOF050C_ScanI2cBus(NULL, NULL, now_tick);
  TOF050C_GetDiag(&diag);
  Lidar_App_UpdateDiag(&diag);
  g_last_scan_tick = now_tick;
}

static void Lidar_App_TryInit(uint32_t now_tick)
{
  tof050c_diag_t diag;

  (void)TOF050C_Init();
  TOF050C_GetDiag(&diag);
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

  Lidar_App_TryInit(osKernelGetTickCount());
}

void Lidar_App_TaskStep(void)
{
  uint32_t now_tick = osKernelGetTickCount();
  uint16_t distance_mm = 0U;
  uint8_t driver_valid = 0U;
  uint8_t final_valid = 0U;
  tof050c_diag_t diag;

  if ((g_last_measure_tick != 0U) &&
      ((now_tick - g_last_measure_tick) < LIDAR_APP_MEASURE_INTERVAL_MS))
  {
    return;
  }

  g_last_measure_tick = now_tick;

  if (TOF050C_ReadDistanceMm(&distance_mm, &driver_valid) == 0U)
  {
    g_fail_count++;
    Lidar_App_UpdateMeasure(0U, 0U, now_tick);

    if (g_fail_count >= LIDAR_APP_REINIT_FAIL_LIMIT)
    {
      TOF050C_IncRestartCount();
      g_fail_count = 0U;
      Lidar_App_TryInit(now_tick);
    }
    else if ((g_last_scan_tick == 0U) || ((now_tick - g_last_scan_tick) >= LIDAR_APP_SCAN_INTERVAL_MS))
    {
      Lidar_App_ScanBus(now_tick);
    }

    TOF050C_GetDiag(&diag);
    Lidar_App_UpdateDiag(&diag);
    return;
  }

  g_fail_count = 0U;
  final_valid = (driver_valid != 0U) && Lidar_App_IsDistanceValid(distance_mm);

  if ((final_valid != 0U) &&
      (g_max_hold_height_mm != 0U) &&
      (distance_mm > g_max_hold_height_mm))
  {
    Lidar_App_UpdateMeasure(distance_mm, final_valid, now_tick);
    Lidar_App_SetHoldState(1U);
    TOF050C_GetDiag(&diag);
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

  TOF050C_GetDiag(&diag);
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
