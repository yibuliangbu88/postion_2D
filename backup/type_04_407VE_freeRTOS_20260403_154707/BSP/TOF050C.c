#include "TOF050C.h"

#include "i2c.h"
#include "cmsis_os.h"
#include "VL53L0X/core/inc/vl53l0x_api.h"

#include <string.h>

#define TOF050C_I2C_TIMEOUT_MS            (50U)
#define TOF050C_I2C_RECOVER_DELAY_MS      (5U)
#define TOF050C_BOOT_WAIT_MS              (50U)
#define TOF050C_SCAN_TRIALS               (3U)
#define TOF050C_SCAN_READY_TIMEOUT_MS     (10U)
#define TOF050C_INIT_TRIALS               (5U)
#define TOF050C_INIT_READY_TIMEOUT_MS     (20U)
#define TOF050C_INIT_RETRY_COUNT          (3U)
#define TOF050C_SIGMA_LIMIT               ((FixPoint1616_t)(18.0f * 65536.0f))
#define TOF050C_SIGNAL_LIMIT              ((FixPoint1616_t)(0.25f * 65536.0f))
#define TOF050C_TIMING_BUDGET_US          (33000U)
#define TOF050C_PRE_RANGE_VCSEL           (14U)
#define TOF050C_FINAL_RANGE_VCSEL         (10U)

VL53L0X_Dev_t g_tof_dev;
VL53L0X_RangingMeasurementData_t g_tof_meas;
tof050c_diag_t g_tof_diag;
uint8_t g_tof_inited = 0U;
uint8_t g_tof_boot_wait_done = 0U;

static void TOF050C_DelayMs(uint32_t delay_ms)
{
  if (delay_ms == 0U)
  {
    return;
  }

  if (osKernelGetState() == osKernelRunning)
  {
    (void)osDelay(delay_ms);
  }
  else
  {
    HAL_Delay(delay_ms);
  }
}

static void TOF050C_ResetRuntime(void)
{
  memset(&g_tof_dev, 0, sizeof(g_tof_dev));
  memset(&g_tof_meas, 0, sizeof(g_tof_meas));
  g_tof_inited = 0U;
}

static void TOF050C_RecoverI2cBus(void)
{
  (void)HAL_I2C_DeInit(&TOF_IIC);
  TOF050C_DelayMs(TOF050C_I2C_RECOVER_DELAY_MS);
  MX_I2C2_Init();
  TOF050C_DelayMs(TOF050C_I2C_RECOVER_DELAY_MS);
}

static HAL_StatusTypeDef TOF050C_CheckDeviceReady(uint16_t addr_8bit,
                                                  uint32_t trials,
                                                  uint32_t timeout_ms)
{
  return HAL_I2C_IsDeviceReady(&TOF_IIC, addr_8bit, trials, timeout_ms);
}

static void TOF050C_EnsureBootWait(void)
{
  if (g_tof_boot_wait_done == 0U)
  {
    TOF050C_DelayMs(TOF050C_BOOT_WAIT_MS);
    g_tof_boot_wait_done = 1U;
  }
}

static HAL_StatusTypeDef TOF050C_WriteMulti(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Write(&TOF_IIC,
                           (uint16_t)addr,
                           (uint16_t)reg,
                           I2C_MEMADD_SIZE_8BIT,
                           buf,
                           len,
                           TOF050C_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef TOF050C_ReadMulti(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(&TOF_IIC,
                          (uint16_t)addr,
                          (uint16_t)reg,
                          I2C_MEMADD_SIZE_8BIT,
                          buf,
                          len,
                          TOF050C_I2C_TIMEOUT_MS);
}

uint8_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count)
{
  return (TOF050C_WriteMulti(address, index, pdata, count) == HAL_OK) ? STATUS_OK : STATUS_FAIL;
}

uint8_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count)
{
  return (TOF050C_ReadMulti(address, index, pdata, count) == HAL_OK) ? STATUS_OK : STATUS_FAIL;
}

uint8_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data)
{
  return VL53L0X_write_multi(address, index, &data, 1U);
}

uint8_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data)
{
  uint8_t buf[2];

  buf[0] = (uint8_t)(data >> 8);
  buf[1] = (uint8_t)(data & 0xFFU);
  return VL53L0X_write_multi(address, index, buf, 2U);
}

uint8_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data)
{
  uint8_t buf[4];

  buf[0] = (uint8_t)(data >> 24);
  buf[1] = (uint8_t)(data >> 16);
  buf[2] = (uint8_t)(data >> 8);
  buf[3] = (uint8_t)(data & 0xFFU);
  return VL53L0X_write_multi(address, index, buf, 4U);
}

uint8_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *pdata)
{
  return VL53L0X_read_multi(address, index, pdata, 1U);
}

uint8_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *pdata)
{
  uint8_t buf[2];

  if ((pdata == NULL) || (VL53L0X_read_multi(address, index, buf, 2U) != STATUS_OK))
  {
    return STATUS_FAIL;
  }

  *pdata = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
  return STATUS_OK;
}

uint8_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *pdata)
{
  uint8_t buf[4];

  if ((pdata == NULL) || (VL53L0X_read_multi(address, index, buf, 4U) != STATUS_OK))
  {
    return STATUS_FAIL;
  }

  *pdata = ((uint32_t)buf[0] << 24) |
           ((uint32_t)buf[1] << 16) |
           ((uint32_t)buf[2] << 8) |
           (uint32_t)buf[3];
  return STATUS_OK;
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
  if ((Dev == NULL) || (pdata == NULL) || (count == 0U) || (count > 64U))
  {
    return VL53L0X_ERROR_CONTROL_INTERFACE;
  }

  return (VL53L0X_write_multi(Dev->I2cDevAddr, index, pdata, (uint16_t)count) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
  if ((Dev == NULL) || (pdata == NULL) || (count == 0U) || (count > 64U))
  {
    return VL53L0X_ERROR_CONTROL_INTERFACE;
  }

  return (VL53L0X_read_multi(Dev->I2cDevAddr, index, pdata, (uint16_t)count) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
  return (Dev != NULL && VL53L0X_write_byte(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
  return (Dev != NULL && VL53L0X_write_word(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
  return (Dev != NULL && VL53L0X_write_dword(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t and_data, uint8_t or_data)
{
  uint8_t data = 0U;
  VL53L0X_Error status;

  status = VL53L0X_RdByte(Dev, index, &data);
  if (status != VL53L0X_ERROR_NONE)
  {
    return status;
  }

  data = (uint8_t)((data & and_data) | or_data);
  return VL53L0X_WrByte(Dev, index, data);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
  return (Dev != NULL && data != NULL && VL53L0X_read_byte(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
  return (Dev != NULL && data != NULL && VL53L0X_read_word(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
  return (Dev != NULL && data != NULL && VL53L0X_read_dword(Dev->I2cDevAddr, index, data) == STATUS_OK) ?
             VL53L0X_ERROR_NONE :
             VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)
{
  (void)Dev;
  TOF050C_DelayMs(1U);
  return VL53L0X_ERROR_NONE;
}

static VL53L0X_Error TOF050C_Configure(VL53L0X_DEV dev)
{
  VL53L0X_Error status;
  uint8_t vhv_settings = 0U;
  uint8_t phase_cal = 0U;
  uint32_t ref_spad_count = 0U;
  uint8_t is_aperture_spads = 0U;

  status = VL53L0X_DataInit(dev);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_StaticInit(dev);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_PerformRefCalibration(dev, &vhv_settings, &phase_cal);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_PerformRefSpadManagement(dev, &ref_spad_count, &is_aperture_spads);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetDeviceMode(dev, VL53L0X_DEVICEMODE_SINGLE_RANGING);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetLimitCheckEnable(dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1U);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetLimitCheckEnable(dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1U);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetLimitCheckValue(dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, TOF050C_SIGMA_LIMIT);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetLimitCheckValue(dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, TOF050C_SIGNAL_LIMIT);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(dev, TOF050C_TIMING_BUDGET_US);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE, TOF050C_PRE_RANGE_VCSEL);
  if (status != VL53L0X_ERROR_NONE) return status;

  return VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, TOF050C_FINAL_RANGE_VCSEL);
}

void TOF050C_ScanI2cBus(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now)
{
  uint8_t addr;
  uint8_t found = 0U;
  uint8_t first = 0U;

  TOF050C_EnsureBootWait();

  for (addr = 0x08U; addr <= 0x77U; addr++)
  {
    if (TOF050C_CheckDeviceReady((uint16_t)(addr << 1),
                                 TOF050C_SCAN_TRIALS,
                                 TOF050C_SCAN_READY_TIMEOUT_MS) == HAL_OK)
    {
      if (found == 0U)
      {
        first = addr;
      }
      found++;
    }
  }

  if (found == 0U)
  {
    TOF050C_RecoverI2cBus();

    for (addr = 0x08U; addr <= 0x77U; addr++)
    {
      if (TOF050C_CheckDeviceReady((uint16_t)(addr << 1),
                                   TOF050C_SCAN_TRIALS,
                                   TOF050C_SCAN_READY_TIMEOUT_MS) == HAL_OK)
      {
        if (found == 0U)
        {
          first = addr;
        }
        found++;
      }
    }
  }

  g_tof_diag.scan_found_count = found;
  g_tof_diag.scan_first_addr = first;
  g_tof_diag.scan_tick = tick_now;

  if (found_count != NULL)
  {
    *found_count = found;
  }

  if (first_addr != NULL)
  {
    *first_addr = first;
  }
}

uint8_t TOF050C_Init(void)
{
  VL53L0X_Error status;
  uint16_t model_id = 0U;
  uint32_t retry;

  TOF050C_ResetRuntime();
  TOF050C_EnsureBootWait();
  TOF050C_ScanI2cBus(NULL, NULL, HAL_GetTick());

  for (retry = 0U; retry < TOF050C_INIT_RETRY_COUNT; retry++)
  {
    if (TOF050C_CheckDeviceReady(TOF050C_I2C_ADDR_8BIT,
                                 TOF050C_INIT_TRIALS,
                                 TOF050C_INIT_READY_TIMEOUT_MS) == HAL_OK)
    {
      break;
    }

    TOF050C_RecoverI2cBus();
  }

  if (retry >= TOF050C_INIT_RETRY_COUNT)
  {
    g_tof_diag.device_ready = 0U;
    g_tof_diag.init_ok = 0U;
    g_tof_diag.model_id = 0U;
    g_tof_diag.range_status = 0U;
    g_tof_diag.last_distance_mm = 0U;
    g_tof_diag.last_error = (int32_t)VL53L0X_ERROR_CONTROL_INTERFACE;
    TOF050C_ScanI2cBus(NULL, NULL, HAL_GetTick());
    return 0U;
  }

  g_tof_dev.I2cDevAddr = TOF050C_I2C_ADDR_8BIT;
  g_tof_dev.comms_type = 1U;
  g_tof_dev.comms_speed_khz = 100U;
  g_tof_diag.device_ready = 1U;

  status = VL53L0X_RdWord(&g_tof_dev, (uint8_t)VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id);
  if (status != VL53L0X_ERROR_NONE)
  {
    g_tof_diag.init_ok = 0U;
    g_tof_diag.model_id = 0U;
    g_tof_diag.last_error = (int32_t)status;
    return 0U;
  }

  g_tof_diag.model_id = model_id;

  status = TOF050C_Configure(&g_tof_dev);
  if (status != VL53L0X_ERROR_NONE)
  {
    g_tof_diag.init_ok = 0U;
    g_tof_diag.last_error = (int32_t)status;
    return 0U;
  }

  g_tof_diag.init_ok = 1U;
  g_tof_diag.last_error = (int32_t)VL53L0X_ERROR_NONE;
  g_tof_inited = 1U;
  return 1U;
}

uint8_t TOF050C_ReadDistanceMm(uint16_t *distance_mm, uint8_t *valid)
{
  VL53L0X_Error status;

  if ((distance_mm == NULL) || (valid == NULL))
  {
    return 0U;
  }

  *distance_mm = 0U;
  *valid = 0U;

  if ((g_tof_inited == 0U) && (TOF050C_Init() == 0U))
  {
    return 0U;
  }

  status = VL53L0X_PerformSingleRangingMeasurement(&g_tof_dev, &g_tof_meas);
  g_tof_diag.last_error = (int32_t)status;
  g_tof_diag.range_status = g_tof_meas.RangeStatus;

  if (status != VL53L0X_ERROR_NONE)
  {
    return 0U;
  }

  g_tof_diag.last_distance_mm = g_tof_meas.RangeMilliMeter;
  g_tof_diag.sample_count++;

  *distance_mm = g_tof_meas.RangeMilliMeter;
  *valid = (g_tof_meas.RangeStatus == 0U) ? 1U : 0U;
  return 1U;
}

void TOF050C_GetDiag(tof050c_diag_t *out_diag)
{
  if (out_diag != NULL)
  {
    memcpy(out_diag, &g_tof_diag, sizeof(g_tof_diag));
  }
}

void TOF050C_IncRestartCount(void)
{
  g_tof_diag.restart_count++;
  g_tof_inited = 0U;
}

#include "VL53L0X/core/src/vl53l0x_api.c"
#include "VL53L0X/core/src/vl53l0x_api_calibration.c"
#include "VL53L0X/core/src/vl53l0x_api_core.c"
#include "VL53L0X/core/src/vl53l0x_api_ranging.c"
#include "VL53L0X/core/src/vl53l0x_api_strings.c"



