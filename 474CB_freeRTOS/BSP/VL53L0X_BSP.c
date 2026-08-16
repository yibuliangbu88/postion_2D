#include "VL53L0X_BSP.h"

#if (APP_I2C2_INIT_ENABLE != 0U)

#include "i2c.h"
#include "main.h"
#include "cmsis_os.h"
#include "VL53L0X/core/inc/vl53l0x_api.h"

#include <string.h>

#define VL53L0X_BSP_I2C_TIMEOUT_MS            (50U)
#define VL53L0X_BSP_I2C_RECOVER_DELAY_MS      (5U)
#define VL53L0X_BSP_BOOT_WAIT_MS              (50U)
#define VL53L0X_BSP_SCAN_TRIALS               (3U)
#define VL53L0X_BSP_SCAN_READY_TIMEOUT_MS     (10U)
#define VL53L0X_BSP_INIT_TRIALS               (5U)
#define VL53L0X_BSP_INIT_READY_TIMEOUT_MS     (20U)
#define VL53L0X_BSP_INIT_RETRY_COUNT          (3U)
#define VL53L0X_BSP_SIGMA_LIMIT               ((FixPoint1616_t)(18.0f * 65536.0f))
#define VL53L0X_BSP_SIGNAL_LIMIT              ((FixPoint1616_t)(0.25f * 65536.0f))
#define VL53L0X_BSP_TIMING_BUDGET_US          (33000U)
#define VL53L0X_BSP_PRE_RANGE_VCSEL           (14U)
#define VL53L0X_BSP_FINAL_RANGE_VCSEL         (10U)
#define VL53L0X_BSP_MODEL_ID_REG              ((uint16_t)VL53L0X_REG_IDENTIFICATION_MODEL_ID)
#define VL53L0X_BSP_MODEL_ID_INVALID          (0x00U)
#define VL53L0X_BSP_MODEL_ID_INVALID_ALT      (0xFFU)
#define VL53L0X_BSP_MODEL_PROBE_COUNT         (8U)
#define VL53L0X_BSP_MODEL_PROBE_DELAY_MS      (2U)
#define VL53L0X_BSP_I2C_GPIO_PORT             GPIOB
#define VL53L0X_BSP_I2C_SCL_PIN               GPIO_PIN_10
#define VL53L0X_BSP_I2C_SDA_PIN               GPIO_PIN_11
#define VL53L0X_BSP_BUS_CLEAR_PULSE_COUNT     (9U)
#define VL53L0X_BSP_BUS_CLEAR_DELAY_MS        (1U)
#define VL53L0X_BSP_RESET_PULSE_MS            (10U)
#define VL53L0X_BSP_RESET_RELEASE_WAIT_MS     (60U)
#define VL53L0X_BSP_RX_CAPTURE_MAX_LEN        (16U)
#define VL53L0X_BSP_RESET_ASSERT_LEVEL        GPIO_PIN_RESET
#define VL53L0X_BSP_RESET_RELEASE_LEVEL       GPIO_PIN_SET

VL53L0X_Dev_t g_tof_dev;
VL53L0X_RangingMeasurementData_t g_tof_meas;
vl53l0x_bsp_diag_t g_tof_diag;
uint8_t g_tof_inited = 0U;
uint8_t g_tof_boot_wait_done = 0U;
static uint8_t g_tof_selected_addr_7bit = VL53L0X_BSP_I2C_ADDR_7BIT;
static osSemaphoreId_t g_tof_i2c_done_sem = NULL;
static osMutexId_t g_tof_i2c_mutex = NULL;
static volatile HAL_StatusTypeDef g_tof_i2c_xfer_status = HAL_OK;

static void VL53L0X_BSP_EnsureBootWait(void);
static uint16_t VL53L0X_BSP_Addr7To8(uint8_t addr_7bit);
static uint8_t VL53L0X_BSP_FindDeviceAddress(uint8_t *first_addr);
static uint8_t VL53L0X_BSP_ReadModelIdAtAddress(uint8_t addr_7bit, uint8_t *model_id);
static uint8_t VL53L0X_BSP_TryProbeAddress(uint8_t addr_7bit, uint8_t *model_id);
static uint8_t VL53L0X_BSP_ProbeModelIdSequence(uint8_t addr_7bit, uint8_t *model_id);
static void VL53L0X_BSP_EnsureI2cSyncObjects(void);
static void VL53L0X_BSP_ResetI2cSyncState(void);
static HAL_StatusTypeDef VL53L0X_BSP_WaitI2cTransferDone(uint32_t timeout_ms);
static HAL_StatusTypeDef VL53L0X_BSP_RunMemRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);
static HAL_StatusTypeDef VL53L0X_BSP_RunMemWrite(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);
static HAL_StatusTypeDef VL53L0X_BSP_ReadMulti(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);
static void VL53L0X_BSP_HardReset(void);
static void VL53L0X_BSP_ClearBusByGpio(void);
static void VL53L0X_BSP_DelayMs(uint32_t delay_ms)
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

static void VL53L0X_BSP_ResetRuntime(void)
{
  memset(&g_tof_dev, 0, sizeof(g_tof_dev));
  memset(&g_tof_meas, 0, sizeof(g_tof_meas));
  g_tof_inited = 0U;
}

static void VL53L0X_BSP_EnsureI2cSyncObjects(void)
{
  if (osKernelGetState() != osKernelRunning)
  {
    return;
  }

  if (g_tof_i2c_mutex == NULL)
  {
    g_tof_i2c_mutex = osMutexNew(NULL);
  }

  if (g_tof_i2c_done_sem == NULL)
  {
    g_tof_i2c_done_sem = osSemaphoreNew(1U, 0U, NULL);
  }
}

static void VL53L0X_BSP_ResetI2cSyncState(void)
{
  if (g_tof_i2c_done_sem != NULL)
  {
    while (osSemaphoreAcquire(g_tof_i2c_done_sem, 0U) == osOK)
    {
    }
  }

  g_tof_i2c_xfer_status = HAL_BUSY;
}

static HAL_StatusTypeDef VL53L0X_BSP_WaitI2cTransferDone(uint32_t timeout_ms)
{
  if (g_tof_i2c_done_sem == NULL)
  {
    return HAL_ERROR;
  }

  if (osSemaphoreAcquire(g_tof_i2c_done_sem, timeout_ms) != osOK)
  {
    g_tof_i2c_xfer_status = HAL_TIMEOUT;
  }

  return g_tof_i2c_xfer_status;
}

static HAL_StatusTypeDef VL53L0X_BSP_RunMemRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  HAL_StatusTypeDef hal_status;

  VL53L0X_BSP_EnsureI2cSyncObjects();
  if ((osKernelGetState() != osKernelRunning) ||
      (g_tof_i2c_mutex == NULL) ||
      (g_tof_i2c_done_sem == NULL))
  {
    return HAL_I2C_Mem_Read(&VL53L0X_BSP_I2C_HANDLE,
                            (uint16_t)addr,
                            (uint16_t)reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            VL53L0X_BSP_I2C_TIMEOUT_MS);
  }

  if (osMutexAcquire(g_tof_i2c_mutex, VL53L0X_BSP_I2C_TIMEOUT_MS) != osOK)
  {
    return HAL_BUSY;
  }

  VL53L0X_BSP_ResetI2cSyncState();
  hal_status = HAL_I2C_Mem_Read_IT(&VL53L0X_BSP_I2C_HANDLE,
                                   (uint16_t)addr,
                                   (uint16_t)reg,
                                   I2C_MEMADD_SIZE_8BIT,
                                   buf,
                                   len);
  if (hal_status == HAL_OK)
  {
    hal_status = VL53L0X_BSP_WaitI2cTransferDone(VL53L0X_BSP_I2C_TIMEOUT_MS);
  }

  (void)osMutexRelease(g_tof_i2c_mutex);
  return hal_status;
}

static HAL_StatusTypeDef VL53L0X_BSP_RunMemWrite(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  HAL_StatusTypeDef hal_status;

  VL53L0X_BSP_EnsureI2cSyncObjects();
  if ((osKernelGetState() != osKernelRunning) ||
      (g_tof_i2c_mutex == NULL) ||
      (g_tof_i2c_done_sem == NULL))
  {
    return HAL_I2C_Mem_Write(&VL53L0X_BSP_I2C_HANDLE,
                             (uint16_t)addr,
                             (uint16_t)reg,
                             I2C_MEMADD_SIZE_8BIT,
                             buf,
                             len,
                             VL53L0X_BSP_I2C_TIMEOUT_MS);
  }

  if (osMutexAcquire(g_tof_i2c_mutex, VL53L0X_BSP_I2C_TIMEOUT_MS) != osOK)
  {
    return HAL_BUSY;
  }

  VL53L0X_BSP_ResetI2cSyncState();
  hal_status = HAL_I2C_Mem_Write_IT(&VL53L0X_BSP_I2C_HANDLE,
                                    (uint16_t)addr,
                                    (uint16_t)reg,
                                    I2C_MEMADD_SIZE_8BIT,
                                    buf,
                                    len);
  if (hal_status == HAL_OK)
  {
    hal_status = VL53L0X_BSP_WaitI2cTransferDone(VL53L0X_BSP_I2C_TIMEOUT_MS);
  }

  (void)osMutexRelease(g_tof_i2c_mutex);
  return hal_status;
}

static void VL53L0X_BSP_HardReset(void)
{
  HAL_GPIO_WritePin(RST_CTRL_GPIO_Port, RST_CTRL_Pin, GPIO_PIN_SET);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_RESET_PULSE_MS);
  HAL_GPIO_WritePin(RST_CTRL_GPIO_Port, RST_CTRL_Pin, GPIO_PIN_RESET);
  g_tof_boot_wait_done = 0U;
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_RESET_RELEASE_WAIT_MS);
}

static void VL53L0X_BSP_ClearBusByGpio(void)
{
  GPIO_InitTypeDef gpio_init;
  uint32_t pulse;

  memset(&gpio_init, 0, sizeof(gpio_init));
  gpio_init.Pin = VL53L0X_BSP_I2C_SCL_PIN | VL53L0X_BSP_I2C_SDA_PIN;
  gpio_init.Mode = GPIO_MODE_OUTPUT_OD;
  gpio_init.Pull = GPIO_PULLUP;
  gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(VL53L0X_BSP_I2C_GPIO_PORT, &gpio_init);

  HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT,
                    VL53L0X_BSP_I2C_SCL_PIN | VL53L0X_BSP_I2C_SDA_PIN,
                    GPIO_PIN_SET);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);

  for (pulse = 0U; pulse < VL53L0X_BSP_BUS_CLEAR_PULSE_COUNT; pulse++)
  {
    HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SCL_PIN, GPIO_PIN_RESET);
    VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);
    HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SCL_PIN, GPIO_PIN_SET);
    VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);
  }

  HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SDA_PIN, GPIO_PIN_RESET);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);
  HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SCL_PIN, GPIO_PIN_SET);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);
  HAL_GPIO_WritePin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SDA_PIN, GPIO_PIN_SET);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_BUS_CLEAR_DELAY_MS);
}

static void VL53L0X_BSP_UpdateHalDiag(void)
{
  g_tof_diag.hal_i2c_error = HAL_I2C_GetError(&VL53L0X_BSP_I2C_HANDLE);
  g_tof_diag.hal_i2c_state = (uint32_t)HAL_I2C_GetState(&VL53L0X_BSP_I2C_HANDLE);
  g_tof_diag.scl_level = (uint8_t)HAL_GPIO_ReadPin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SCL_PIN);
  g_tof_diag.sda_level = (uint8_t)HAL_GPIO_ReadPin(VL53L0X_BSP_I2C_GPIO_PORT, VL53L0X_BSP_I2C_SDA_PIN);
}

static void VL53L0X_BSP_RecoverI2cBus(void)
{
  (void)HAL_I2C_DeInit(&VL53L0X_BSP_I2C_HANDLE);
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_I2C_RECOVER_DELAY_MS);
  VL53L0X_BSP_ClearBusByGpio();
  VL53L0X_BSP_HardReset();
  MX_I2C2_Init();
  VL53L0X_BSP_DelayMs(VL53L0X_BSP_I2C_RECOVER_DELAY_MS);
  VL53L0X_BSP_UpdateHalDiag();
}

static HAL_StatusTypeDef VL53L0X_BSP_CheckDeviceReady(uint16_t addr_8bit,
                                                  uint32_t trials,
                                                  uint32_t timeout_ms)
{
  HAL_StatusTypeDef hal_status;
  uint8_t probe_data = 0U;
  uint32_t try_count;

  (void)timeout_ms;
  hal_status = HAL_ERROR;

  for (try_count = 0U; try_count < trials; try_count++)
  {
    hal_status = VL53L0X_BSP_RunMemRead((uint8_t)addr_8bit,
                                        (uint8_t)VL53L0X_BSP_MODEL_ID_REG,
                                        &probe_data,
                                        1U);
    if (hal_status == HAL_OK)
    {
      g_tof_diag.last_ready_addr_8bit = (uint8_t)addr_8bit;
      g_tof_diag.ready_ack_count++;
      break;
    }
  }

  return hal_status;
}

static uint16_t VL53L0X_BSP_Addr7To8(uint8_t addr_7bit)
{
  return (uint16_t)((uint16_t)addr_7bit << 1);
}

static uint8_t VL53L0X_BSP_ReadModelIdAtAddress(uint8_t addr_7bit, uint8_t *model_id)
{
  return VL53L0X_BSP_ProbeModelIdSequence(addr_7bit, model_id);
}

static uint8_t VL53L0X_BSP_ProbeModelIdSequence(uint8_t addr_7bit, uint8_t *model_id)
{
  uint8_t raw_model_id = 0U;
  uint8_t valid_found = 0U;
  uint8_t attempt;
  HAL_StatusTypeDef hal_status;

  g_tof_diag.model_probe_count = VL53L0X_BSP_MODEL_PROBE_COUNT;
  memset(g_tof_diag.model_probe_data, 0, sizeof(g_tof_diag.model_probe_data));
  memset(g_tof_diag.model_probe_status, 0xFF, sizeof(g_tof_diag.model_probe_status));
  memset(g_tof_diag.model_probe_hal_status, 0xFF, sizeof(g_tof_diag.model_probe_hal_status));

  for (attempt = 0U; attempt < VL53L0X_BSP_MODEL_PROBE_COUNT; attempt++)
  {
    raw_model_id = 0U;
    hal_status = VL53L0X_BSP_ReadMulti(VL53L0X_BSP_Addr7To8(addr_7bit),
                                       (uint8_t)VL53L0X_BSP_MODEL_ID_REG,
                                       &raw_model_id,
                                       1U);
    g_tof_diag.model_probe_status[attempt] = (uint8_t)hal_status;
    g_tof_diag.model_probe_hal_status[attempt] = (uint32_t)hal_status;
    g_tof_diag.model_probe_data[attempt] = raw_model_id;

    if ((hal_status == HAL_OK) &&
        (raw_model_id != VL53L0X_BSP_MODEL_ID_INVALID) &&
        (raw_model_id != VL53L0X_BSP_MODEL_ID_INVALID_ALT))
    {
      if (model_id != NULL)
      {
        *model_id = raw_model_id;
      }
      valid_found = 1U;
    }

    if ((attempt + 1U) < VL53L0X_BSP_MODEL_PROBE_COUNT)
    {
      VL53L0X_BSP_DelayMs(VL53L0X_BSP_MODEL_PROBE_DELAY_MS);
    }
  }

  return valid_found;
}

static uint8_t VL53L0X_BSP_TryProbeAddress(uint8_t addr_7bit, uint8_t *model_id)
{
  if (addr_7bit != APP_TOF_I2C_ADDR_7BIT)
  {
    return 0U;
  }

  if (VL53L0X_BSP_CheckDeviceReady(VL53L0X_BSP_Addr7To8(addr_7bit),
                                   1U,
                                   VL53L0X_BSP_SCAN_READY_TIMEOUT_MS) != HAL_OK)
  {
    return 0U;
  }

  return VL53L0X_BSP_ReadModelIdAtAddress(addr_7bit, model_id);
}

static uint8_t VL53L0X_BSP_FindDeviceAddress(uint8_t *first_addr)
{
  uint8_t found = 0U;
  uint8_t first = 0U;
  uint8_t model_id = 0U;

  found = VL53L0X_BSP_TryProbeAddress(APP_TOF_I2C_ADDR_7BIT, &model_id);
  if (found != 0U)
  {
    first = APP_TOF_I2C_ADDR_7BIT;
    g_tof_selected_addr_7bit = first;
    g_tof_diag.model_id = model_id;
  }

  if (first_addr != NULL)
  {
    *first_addr = first;
  }

  return found;
}

static void VL53L0X_BSP_ProbeExpectedAddress(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now)
{
  uint8_t found = 0U;
  uint8_t first = 0U;

  VL53L0X_BSP_EnsureBootWait();

  found = VL53L0X_BSP_FindDeviceAddress(&first);
  if (found == 0U)
  {
    VL53L0X_BSP_RecoverI2cBus();
    found = VL53L0X_BSP_FindDeviceAddress(&first);
  }

  g_tof_diag.scan_found_count = found;
  g_tof_diag.scan_first_addr = first;
  g_tof_diag.scan_tick = tick_now;
  VL53L0X_BSP_UpdateHalDiag();

  if (found_count != NULL)
  {
    *found_count = found;
  }

  if (first_addr != NULL)
  {
    *first_addr = first;
  }
}

static void VL53L0X_BSP_EnsureBootWait(void)
{
  if (g_tof_boot_wait_done == 0U)
  {
    VL53L0X_BSP_DelayMs(VL53L0X_BSP_BOOT_WAIT_MS);
    g_tof_boot_wait_done = 1U;
  }
}

static HAL_StatusTypeDef VL53L0X_BSP_WriteMulti(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return VL53L0X_BSP_RunMemWrite(addr, reg, buf, len);
}

static HAL_StatusTypeDef VL53L0X_BSP_ReadMulti(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
  HAL_StatusTypeDef hal_status;
  uint16_t capture_len = len;

  if (capture_len > VL53L0X_BSP_RX_CAPTURE_MAX_LEN)
  {
    capture_len = VL53L0X_BSP_RX_CAPTURE_MAX_LEN;
  }

  g_tof_diag.last_rx_addr_8bit = addr;
  g_tof_diag.last_rx_reg = reg;
  g_tof_diag.last_rx_req_len = len;
  g_tof_diag.last_rx_capture_len = (uint8_t)capture_len;
  g_tof_diag.last_rx_status = 0xFFU;
  g_tof_diag.last_rx_hal_status = 0xFFFFFFFFU;
  memset(g_tof_diag.last_rx_data, 0, sizeof(g_tof_diag.last_rx_data));
  VL53L0X_BSP_UpdateHalDiag();

  hal_status = VL53L0X_BSP_RunMemRead(addr, reg, buf, len);
  g_tof_diag.last_rx_status = (uint8_t)hal_status;
  g_tof_diag.last_rx_hal_status = (uint32_t)hal_status;
  VL53L0X_BSP_UpdateHalDiag();

  if ((hal_status == HAL_OK) && (buf != NULL) && (capture_len != 0U))
  {
    memcpy(g_tof_diag.last_rx_data, buf, capture_len);
  }

  return hal_status;
}

uint8_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count)
{
  return (VL53L0X_BSP_WriteMulti(address, index, pdata, count) == HAL_OK) ? STATUS_OK : STATUS_FAIL;
}

uint8_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count)
{
  return (VL53L0X_BSP_ReadMulti(address, index, pdata, count) == HAL_OK) ? STATUS_OK : STATUS_FAIL;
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
  VL53L0X_BSP_DelayMs(1U);
  return VL53L0X_ERROR_NONE;
}

static VL53L0X_Error VL53L0X_BSP_Configure(VL53L0X_DEV dev)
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

  status = VL53L0X_SetLimitCheckValue(dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, VL53L0X_BSP_SIGMA_LIMIT);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetLimitCheckValue(dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, VL53L0X_BSP_SIGNAL_LIMIT);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(dev, VL53L0X_BSP_TIMING_BUDGET_US);
  if (status != VL53L0X_ERROR_NONE) return status;

  status = VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE, VL53L0X_BSP_PRE_RANGE_VCSEL);
  if (status != VL53L0X_ERROR_NONE) return status;

  return VL53L0X_SetVcselPulsePeriod(dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, VL53L0X_BSP_FINAL_RANGE_VCSEL);
}

void VL53L0X_BSP_ScanI2cBus(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now)
{
  /*
   * VL53L0X ??????
   * ??? ToF ??????? I2C ????
   */
  VL53L0X_BSP_ProbeExpectedAddress(found_count, first_addr, tick_now);
}

uint8_t VL53L0X_BSP_Init(void)
{
  VL53L0X_Error status;
  uint8_t model_id = 0U;
  uint32_t retry;
  uint16_t active_addr_8bit;

  VL53L0X_BSP_ResetRuntime();
  VL53L0X_BSP_HardReset();
  VL53L0X_BSP_UpdateHalDiag();
  VL53L0X_BSP_EnsureBootWait();
  VL53L0X_BSP_ProbeExpectedAddress(NULL, NULL, HAL_GetTick());
  active_addr_8bit = VL53L0X_BSP_Addr7To8(g_tof_selected_addr_7bit);

  for (retry = 0U; retry < VL53L0X_BSP_INIT_RETRY_COUNT; retry++)
  {
    if (VL53L0X_BSP_CheckDeviceReady(active_addr_8bit,
                                 VL53L0X_BSP_INIT_TRIALS,
                                 VL53L0X_BSP_INIT_READY_TIMEOUT_MS) == HAL_OK)
    {
      break;
    }

    VL53L0X_BSP_RecoverI2cBus();
    VL53L0X_BSP_ProbeExpectedAddress(NULL, NULL, HAL_GetTick());
    active_addr_8bit = VL53L0X_BSP_Addr7To8(g_tof_selected_addr_7bit);
  }

  if (retry >= VL53L0X_BSP_INIT_RETRY_COUNT)
  {
    /* ??????????,?????????? */
    g_tof_diag.device_ready = (g_tof_diag.ready_ack_count != 0U) ? 1U : 0U;
    g_tof_diag.init_ok = 0U;
    g_tof_diag.last_error = (int32_t)VL53L0X_ERROR_CONTROL_INTERFACE;
    VL53L0X_BSP_ScanI2cBus(NULL, NULL, HAL_GetTick());
    VL53L0X_BSP_UpdateHalDiag();
    return 0U;
  }

  g_tof_dev.I2cDevAddr = active_addr_8bit;
  g_tof_dev.comms_type = 1U;
  g_tof_dev.comms_speed_khz = (uint16_t)(APP_I2C2_CLOCK_SPEED / 1000U);
  g_tof_diag.device_ready = 1U;
  VL53L0X_BSP_UpdateHalDiag();

  if (VL53L0X_BSP_ReadModelIdAtAddress(g_tof_selected_addr_7bit, &model_id) == 0U)
  {
    g_tof_diag.init_ok = 0U;
    g_tof_diag.device_ready = 1U;
    g_tof_diag.last_error = (int32_t)VL53L0X_ERROR_CONTROL_INTERFACE;
    VL53L0X_BSP_UpdateHalDiag();
    return 0U;
  }

  g_tof_diag.model_id = model_id;

  status = VL53L0X_BSP_Configure(&g_tof_dev);
  if (status != VL53L0X_ERROR_NONE)
  {
    g_tof_diag.init_ok = 0U;
    g_tof_diag.last_error = (int32_t)status;
    VL53L0X_BSP_UpdateHalDiag();
    return 0U;
  }

  g_tof_diag.init_ok = 1U;
  g_tof_diag.last_error = (int32_t)VL53L0X_ERROR_NONE;
  VL53L0X_BSP_UpdateHalDiag();
  g_tof_inited = 1U;
  return 1U;
}
static uint8_t VL53L0X_BSP_IsMeasurementUsable(uint8_t range_status)
{
  /*
    * VL53L0X ??????
    * VL53L0X ??????
    * VL53L0X ??????
   * 0 = Range Valid
   * 1 = Sigma Fail
   * 2 = Signal Fail
   */
  return ((range_status == 0U) || (range_status == 1U) || (range_status == 2U)) ? 1U : 0U;
}


uint8_t VL53L0X_BSP_ReadDistanceMm(uint16_t *distance_mm, uint8_t *valid)
{
  VL53L0X_Error status;

  if ((distance_mm == NULL) || (valid == NULL))
  {
    return 0U;
  }

  *distance_mm = 0U;
  *valid = 0U;

  if ((g_tof_inited == 0U) && (VL53L0X_BSP_Init() == 0U))
  {
    return 0U;
  }

  status = VL53L0X_PerformSingleRangingMeasurement(&g_tof_dev, &g_tof_meas);
  g_tof_diag.last_error = (int32_t)status;
  g_tof_diag.range_status = g_tof_meas.RangeStatus;
  VL53L0X_BSP_UpdateHalDiag();

  if (status != VL53L0X_ERROR_NONE)
  {
    return 0U;
  }

  g_tof_diag.last_distance_mm = g_tof_meas.RangeMilliMeter;
  g_tof_diag.sample_count++;

  *distance_mm = g_tof_meas.RangeMilliMeter;
  *valid = VL53L0X_BSP_IsMeasurementUsable(g_tof_meas.RangeStatus);
  return 1U;
}

void VL53L0X_BSP_GetDiag(vl53l0x_bsp_diag_t *out_diag)
{
  if (out_diag != NULL)
  {
    memcpy(out_diag, &g_tof_diag, sizeof(g_tof_diag));
  }
}

void VL53L0X_BSP_IncRestartCount(void)
{
  g_tof_diag.restart_count++;
  g_tof_inited = 0U;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != VL53L0X_BSP_I2C_HANDLE.Instance)
  {
    return;
  }

  g_tof_i2c_xfer_status = HAL_OK;
  if (g_tof_i2c_done_sem != NULL)
  {
    (void)osSemaphoreRelease(g_tof_i2c_done_sem);
  }
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != VL53L0X_BSP_I2C_HANDLE.Instance)
  {
    return;
  }

  g_tof_i2c_xfer_status = HAL_OK;
  if (g_tof_i2c_done_sem != NULL)
  {
    (void)osSemaphoreRelease(g_tof_i2c_done_sem);
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != VL53L0X_BSP_I2C_HANDLE.Instance)
  {
    return;
  }

  g_tof_i2c_xfer_status = HAL_ERROR;
  if (g_tof_i2c_done_sem != NULL)
  {
    (void)osSemaphoreRelease(g_tof_i2c_done_sem);
  }
}

#include "VL53L0X/core/src/vl53l0x_api.c"
#include "VL53L0X/core/src/vl53l0x_api_calibration.c"
#include "VL53L0X/core/src/vl53l0x_api_core.c"
#include "VL53L0X/core/src/vl53l0x_api_ranging.c"
#include "VL53L0X/core/src/vl53l0x_api_strings.c"

#else

static vl53l0x_bsp_diag_t g_tof_diag_stub;

uint8_t VL53L0X_BSP_Init(void)
{
  g_tof_diag_stub.device_ready = 0U;
  g_tof_diag_stub.init_ok = 0U;
  g_tof_diag_stub.last_error = -1;
  return 0U;
}

uint8_t VL53L0X_BSP_ReadDistanceMm(uint16_t *distance_mm, uint8_t *valid)
{
  if (distance_mm != NULL)
  {
    *distance_mm = 0U;
  }
  if (valid != NULL)
  {
    *valid = 0U;
  }
  return 0U;
}

void VL53L0X_BSP_GetDiag(vl53l0x_bsp_diag_t *out_diag)
{
  if (out_diag != NULL)
  {
    *out_diag = g_tof_diag_stub;
  }
}

void VL53L0X_BSP_ScanI2cBus(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now)
{
  if (found_count != NULL)
  {
    *found_count = 0U;
  }
  if (first_addr != NULL)
  {
    *first_addr = 0U;
  }
  g_tof_diag_stub.scan_tick = tick_now;
}

void VL53L0X_BSP_IncRestartCount(void)
{
  g_tof_diag_stub.restart_count++;
}

#endif
