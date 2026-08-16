#include "dm_imu.h"
#include "stm32g4xx_hal_uart_ex.h"

#include <string.h>

#define IMU_UART_FRAME_LEN          (69U)
#define IMU_UART_HEADER0            (0xAAU)
#define IMU_UART_HEADER1            (0x55U)
#define IMU_UART_VERSION            (0x01U)
#define IMU_UART_FLOAT_COUNT        (14U)
#define IMU_UART_PAYLOAD_OFFSET     (10U)
#define IMU_UART_CHECKSUM_INDEX     (66U)
#define IMU_UART_TAIL0_INDEX        (67U)
#define IMU_UART_TAIL1_INDEX        (68U)
#define IMU_UART_TAIL0              (0x0DU)
#define IMU_UART_TAIL1              (0x0AU)
#define IMU_UART_DEG2RAD            (0.01745329252f)
#define IMU_UART_RX_BUF_LEN         (128U)
#define IMU_JUSTFLOAT_FRAME_LEN     ((IMU_UART_FLOAT_COUNT * 4U) + 4U)
#define IMU_JUSTFLOAT_TAIL0_INDEX   (IMU_UART_FLOAT_COUNT * 4U)
#define IMU_JUSTFLOAT_TAIL0         (0x00U)
#define IMU_JUSTFLOAT_TAIL1         (0x00U)
#define IMU_JUSTFLOAT_TAIL2         (0x80U)
#define IMU_JUSTFLOAT_TAIL3         (0x7FU)

imu_t imu;
volatile imu_rx_trace_t imuRxTrace = {0};
volatile imu_tx_trace_t imuTxTrace = {0};
uint8_t g_imu_uart_rx_byte = 0U;
uint8_t g_imu_uart_rx_buf[IMU_UART_RX_BUF_LEN];
uint8_t g_imu_uart_frame_buf[IMU_UART_FRAME_LEN];
uint8_t g_imu_uart_frame_idx = 0U;

static uint32_t IMU_GetTick(void)
{
  return HAL_GetTick();
}

static uint32_t imu_read_u32_le(const uint8_t *p)
{
  return ((uint32_t)p[0]) |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static float imu_read_float_le(const uint8_t *p)
{
  uint32_t raw = imu_read_u32_le(p);
  float value;
  (void)memcpy((void *)&value, (const void *)&raw, sizeof(value));
  return value;
}

static uint8_t imu_calc_checksum(const uint8_t *frame)
{
  uint8_t checksum = 0U;
  uint8_t i;

  for (i = 2U; i <= 65U; i++)
  {
    checksum ^= frame[i];
  }

  return checksum;
}

static void imu_apply_float_channels(const uint8_t *float_base)
{
  imu.accel[0] = imu_read_float_le(&float_base[0U * 4U]);
  imu.accel[1] = imu_read_float_le(&float_base[1U * 4U]);
  imu.accel[2] = imu_read_float_le(&float_base[2U * 4U]);
  imu.gyro[0] = imu_read_float_le(&float_base[3U * 4U]) * IMU_UART_DEG2RAD;
  imu.gyro[1] = imu_read_float_le(&float_base[4U * 4U]) * IMU_UART_DEG2RAD;
  imu.gyro[2] = imu_read_float_le(&float_base[5U * 4U]) * IMU_UART_DEG2RAD;
  imu.q[0] = imu_read_float_le(&float_base[6U * 4U]);
  imu.q[1] = imu_read_float_le(&float_base[7U * 4U]);
  imu.q[2] = imu_read_float_le(&float_base[8U * 4U]);
  imu.q[3] = imu_read_float_le(&float_base[9U * 4U]);
  imu.roll = imu_read_float_le(&float_base[10U * 4U]);
  imu.pitch = imu_read_float_le(&float_base[11U * 4U]);
  imu.yaw = imu_read_float_le(&float_base[12U * 4U]);
  imu.cur_temp = imu_read_float_le(&float_base[13U * 4U]);

  imu.update = 1U;
}

static HAL_StatusTypeDef imu_uart_start_rx(UART_HandleTypeDef *huart)
{
  HAL_StatusTypeDef status;

  if (huart == NULL)
  {
    return HAL_ERROR;
  }

  status = HAL_UARTEx_ReceiveToIdle_IT(huart, g_imu_uart_rx_buf, IMU_UART_RX_BUF_LEN);
  if (status != HAL_OK)
  {
    imuRxTrace.uart_restart_fail_count++;
  }

  return status;
}

void imu_init(uint8_t can_id, uint8_t mst_id, void *transport_handle)
{
  (void)memset((void *)&imu, 0, sizeof(imu));
  imu.can_id = can_id;
  imu.mst_id = mst_id;
  imu.uart_handle = (UART_HandleTypeDef *)transport_handle;
  imu.cur_temp = 25.0f;
  imu.q[0] = 1.0f;
  (void)memset((void *)&imuRxTrace, 0, sizeof(imuRxTrace));
  (void)memset((void *)&imuTxTrace, 0, sizeof(imuTxTrace));
  g_imu_uart_frame_idx = 0U;
}

void imu_uart_bind(UART_HandleTypeDef *huart)
{
  imu.uart_handle = huart;
  g_imu_uart_frame_idx = 0U;
  if (imu.uart_handle != NULL)
  {
    (void)imu_uart_start_rx(imu.uart_handle);
  }
}

static void imu_record_cmd(uint8_t reg_id, uint8_t access, uint32_t data)
{
  imuTxTrace.last_frame[0] = 0xCCU;
  imuTxTrace.last_frame[1] = reg_id;
  imuTxTrace.last_frame[2] = access;
  imuTxTrace.last_frame[3] = 0xDDU;
  (void)memcpy((void *)&imuTxTrace.last_frame[4], (const void *)&data, sizeof(data));
  imuTxTrace.last_reg_id = reg_id;
  imuTxTrace.last_access = access;
  imuTxTrace.last_data = data;
  imuTxTrace.last_tx_tick = IMU_GetTick();

  if (imu.uart_handle != NULL)
  {
    imuTxTrace.last_hal_status = (uint32_t)HAL_UART_Transmit(imu.uart_handle,
                                                            (uint8_t *)imuTxTrace.last_frame,
                                                            8U,
                                                            2U);
    if (imuTxTrace.last_hal_status == (uint32_t)HAL_OK)
    {
      imuTxTrace.tx_ok_count++;
    }
    else
    {
      imuTxTrace.tx_err_count++;
    }
  }
  else
  {
    imuTxTrace.tx_err_count++;
    imuTxTrace.last_hal_status = (uint32_t)HAL_ERROR;
  }
}

void imu_write_reg(uint8_t reg_id, uint32_t data)
{
  imu_record_cmd(reg_id, CMD_WRITE, data);
}

void imu_read_reg(uint8_t reg_id)
{
  imu_record_cmd(reg_id, CMD_READ, 0U);
}

void imu_reboot(void) { imu_write_reg(REBOOT_IMU, 0U); }
void imu_accel_calibration(void) { imu_write_reg(ACCEL_CALI, 0U); }
void imu_gyro_calibration(void) { imu_write_reg(GYRO_CALI, 0U); }
void imu_change_com_port(imu_com_port_e port) { imu_write_reg(CHANGE_COM, (uint32_t)port); }
void imu_set_active_mode_delay(uint32_t delay) { imu_write_reg(SET_DELAY, delay); }
void imu_change_to_active(void) { imu_write_reg(CHANGE_ACTIVE, 1U); }
void imu_change_to_request(void) { imu_write_reg(CHANGE_ACTIVE, 0U); }
void imu_set_baud(imu_baudrate_e baud) { imu_write_reg(SET_BAUD, (uint32_t)baud); }
void imu_set_can_id(uint8_t can_id) { imu_write_reg(SET_CAN_ID, (uint32_t)can_id); }
void imu_set_mst_id(uint8_t mst_id) { imu_write_reg(SET_MST_ID, (uint32_t)mst_id); }
void imu_save_parameters(void) { imu_write_reg(SAVE_PARAM, 0U); }
void imu_restore_settings(void) { imu_write_reg(RESTORE_SETTING, 0U); }
void imu_request_accel(void) { imu_read_reg(ACCEL_DATA); }
void imu_request_gyro(void) { imu_read_reg(GYRO_DATA); }
void imu_request_euler(void) { imu_read_reg(EULER_DATA); }
void imu_request_quat(void) { imu_read_reg(QUAT_DATA); }

void IMU_UpdateData(const uint8_t *pData)
{
  uint8_t checksum;

  if (pData == NULL)
  {
    return;
  }

  (void)memcpy((void *)imuRxTrace.last_frame, (const void *)pData, IMU_UART_FRAME_LEN);
  imuRxTrace.last_frame_len = IMU_UART_FRAME_LEN;
  imuRxTrace.last_update_tick = IMU_GetTick();

  if ((pData[0] != IMU_UART_HEADER0) ||
      (pData[1] != IMU_UART_HEADER1) ||
      (pData[2] != IMU_UART_VERSION) ||
      (pData[5] != IMU_UART_FLOAT_COUNT) ||
      (pData[IMU_UART_TAIL0_INDEX] != IMU_UART_TAIL0) ||
      (pData[IMU_UART_TAIL1_INDEX] != IMU_UART_TAIL1))
  {
    imuRxTrace.frame_error_count++;
    return;
  }

  checksum = imu_calc_checksum(pData);
  imuRxTrace.last_checksum = checksum;
  if (checksum != pData[IMU_UART_CHECKSUM_INDEX])
  {
    imuRxTrace.checksum_error_count++;
    return;
  }

  imuRxTrace.version = pData[2];
  imuRxTrace.clk_src = pData[3];
  imuRxTrace.status = pData[4];
  imuRxTrace.float_count = pData[5];
  imuRxTrace.time_ms = imu_read_u32_le(&pData[6]);

  imu_apply_float_channels(&pData[IMU_UART_PAYLOAD_OFFSET]);
  imuRxTrace.fixed_frame_count++;
  imuRxTrace.update_count++;
}

static uint8_t IMU_UpdateJustFloatData(const uint8_t *pData, uint16_t len)
{
  if ((pData == NULL) || (len != IMU_JUSTFLOAT_FRAME_LEN))
  {
    return 0U;
  }

  if ((pData[IMU_JUSTFLOAT_TAIL0_INDEX + 0U] != IMU_JUSTFLOAT_TAIL0) ||
      (pData[IMU_JUSTFLOAT_TAIL0_INDEX + 1U] != IMU_JUSTFLOAT_TAIL1) ||
      (pData[IMU_JUSTFLOAT_TAIL0_INDEX + 2U] != IMU_JUSTFLOAT_TAIL2) ||
      (pData[IMU_JUSTFLOAT_TAIL0_INDEX + 3U] != IMU_JUSTFLOAT_TAIL3))
  {
    return 0U;
  }

  (void)memset((void *)imuRxTrace.last_frame, 0, sizeof(imuRxTrace.last_frame));
  (void)memcpy((void *)imuRxTrace.last_frame, (const void *)pData, IMU_JUSTFLOAT_FRAME_LEN);
  imuRxTrace.last_frame_len = IMU_JUSTFLOAT_FRAME_LEN;
  imuRxTrace.last_update_tick = IMU_GetTick();
  imuRxTrace.version = 0U;
  imuRxTrace.clk_src = 0U;
  imuRxTrace.status = 0U;
  imuRxTrace.float_count = IMU_UART_FLOAT_COUNT;
  imuRxTrace.time_ms = imuRxTrace.last_update_tick;

  imu_apply_float_channels(pData);
  imuRxTrace.justfloat_frame_count++;
  imuRxTrace.update_count++;
  return 1U;
}

static void imu_uart_push_byte(uint8_t byte)
{
  imuRxTrace.last_rx_byte = byte;
  imuRxTrace.parser_index = g_imu_uart_frame_idx;

  if (g_imu_uart_frame_idx == 0U)
  {
    if (byte != IMU_UART_HEADER0)
    {
      return;
    }
  }
  else if (g_imu_uart_frame_idx == 1U)
  {
    if (byte != IMU_UART_HEADER1)
    {
      g_imu_uart_frame_idx = (byte == IMU_UART_HEADER0) ? 1U : 0U;
      return;
    }
  }

  g_imu_uart_frame_buf[g_imu_uart_frame_idx] = byte;
  g_imu_uart_frame_idx++;

  if (g_imu_uart_frame_idx >= IMU_UART_FRAME_LEN)
  {
    IMU_UpdateData(g_imu_uart_frame_buf);
    g_imu_uart_frame_idx = 0U;
  }
}

void imu_uart_on_rx_data(const uint8_t *data, uint16_t len)
{
  uint16_t i;

  if ((data == NULL) || (len == 0U))
  {
    return;
  }

  imuRxTrace.rx_byte_count += len;
  imuRxTrace.last_rx_size = len;

  if (IMU_UpdateJustFloatData(data, len) != 0U)
  {
    g_imu_uart_frame_idx = 0U;
    imuRxTrace.parser_index = 0U;
    return;
  }

  for (i = 0U; i < len; i++)
  {
    imu_uart_push_byte(data[i]);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart == imu.uart_handle))
  {
    imu_uart_on_rx_data(&g_imu_uart_rx_byte, 1U);
    (void)imu_uart_start_rx(huart);
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if ((huart != NULL) && (huart == imu.uart_handle))
  {
    imuRxTrace.rx_event_count++;
    if (Size > IMU_UART_RX_BUF_LEN)
    {
      Size = IMU_UART_RX_BUF_LEN;
    }
    imu_uart_on_rx_data(g_imu_uart_rx_buf, Size);
    (void)imu_uart_start_rx(huart);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart == imu.uart_handle))
  {
    imuRxTrace.uart_error_count++;
    imuRxTrace.last_uart_error = HAL_UART_GetError(huart);
    g_imu_uart_frame_idx = 0U;
    imuRxTrace.parser_index = 0U;
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    (void)HAL_UART_AbortReceive(huart);
    (void)imu_uart_start_rx(huart);
  }
}
