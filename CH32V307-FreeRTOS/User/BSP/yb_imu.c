#include "yb_imu.h"
#include "board_native.h"

#include <string.h>

#define YB_IMU_UART_FRAME_LEN          (69U)
#define YB_IMU_UART_HEADER0            (0xAAU)
#define YB_IMU_UART_HEADER1            (0x55U)
#define YB_IMU_UART_VERSION            (0x01U)
#define YB_IMU_UART_FLOAT_COUNT        (14U)
#define YB_IMU_UART_PAYLOAD_OFFSET     (10U)
#define YB_IMU_UART_CHECKSUM_INDEX     (66U)
#define YB_IMU_UART_TAIL0_INDEX        (67U)
#define YB_IMU_UART_TAIL1_INDEX        (68U)
#define YB_IMU_UART_TAIL0              (0x0DU)
#define YB_IMU_UART_TAIL1              (0x0AU)
#define YB_IMU_UART_DEG2RAD            (0.01745329252f)

yb_imu_t ybImu;
volatile yb_imu_rx_trace_t ybImuRxTrace = {0};
volatile yb_imu_tx_trace_t ybImuTxTrace = {0};
uint8_t g_yb_imu_uart_rx_byte = 0U;
uint8_t g_yb_imu_uart_frame_buf[YB_IMU_UART_FRAME_LEN];
uint8_t g_yb_imu_uart_frame_idx = 0U;

static uint32_t YB_IMU_GetTick(void)
{
  return Board_GetTickMs();
}

static uint32_t YB_IMU_ReadU32Le(const uint8_t *p)
{
  return ((uint32_t)p[0]) |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static float YB_IMU_ReadFloatLe(const uint8_t *p)
{
  uint32_t raw = YB_IMU_ReadU32Le(p);
  float value;
  (void)memcpy((void *)&value, (const void *)&raw, sizeof(value));
  return value;
}

static uint8_t YB_IMU_CalcChecksum(const uint8_t *frame)
{
  uint8_t checksum = 0U;
  uint8_t i;

  for (i = 2U; i <= 65U; i++)
  {
    checksum ^= frame[i];
  }

  return checksum;
}

void YB_IMU_Init(uint8_t can_id, uint8_t mst_id, void *transport_handle)
{
  (void)memset((void *)&ybImu, 0, sizeof(ybImu));
  ybImu.can_id = can_id;
  ybImu.mst_id = mst_id;
  ybImu.uart_instance = (USART_TypeDef *)transport_handle;
  ybImu.cur_temp = 25.0f;
  ybImu.q[0] = 1.0f;
  (void)memset((void *)&ybImuRxTrace, 0, sizeof(ybImuRxTrace));
  (void)memset((void *)&ybImuTxTrace, 0, sizeof(ybImuTxTrace));
  g_yb_imu_uart_frame_idx = 0U;
}

void YB_IMU_BindUart(USART_TypeDef *uart)
{
  ybImu.uart_instance = uart;
  g_yb_imu_uart_frame_idx = 0U;
  if (ybImu.uart_instance != NULL)
  {
    Board_ClearUsartErrors(ybImu.uart_instance);
    USART_ITConfig(ybImu.uart_instance, USART_IT_RXNE, ENABLE);
  }
}

static void YB_IMU_RecordCmd(uint8_t reg_id, uint8_t access, uint32_t data)
{
  ybImuTxTrace.last_frame[0] = 0xCCU;
  ybImuTxTrace.last_frame[1] = reg_id;
  ybImuTxTrace.last_frame[2] = access;
  ybImuTxTrace.last_frame[3] = 0xDDU;
  (void)memcpy((void *)&ybImuTxTrace.last_frame[4], (const void *)&data, sizeof(data));
  ybImuTxTrace.last_reg_id = reg_id;
  ybImuTxTrace.last_access = access;
  ybImuTxTrace.last_data = data;
  ybImuTxTrace.last_tx_tick = YB_IMU_GetTick();

  if (ybImu.uart_instance != NULL)
  {
    ybImuTxTrace.last_hal_status = (uint32_t)Board_UartWrite(ybImu.uart_instance,
                                                              (uint8_t *)ybImuTxTrace.last_frame,
                                                              8U,
                                                              2U);
    if (ybImuTxTrace.last_hal_status == (uint32_t)APP_OK)
    {
      ybImuTxTrace.tx_ok_count++;
    }
    else
    {
      ybImuTxTrace.tx_err_count++;
    }
  }
  else
  {
    ybImuTxTrace.tx_err_count++;
    ybImuTxTrace.last_hal_status = (uint32_t)APP_ERROR;
  }
}

void YB_IMU_WriteReg(uint8_t reg_id, uint32_t data)
{
  YB_IMU_RecordCmd(reg_id, CMD_WRITE, data);
}

void YB_IMU_ReadReg(uint8_t reg_id)
{
  YB_IMU_RecordCmd(reg_id, CMD_READ, 0U);
}

void YB_IMU_Reboot(void) { YB_IMU_WriteReg(REBOOT_IMU, 0U); }
void YB_IMU_AccelCalibration(void) { YB_IMU_WriteReg(ACCEL_CALI, 0U); }
void YB_IMU_GyroCalibration(void) { YB_IMU_WriteReg(GYRO_CALI, 0U); }
void YB_IMU_ChangeComPort(yb_imu_com_port_e port) { YB_IMU_WriteReg(CHANGE_COM, (uint32_t)port); }
void YB_IMU_SetActiveModeDelay(uint32_t delay) { YB_IMU_WriteReg(SET_DELAY, delay); }
void YB_IMU_ChangeToActive(void) { YB_IMU_WriteReg(CHANGE_ACTIVE, 1U); }
void YB_IMU_ChangeToRequest(void) { YB_IMU_WriteReg(CHANGE_ACTIVE, 0U); }
void YB_IMU_SetBaud(yb_imu_baudrate_e baud) { YB_IMU_WriteReg(SET_BAUD, (uint32_t)baud); }
void YB_IMU_SetCanId(uint8_t can_id) { YB_IMU_WriteReg(SET_CAN_ID, (uint32_t)can_id); }
void YB_IMU_SetMstId(uint8_t mst_id) { YB_IMU_WriteReg(SET_MST_ID, (uint32_t)mst_id); }
void YB_IMU_SaveParameters(void) { YB_IMU_WriteReg(SAVE_PARAM, 0U); }
void YB_IMU_RestoreSettings(void) { YB_IMU_WriteReg(RESTORE_SETTING, 0U); }
void YB_IMU_RequestAccel(void) { YB_IMU_ReadReg(ACCEL_DATA); }
void YB_IMU_RequestGyro(void) { YB_IMU_ReadReg(GYRO_DATA); }
void YB_IMU_RequestEuler(void) { YB_IMU_ReadReg(EULER_DATA); }
void YB_IMU_RequestQuat(void) { YB_IMU_ReadReg(QUAT_DATA); }

void YB_IMU_UpdateData(const uint8_t *pData)
{
  const uint8_t *float_base;
  uint8_t checksum;

  if (pData == NULL)
  {
    return;
  }

  (void)memcpy((void *)ybImuRxTrace.last_frame, (const void *)pData, YB_IMU_UART_FRAME_LEN);
  ybImuRxTrace.last_frame_len = YB_IMU_UART_FRAME_LEN;
  ybImuRxTrace.last_update_tick = YB_IMU_GetTick();

  if ((pData[0] != YB_IMU_UART_HEADER0) ||
      (pData[1] != YB_IMU_UART_HEADER1) ||
      (pData[2] != YB_IMU_UART_VERSION) ||
      (pData[5] != YB_IMU_UART_FLOAT_COUNT) ||
      (pData[YB_IMU_UART_TAIL0_INDEX] != YB_IMU_UART_TAIL0) ||
      (pData[YB_IMU_UART_TAIL1_INDEX] != YB_IMU_UART_TAIL1))
  {
    ybImuRxTrace.frame_error_count++;
    return;
  }

  checksum = YB_IMU_CalcChecksum(pData);
  ybImuRxTrace.last_checksum = checksum;
  if (checksum != pData[YB_IMU_UART_CHECKSUM_INDEX])
  {
    ybImuRxTrace.checksum_error_count++;
    return;
  }

  ybImuRxTrace.version = pData[2];
  ybImuRxTrace.clk_src = pData[3];
  ybImuRxTrace.status = pData[4];
  ybImuRxTrace.float_count = pData[5];
  ybImuRxTrace.time_ms = YB_IMU_ReadU32Le(&pData[6]);

  float_base = &pData[YB_IMU_UART_PAYLOAD_OFFSET];
  ybImu.accel[0] = YB_IMU_ReadFloatLe(&float_base[0U * 4U]);
  ybImu.accel[1] = YB_IMU_ReadFloatLe(&float_base[1U * 4U]);
  ybImu.accel[2] = YB_IMU_ReadFloatLe(&float_base[2U * 4U]);
  /* UART frame provides gyro in deg/s; keep internal state in rad/s. */
  ybImu.gyro[0] = YB_IMU_ReadFloatLe(&float_base[3U * 4U]) * YB_IMU_UART_DEG2RAD;
  ybImu.gyro[1] = YB_IMU_ReadFloatLe(&float_base[4U * 4U]) * YB_IMU_UART_DEG2RAD;
  ybImu.gyro[2] = YB_IMU_ReadFloatLe(&float_base[5U * 4U]) * YB_IMU_UART_DEG2RAD;
  ybImu.q[0] = YB_IMU_ReadFloatLe(&float_base[6U * 4U]);
  ybImu.q[1] = YB_IMU_ReadFloatLe(&float_base[7U * 4U]);
  ybImu.q[2] = YB_IMU_ReadFloatLe(&float_base[8U * 4U]);
  ybImu.q[3] = YB_IMU_ReadFloatLe(&float_base[9U * 4U]);
  ybImu.roll = YB_IMU_ReadFloatLe(&float_base[10U * 4U]);
  ybImu.pitch = YB_IMU_ReadFloatLe(&float_base[11U * 4U]);
  ybImu.yaw = YB_IMU_ReadFloatLe(&float_base[12U * 4U]);
  ybImu.cur_temp = YB_IMU_ReadFloatLe(&float_base[13U * 4U]);

  ybImuRxTrace.update_count++;
  ybImu.update = 1U;
}

static void YB_IMU_PushByte(uint8_t byte)
{
  ybImuRxTrace.raw_byte_count++;
  ybImuRxTrace.last_rx_byte = byte;

  if (g_yb_imu_uart_frame_idx == 0U)
  {
    if (byte != YB_IMU_UART_HEADER0)
    {
      ybImuRxTrace.sync_drop_count++;
      return;
    }
  }
  else if (g_yb_imu_uart_frame_idx == 1U)
  {
    if (byte != YB_IMU_UART_HEADER1)
    {
      ybImuRxTrace.header_error_count++;
      g_yb_imu_uart_frame_idx = (byte == YB_IMU_UART_HEADER0) ? 1U : 0U;
      return;
    }
  }

  g_yb_imu_uart_frame_buf[g_yb_imu_uart_frame_idx] = byte;
  g_yb_imu_uart_frame_idx++;

  if (g_yb_imu_uart_frame_idx >= YB_IMU_UART_FRAME_LEN)
  {
    YB_IMU_UpdateData(g_yb_imu_uart_frame_buf);
    g_yb_imu_uart_frame_idx = 0U;
  }
}

void YB_IMU_OnRxData(const uint8_t *data, uint16_t len)
{
  uint16_t i;

  if ((data == NULL) || (len == 0U))
  {
    return;
  }

  for (i = 0U; i < len; i++)
  {
    YB_IMU_PushByte(data[i]);
  }
}

void YB_IMU_OnUartByte(uint8_t byte)
{
  YB_IMU_OnRxData(&byte, 1U);
}

void YB_IMU_OnUartError(USART_TypeDef *uart)
{
  if ((uart != NULL) && (uart == ybImu.uart_instance))
  {
    g_yb_imu_uart_frame_idx = 0U;
    Board_ClearUsartErrors(uart);
  }
}



