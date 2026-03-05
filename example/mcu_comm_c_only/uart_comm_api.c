#include "uart_comm_api.h"

#include <stdio.h>
#include <string.h>

#define CMD_COMM_ENABLE         (0x01U)
#define CMD_MODE_SWITCH         (0x02U)
#define CMD_SEND_TIME           (0x03U)
#define CMD_IMU_TEMP_CTRL       (0x04U)
#define CMD_GET_STATUS          (0x05U)
#define CMD_MCU_REBOOT          (0x09U)
#define CMD_UART1_FORCE_TX      (0x0AU)
#define CMD_POSE_TEST           (0x0BU)

typedef struct
{
  UART_Comm_Handle_t h;
  uint8_t is_init;
} UART_Comm_Context_t;

static UART_Comm_Context_t g_uart_ctx = {0};

static void UART_Comm_BuildCmdFrame(uint8_t cmd,
                                    uint8_t d3,
                                    uint8_t d4,
                                    uint8_t d5,
                                    uint8_t d6,
                                    uint8_t out_frame[8])
{
  out_frame[0] = 0x0FU;
  out_frame[1] = 0xA5U;
  out_frame[2] = cmd;
  out_frame[3] = d3;
  out_frame[4] = d4;
  out_frame[5] = d5;
  out_frame[6] = d6;
  out_frame[7] = 0xAAU;
}

static HAL_StatusTypeDef UART_Comm_ParseAckBinary(const uint8_t *data,
                                                   uint16_t len,
                                                   UART_Comm_Ack_t *ack)
{
  uint16_t i;

  if ((data == NULL) || (ack == NULL) || (len < 8U))
  {
    return HAL_ERROR;
  }

  for (i = 0U; i + 7U < len; i++)
  {
    if ((data[i + 0U] == 0x0FU) && (data[i + 1U] == 0x5AU) && (data[i + 7U] == 0xAAU))
    {
      ack->cmd = data[i + 2U];
      ack->status = data[i + 3U];
      ack->arg = data[i + 4U];
      ack->value = ((uint32_t)data[i + 5U]) | ((uint32_t)data[i + 6U] << 8);
      return HAL_OK;
    }
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef UART_Comm_ParseAckText(const uint8_t *data,
                                                 uint16_t len,
                                                 UART_Comm_Ack_t *ack)
{
  char text[256];
  const char *p;
  unsigned int cmd;
  unsigned int st;
  unsigned int arg;
  unsigned long val;

  if ((data == NULL) || (ack == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  if (len >= sizeof(text))
  {
    len = (uint16_t)(sizeof(text) - 1U);
  }

  memcpy(text, data, len);
  text[len] = '\0';

  p = strstr(text, "ACK CMD=");
  if (p == NULL)
  {
    return HAL_ERROR;
  }

  if (sscanf(p, "ACK CMD=%u ST=%u ARG=%u VAL=%lu", &cmd, &st, &arg, &val) != 4)
  {
    return HAL_ERROR;
  }

  ack->cmd = (uint8_t)cmd;
  ack->status = (uint8_t)st;
  ack->arg = (uint8_t)arg;
  ack->value = (uint32_t)val;
  return HAL_OK;
}

static HAL_StatusTypeDef UART_Comm_ParseStatusText(const uint8_t *data,
                                                    uint16_t len,
                                                    UART_Comm_Status_t *status)
{
  char text[320];
  const char *p;
  unsigned int comm;
  unsigned int mode_run;
  unsigned int mode_boot;
  unsigned long send_cur;
  unsigned long send_boot;
  unsigned int temp_en;
  unsigned int temp_cdeg;
  unsigned int uart1_tx;
  unsigned int pose_test;
  char ver[16] = {0};

  if ((data == NULL) || (status == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  if (len >= sizeof(text))
  {
    len = (uint16_t)(sizeof(text) - 1U);
  }

  memcpy(text, data, len);
  text[len] = '\0';

  p = strstr(text, "STATUS ");
  if (p == NULL)
  {
    return HAL_ERROR;
  }

  if (sscanf(p,
             "STATUS COMM=%u MODE_RUN=%u MODE_BOOT=%u SEND_CUR=%lu SEND_BOOT=%lu IMU_TEMP_EN=%u IMU_TEMP_CDEG=%u UART1_TX=%u POSE_TEST=%u VER=%15s",
             &comm,
             &mode_run,
             &mode_boot,
             &send_cur,
             &send_boot,
             &temp_en,
             &temp_cdeg,
             &uart1_tx,
             &pose_test,
             ver) != 10)
  {
    return HAL_ERROR;
  }

  status->comm_enable = (uint8_t)comm;
  status->mode_run = (uint8_t)mode_run;
  status->mode_boot = (uint8_t)mode_boot;
  status->send_cur_ms = (uint32_t)send_cur;
  status->send_boot_ms = (uint32_t)send_boot;
  status->imu_temp_enable = (uint8_t)temp_en;
  status->imu_temp_cdeg = (uint16_t)temp_cdeg;
  status->uart1_tx_enable = (uint8_t)uart1_tx;
  status->pose_test_enable = (uint8_t)pose_test;
  memset(status->version, 0, sizeof(status->version));
  strncpy(status->version, ver, sizeof(status->version) - 1U);

  return HAL_OK;
}

HAL_StatusTypeDef UART_Comm_Init(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return HAL_ERROR;
  }

  g_uart_ctx.h.huart = huart;
  g_uart_ctx.is_init = 1U;
  return HAL_OK;
}

HAL_StatusTypeDef UART_Comm_SendRaw(const uint8_t *data,
                                    uint16_t len,
                                    uint32_t timeout_ms)
{
  if ((g_uart_ctx.is_init == 0U) || (data == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  return HAL_UART_Transmit(g_uart_ctx.h.huart, (uint8_t *)data, len, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_ReceiveRaw(uint8_t *data,
                                       uint16_t max_len,
                                       uint16_t *rx_len,
                                       uint32_t timeout_ms)
{
  HAL_StatusTypeDef ret;
  uint32_t start_tick;

  if ((g_uart_ctx.is_init == 0U) || (data == NULL) || (rx_len == NULL) || (max_len == 0U))
  {
    return HAL_ERROR;
  }

  *rx_len = 0U;
  start_tick = HAL_GetTick();

  while ((HAL_GetTick() - start_tick) < timeout_ms)
  {
    ret = HAL_UART_Receive(g_uart_ctx.h.huart, &data[*rx_len], 1U, 1U);
    if (ret == HAL_OK)
    {
      (*rx_len)++;
      if (*rx_len >= max_len)
      {
        return HAL_OK;
      }
      continue;
    }

    if ((*rx_len) > 0U)
    {
      return HAL_OK;
    }
  }

  return HAL_TIMEOUT;
}

HAL_StatusTypeDef UART_Comm_ReadAck(UART_Comm_Ack_t *ack,
                                    uint32_t timeout_ms)
{
  uint8_t rx_buf[320];
  uint16_t rx_len;
  uint32_t start_tick;

  if (ack == NULL)
  {
    return HAL_ERROR;
  }

  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < timeout_ms)
  {
    if (UART_Comm_ReceiveRaw(rx_buf, sizeof(rx_buf), &rx_len, 20U) != HAL_OK)
    {
      continue;
    }

    if ((rx_len > 0U) && (UART_Comm_ParseAckBinary(rx_buf, rx_len, ack) == HAL_OK))
    {
      return HAL_OK;
    }

    if ((rx_len > 0U) && (UART_Comm_ParseAckText(rx_buf, rx_len, ack) == HAL_OK))
    {
      return HAL_OK;
    }
  }

  return HAL_TIMEOUT;
}

HAL_StatusTypeDef UART_Comm_ReadStatus(UART_Comm_Status_t *status,
                                       uint32_t timeout_ms)
{
  uint8_t rx_buf[320];
  uint16_t rx_len;
  uint32_t start_tick;

  if (status == NULL)
  {
    return HAL_ERROR;
  }

  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < timeout_ms)
  {
    if (UART_Comm_ReceiveRaw(rx_buf, sizeof(rx_buf), &rx_len, 20U) != HAL_OK)
    {
      continue;
    }

    if ((rx_len > 0U) && (UART_Comm_ParseStatusText(rx_buf, rx_len, status) == HAL_OK))
    {
      return HAL_OK;
    }
  }

  return HAL_TIMEOUT;
}

static HAL_StatusTypeDef UART_Comm_SendCommandFrame(uint8_t cmd,
                                                     uint8_t d3,
                                                     uint8_t d4,
                                                     uint8_t d5,
                                                     uint8_t d6,
                                                     UART_Comm_Ack_t *ack,
                                                     uint32_t timeout_ms)
{
  uint8_t frame[8];

  UART_Comm_BuildCmdFrame(cmd, d3, d4, d5, d6, frame);
  if (UART_Comm_SendRaw(frame, sizeof(frame), timeout_ms) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (ack == NULL)
  {
    return HAL_OK;
  }

  return UART_Comm_ReadAck(ack, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdSetCommEnable(uint8_t enable,
                                             UART_Comm_Ack_t *ack,
                                             uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_COMM_ENABLE, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdModeSwitch(uint8_t mode,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms)
{
  if ((mode != COMM_MODE_UART) && (mode != COMM_MODE_CAN))
  {
    return HAL_ERROR;
  }

  return UART_Comm_SendCommandFrame(CMD_MODE_SWITCH, mode, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdSetSendTime(uint32_t send_time_ms,
                                           UART_Comm_Ack_t *ack,
                                           uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_SEND_TIME,
                                    (uint8_t)(send_time_ms & 0xFFU),
                                    (uint8_t)((send_time_ms >> 8) & 0xFFU),
                                    (uint8_t)((send_time_ms >> 16) & 0xFFU),
                                    (uint8_t)((send_time_ms >> 24) & 0xFFU),
                                    ack,
                                    timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdSetImuTemp(uint8_t enable,
                                          uint16_t target_cdeg,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_IMU_TEMP_CTRL,
                                    (enable != 0U) ? 1U : 0U,
                                    (uint8_t)(target_cdeg & 0xFFU),
                                    (uint8_t)((target_cdeg >> 8) & 0xFFU),
                                    0U,
                                    ack,
                                    timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdSetUart1Tx(uint8_t enable,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_UART1_FORCE_TX, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdSetPoseTest(uint8_t enable,
                                           UART_Comm_Ack_t *ack,
                                           uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_POSE_TEST, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef UART_Comm_CmdGetStatus(UART_Comm_Status_t *status,
                                         UART_Comm_Ack_t *ack,
                                         uint32_t timeout_ms)
{
  HAL_StatusTypeDef ret;

  ret = UART_Comm_SendCommandFrame(CMD_GET_STATUS, 0U, 0U, 0U, 0U, NULL, timeout_ms);
  if (ret != HAL_OK)
  {
    return ret;
  }

  ret = UART_Comm_ReadStatus(status, timeout_ms);
  if (ret != HAL_OK)
  {
    return ret;
  }

  if (ack != NULL)
  {
    ret = UART_Comm_ReadAck(ack, timeout_ms);
  }

  return ret;
}

HAL_StatusTypeDef UART_Comm_CmdRebootMcu(UART_Comm_Ack_t *ack,
                                         uint32_t timeout_ms)
{
  return UART_Comm_SendCommandFrame(CMD_MCU_REBOOT, 0U, 0U, 0U, 0U, ack, timeout_ms);
}
