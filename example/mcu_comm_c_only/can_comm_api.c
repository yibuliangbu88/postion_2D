#include "can_comm_api.h"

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
  CAN_Comm_Handle_t h;
  uint8_t is_init;
} CAN_Comm_Context_t;

static CAN_Comm_Context_t g_can_ctx = {0};

static void CAN_Comm_BuildCmdFrame(uint8_t cmd,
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

static HAL_StatusTypeDef CAN_Comm_ParseAck(const uint8_t *data,
                                           uint8_t len,
                                           CAN_Comm_Ack_t *ack)
{
  if ((data == NULL) || (ack == NULL) || (len != 8U))
  {
    return HAL_ERROR;
  }

  if ((data[0] != 0xA5U) || (data[7] != 0x5AU))
  {
    return HAL_ERROR;
  }

  ack->cmd = data[1];
  ack->status = data[2];
  ack->arg = data[3];
  ack->value = ((uint32_t)data[4]) |
               ((uint32_t)data[5] << 8) |
               ((uint32_t)data[6] << 16);
  return HAL_OK;
}

static HAL_StatusTypeDef CAN_Comm_ParseStatus(const uint8_t *data,
                                              uint8_t len,
                                              CAN_Comm_Status_t *status)
{
  if ((data == NULL) || (status == NULL) || (len != 8U))
  {
    return HAL_ERROR;
  }

  if (data[0] != 0x5AU)
  {
    return HAL_ERROR;
  }

  status->comm_enable = data[1];
  status->mode_run = data[2];
  status->mode_boot = data[3];
  status->send_cur_ms = (uint16_t)(((uint16_t)data[5] << 8) | data[4]);
  status->imu_temp_enable = data[6];
  status->imu_temp_cdeg = (uint16_t)data[7] * 100U;
  return HAL_OK;
}

HAL_StatusTypeDef CAN_Comm_Init(CAN_HandleTypeDef *hcan,
                                uint32_t tx_std_id,
                                uint32_t rx_std_id,
                                uint8_t use_sw_filter)
{
  if (hcan == NULL)
  {
    return HAL_ERROR;
  }

  g_can_ctx.h.hcan = hcan;
  g_can_ctx.h.tx_std_id = tx_std_id & 0x7FFU;
  g_can_ctx.h.rx_std_id = rx_std_id & 0x7FFU;
  g_can_ctx.h.use_sw_filter = (use_sw_filter != 0U) ? 1U : 0U;
  g_can_ctx.is_init = 1U;
  return HAL_OK;
}

HAL_StatusTypeDef CAN_Comm_SendRaw(uint32_t std_id,
                                   const uint8_t *data,
                                   uint8_t len,
                                   uint32_t timeout_ms)
{
  CAN_TxHeaderTypeDef tx_header;
  uint32_t tx_mailbox;
  uint32_t start_tick;

  if ((g_can_ctx.is_init == 0U) || (data == NULL) || (len == 0U) || (len > 8U))
  {
    return HAL_ERROR;
  }

  start_tick = HAL_GetTick();
  while (HAL_CAN_GetTxMailboxesFreeLevel(g_can_ctx.h.hcan) == 0U)
  {
    if ((HAL_GetTick() - start_tick) >= timeout_ms)
    {
      return HAL_TIMEOUT;
    }
  }

  memset(&tx_header, 0, sizeof(tx_header));
  tx_header.StdId = std_id & 0x7FFU;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = len;
  tx_header.TransmitGlobalTime = DISABLE;

  return HAL_CAN_AddTxMessage(g_can_ctx.h.hcan, &tx_header, (uint8_t *)data, &tx_mailbox);
}

HAL_StatusTypeDef CAN_Comm_ReceiveRaw(uint32_t expected_std_id,
                                      uint8_t *data,
                                      uint8_t *len,
                                      uint32_t timeout_ms,
                                      uint32_t *actual_std_id)
{
  CAN_RxHeaderTypeDef rx_header;
  HAL_StatusTypeDef ret;
  uint32_t start_tick;

  if ((g_can_ctx.is_init == 0U) || (data == NULL) || (len == NULL))
  {
    return HAL_ERROR;
  }

  *len = 0U;
  start_tick = HAL_GetTick();

  while ((HAL_GetTick() - start_tick) < timeout_ms)
  {
    if (HAL_CAN_GetRxFifoFillLevel(g_can_ctx.h.hcan, CAN_RX_FIFO0) == 0U)
    {
      continue;
    }

    ret = HAL_CAN_GetRxMessage(g_can_ctx.h.hcan, CAN_RX_FIFO0, &rx_header, data);
    if (ret != HAL_OK)
    {
      return ret;
    }

    if (rx_header.IDE != CAN_ID_STD)
    {
      continue;
    }

    if (((g_can_ctx.h.use_sw_filter != 0U) || (expected_std_id <= 0x7FFU)) &&
        ((rx_header.StdId & 0x7FFU) != (expected_std_id & 0x7FFU)))
    {
      continue;
    }

    *len = rx_header.DLC;
    if (actual_std_id != NULL)
    {
      *actual_std_id = rx_header.StdId & 0x7FFU;
    }
    return HAL_OK;
  }

  return HAL_TIMEOUT;
}

HAL_StatusTypeDef CAN_Comm_ReadAck(CAN_Comm_Ack_t *ack,
                                   uint32_t timeout_ms)
{
  uint8_t buf[8];
  uint8_t len;

  if (ack == NULL)
  {
    return HAL_ERROR;
  }

  while (CAN_Comm_ReceiveRaw(g_can_ctx.h.rx_std_id, buf, &len, timeout_ms, NULL) == HAL_OK)
  {
    if (CAN_Comm_ParseAck(buf, len, ack) == HAL_OK)
    {
      return HAL_OK;
    }
  }

  return HAL_TIMEOUT;
}

HAL_StatusTypeDef CAN_Comm_ReadStatus(CAN_Comm_Status_t *status,
                                      uint32_t timeout_ms)
{
  uint8_t buf[8];
  uint8_t len;

  if (status == NULL)
  {
    return HAL_ERROR;
  }

  while (CAN_Comm_ReceiveRaw(g_can_ctx.h.rx_std_id, buf, &len, timeout_ms, NULL) == HAL_OK)
  {
    if (CAN_Comm_ParseStatus(buf, len, status) == HAL_OK)
    {
      return HAL_OK;
    }
  }

  return HAL_TIMEOUT;
}

static HAL_StatusTypeDef CAN_Comm_SendCommandFrame(uint8_t cmd,
                                                    uint8_t d3,
                                                    uint8_t d4,
                                                    uint8_t d5,
                                                    uint8_t d6,
                                                    CAN_Comm_Ack_t *ack,
                                                    uint32_t timeout_ms)
{
  uint8_t frame[8];

  CAN_Comm_BuildCmdFrame(cmd, d3, d4, d5, d6, frame);
  if (CAN_Comm_SendRaw(g_can_ctx.h.tx_std_id, frame, sizeof(frame), timeout_ms) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (ack == NULL)
  {
    return HAL_OK;
  }

  return CAN_Comm_ReadAck(ack, timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdSetCommEnable(uint8_t enable,
                                            CAN_Comm_Ack_t *ack,
                                            uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_COMM_ENABLE, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdModeSwitch(uint8_t mode,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms)
{
  if ((mode != COMM_MODE_UART) && (mode != COMM_MODE_CAN))
  {
    return HAL_ERROR;
  }

  return CAN_Comm_SendCommandFrame(CMD_MODE_SWITCH, mode, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdSetSendTime(uint32_t send_time_ms,
                                          CAN_Comm_Ack_t *ack,
                                          uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_SEND_TIME,
                                   (uint8_t)(send_time_ms & 0xFFU),
                                   (uint8_t)((send_time_ms >> 8) & 0xFFU),
                                   (uint8_t)((send_time_ms >> 16) & 0xFFU),
                                   (uint8_t)((send_time_ms >> 24) & 0xFFU),
                                   ack,
                                   timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdSetImuTemp(uint8_t enable,
                                         uint16_t target_cdeg,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_IMU_TEMP_CTRL,
                                   (enable != 0U) ? 1U : 0U,
                                   (uint8_t)(target_cdeg & 0xFFU),
                                   (uint8_t)((target_cdeg >> 8) & 0xFFU),
                                   0U,
                                   ack,
                                   timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdSetUart1Tx(uint8_t enable,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_UART1_FORCE_TX, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdSetPoseTest(uint8_t enable,
                                          CAN_Comm_Ack_t *ack,
                                          uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_POSE_TEST, (enable != 0U) ? 1U : 0U, 0U, 0U, 0U, ack, timeout_ms);
}

HAL_StatusTypeDef CAN_Comm_CmdGetStatus(CAN_Comm_Status_t *status,
                                        CAN_Comm_Ack_t *ack,
                                        uint32_t timeout_ms)
{
  HAL_StatusTypeDef ret;
  uint32_t start_tick;
  uint8_t got_status;
  uint8_t got_ack;
  uint8_t buf[8];
  uint8_t len;

  if (status == NULL)
  {
    return HAL_ERROR;
  }

  ret = CAN_Comm_SendCommandFrame(CMD_GET_STATUS, 0U, 0U, 0U, 0U, NULL, timeout_ms);
  if (ret != HAL_OK)
  {
    return ret;
  }

  got_status = 0U;
  got_ack = (ack == NULL) ? 1U : 0U;
  start_tick = HAL_GetTick();

  while ((HAL_GetTick() - start_tick) < timeout_ms)
  {
    ret = CAN_Comm_ReceiveRaw(g_can_ctx.h.rx_std_id, buf, &len, 10U, NULL);
    if (ret != HAL_OK)
    {
      continue;
    }

    if ((got_status == 0U) && (CAN_Comm_ParseStatus(buf, len, status) == HAL_OK))
    {
      got_status = 1U;
      if (got_ack != 0U)
      {
        return HAL_OK;
      }
      continue;
    }

    if ((got_ack == 0U) && (CAN_Comm_ParseAck(buf, len, ack) == HAL_OK))
    {
      got_ack = 1U;
      if (got_status != 0U)
      {
        return HAL_OK;
      }
    }
  }

  return HAL_TIMEOUT;
}

HAL_StatusTypeDef CAN_Comm_CmdRebootMcu(CAN_Comm_Ack_t *ack,
                                        uint32_t timeout_ms)
{
  return CAN_Comm_SendCommandFrame(CMD_MCU_REBOOT, 0U, 0U, 0U, 0U, ack, timeout_ms);
}
