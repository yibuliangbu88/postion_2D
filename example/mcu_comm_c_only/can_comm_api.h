#ifndef CAN_COMM_API_H
#define CAN_COMM_API_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define COMM_MODE_UART              (1U)
#define COMM_MODE_CAN               (2U)

typedef struct
{
  CAN_HandleTypeDef *hcan;
  uint32_t tx_std_id;
  uint32_t rx_std_id;
  uint8_t use_sw_filter;
} CAN_Comm_Handle_t;

typedef struct
{
  uint8_t cmd;
  uint8_t status;
  uint8_t arg;
  uint32_t value;
} CAN_Comm_Ack_t;

typedef struct
{
  uint8_t comm_enable;
  uint8_t mode_run;
  uint8_t mode_boot;
  uint16_t send_cur_ms;
  uint8_t imu_temp_enable;
  uint16_t imu_temp_cdeg;
} CAN_Comm_Status_t;

HAL_StatusTypeDef CAN_Comm_Init(CAN_HandleTypeDef *hcan,
                                uint32_t tx_std_id,
                                uint32_t rx_std_id,
                                uint8_t use_sw_filter);

HAL_StatusTypeDef CAN_Comm_SendRaw(uint32_t std_id,
                                   const uint8_t *data,
                                   uint8_t len,
                                   uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_ReceiveRaw(uint32_t expected_std_id,
                                      uint8_t *data,
                                      uint8_t *len,
                                      uint32_t timeout_ms,
                                      uint32_t *actual_std_id);

HAL_StatusTypeDef CAN_Comm_ReadAck(CAN_Comm_Ack_t *ack,
                                   uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_ReadStatus(CAN_Comm_Status_t *status,
                                      uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdSetCommEnable(uint8_t enable,
                                            CAN_Comm_Ack_t *ack,
                                            uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdModeSwitch(uint8_t mode,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdSetSendTime(uint32_t send_time_ms,
                                          CAN_Comm_Ack_t *ack,
                                          uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdSetImuTemp(uint8_t enable,
                                         uint16_t target_cdeg,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdSetUart1Tx(uint8_t enable,
                                         CAN_Comm_Ack_t *ack,
                                         uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdSetPoseTest(uint8_t enable,
                                          CAN_Comm_Ack_t *ack,
                                          uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdGetStatus(CAN_Comm_Status_t *status,
                                        CAN_Comm_Ack_t *ack,
                                        uint32_t timeout_ms);

HAL_StatusTypeDef CAN_Comm_CmdRebootMcu(CAN_Comm_Ack_t *ack,
                                        uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* CAN_COMM_API_H */
