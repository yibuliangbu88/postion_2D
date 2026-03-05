#ifndef UART_COMM_API_H
#define UART_COMM_API_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define COMM_MODE_UART              (1U)
#define COMM_MODE_CAN               (2U)

typedef struct
{
  UART_HandleTypeDef *huart;
} UART_Comm_Handle_t;

typedef struct
{
  uint8_t cmd;
  uint8_t status;
  uint8_t arg;
  uint32_t value;
} UART_Comm_Ack_t;

typedef struct
{
  uint8_t comm_enable;
  uint8_t mode_run;
  uint8_t mode_boot;
  uint32_t send_cur_ms;
  uint32_t send_boot_ms;
  uint8_t imu_temp_enable;
  uint16_t imu_temp_cdeg;
  uint8_t uart1_tx_enable;
  uint8_t pose_test_enable;
  char version[16];
} UART_Comm_Status_t;

HAL_StatusTypeDef UART_Comm_Init(UART_HandleTypeDef *huart);

HAL_StatusTypeDef UART_Comm_SendRaw(const uint8_t *data,
                                    uint16_t len,
                                    uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_ReceiveRaw(uint8_t *data,
                                       uint16_t max_len,
                                       uint16_t *rx_len,
                                       uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_ReadAck(UART_Comm_Ack_t *ack,
                                    uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_ReadStatus(UART_Comm_Status_t *status,
                                       uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdSetCommEnable(uint8_t enable,
                                             UART_Comm_Ack_t *ack,
                                             uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdModeSwitch(uint8_t mode,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdSetSendTime(uint32_t send_time_ms,
                                           UART_Comm_Ack_t *ack,
                                           uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdSetImuTemp(uint8_t enable,
                                          uint16_t target_cdeg,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdSetUart1Tx(uint8_t enable,
                                          UART_Comm_Ack_t *ack,
                                          uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdSetPoseTest(uint8_t enable,
                                           UART_Comm_Ack_t *ack,
                                           uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdGetStatus(UART_Comm_Status_t *status,
                                         UART_Comm_Ack_t *ack,
                                         uint32_t timeout_ms);

HAL_StatusTypeDef UART_Comm_CmdRebootMcu(UART_Comm_Ack_t *ack,
                                         uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* UART_COMM_API_H */
