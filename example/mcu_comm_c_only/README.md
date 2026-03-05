# mcu_comm_c_only (STM32 HAL风格，直接调用)

该目录仅保留单片机侧 CAN/UART 接口，调用方式参考 `dm_imu.c` 风格：

- `can_comm_api.c/.h`
- `uart_comm_api.c/.h`

## 1. 初始化一次

```c
#include "can_comm_api.h"
#include "uart_comm_api.h"

extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart1;

HAL_StatusTypeDef Comm_LinkInit(void)
{
  if (CAN_Comm_Init(&hcan2, 0x321U, 0x321U, 1U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (UART_Comm_Init(&huart1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}
```

## 2. 直接控制（示例）

```c
CAN_Comm_Ack_t can_ack;
UART_Comm_Ack_t uart_ack;

(void)CAN_Comm_CmdSetCommEnable(1U, &can_ack, 100U);
(void)UART_Comm_CmdSetCommEnable(1U, &uart_ack, 100U);

(void)CAN_Comm_CmdSetSendTime(100U, &can_ack, 100U);
(void)UART_Comm_CmdSetSendTime(100U, &uart_ack, 100U);

(void)CAN_Comm_CmdModeSwitch(COMM_MODE_UART, &can_ack, 100U);
(void)UART_Comm_CmdSetPoseTest(1U, &uart_ack, 100U);
```

## 3. 直接读状态（示例）

```c
CAN_Comm_Status_t can_st;
CAN_Comm_Ack_t can_ack;
if (CAN_Comm_CmdGetStatus(&can_st, &can_ack, 150U) == HAL_OK)
{
  /* use can_st */
}
```

```c
UART_Comm_Status_t uart_st;
UART_Comm_Ack_t uart_ack;
if (UART_Comm_CmdGetStatus(&uart_st, &uart_ack, 200U) == HAL_OK)
{
  /* use uart_st */
}
```

## 4. 说明

ROS 侧 USB 例程在 `example/ros_noetic_only`，本目录不再提供单片机 USB API。
