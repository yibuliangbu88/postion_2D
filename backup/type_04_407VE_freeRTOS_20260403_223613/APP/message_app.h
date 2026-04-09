#ifndef __MESSAGE_APP_H
#define __MESSAGE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32f4xx_hal.h"

/**
 * @brief 消息模块当前使用的物理通信模式。
 *
 * 说明：
 * 1. `UART` 表示通过串口 1 进行主通信。
 * 2. `CAN` 表示通过通信 CAN 总线进行主通信。
 * 3. `USB` 常驻可用，但不参与 CAN/UART 的主模式切换。
 */
typedef enum
{
  MESSAGE_COMM_UART = 1U,
  MESSAGE_COMM_CAN  = 2U,
  MESSAGE_COMM_USB  = 3U
} message_comm_mode_t;

/**
 * @brief 控制命令的来源接口类型。
 *
 * 同一个命令可能来自 USB、UART 或 CAN，
 * 解析后需要按来源回 ACK，所以这里单独做了来源枚举。
 */
typedef enum
{
  MESSAGE_SRC_UART = 1U,
  MESSAGE_SRC_CAN  = 2U,
  MESSAGE_SRC_USB  = 3U
} message_comm_src_t;

/*
 * CAN 通道映射宏。
 * 当 IMU 所在 CAN 或对外通信 CAN 发生变化时，
 * 只需要改下面两个宏，不需要改上层业务逻辑。
 */
#define MESSAGE_APP_CAN_PORT_CAN1       (1U)
#define MESSAGE_APP_CAN_PORT_CAN2       (2U)

#ifndef MESSAGE_APP_CAN_PORT_IMU
#define MESSAGE_APP_CAN_PORT_IMU        MESSAGE_APP_CAN_PORT_CAN1
#endif

#ifndef MESSAGE_APP_CAN_PORT_COMM
#define MESSAGE_APP_CAN_PORT_COMM       MESSAGE_APP_CAN_PORT_CAN2
#endif

/*
 * 当前协议固定使用的 CAN 标准帧 ID。
 * `SWITCH_STDID` 用于控制命令，
 * `DATA_STDID` 用于状态和数据回传。
 */
#define MESSAGE_APP_CAN_SWITCH_STDID    (0x321U)
#define MESSAGE_APP_CAN_DATA_STDID      (0x322U)

/*
 * 周期发送时间配置，单位 ms。
 * 这些宏用于串口/CAN/USB 控制命令中的 SEND_TIME 参数校验。
 */
#define MESSAGE_APP_SEND_TIME_DEFAULT_MS  (100U)
#define MESSAGE_APP_SEND_TIME_MIN_MS      (1U)
#define MESSAGE_APP_SEND_TIME_MAX_MS      (60000U)

/* 软件版本字符串，会用于状态上报和上电参数广播。 */
#define MESSAGE_APP_SW_VERSION_STR        ("V1.0.0")

/* 读取下次上电要生效的目标通信模式。 */
message_comm_mode_t MessageApp_GetBootMode(void);

/* 读取当前这次上电已经生效的运行模式。 */
message_comm_mode_t MessageApp_GetActiveMode(void);

/* 读取当前周期数据发送间隔，单位 ms。 */
uint32_t MessageApp_GetSendTimeMs(void);

/*
 * 读取周期数据总开关。
 * 返回值：
 * 1 表示允许发送周期遥测数据；
 * 0 表示关闭周期遥测数据。
 */
uint8_t MessageApp_GetTxEnable(void);

/* 读取当前软件版本字符串。 */
const char *MessageApp_GetSwVersion(void);

/* 初始化消息模块运行时上下文。 */
void MessageApp_Init(void);

/* 在任务上下文中轮询并处理已经入队的控制请求。 */
void MessageApp_Process(void);

/*
 * 提交通信模式切换请求。
 * 注意：
 * 这里保存的是“下次上电生效”的模式，
 * 不会在当前运行周期中立刻把 UART/CAN 切过去。
 */
void MessageApp_RequestMode(message_comm_mode_t target_mode, message_comm_src_t source);

/*
 * 设置下次上电生效的 SEND_TIME，单位 ms。
 * 该函数会写入 Flash，所以必须在任务上下文调用，不能在 ISR 中直接调用。
 */
HAL_StatusTypeDef MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms);

/*
 * 设置周期数据发送总开关，并立即写入 Flash。
 * 注意：这里只影响周期上报，不影响命令 ACK 的回复通道。
 */
HAL_StatusTypeDef MessageApp_SetTxEnable(uint8_t enable);

/*
 * 读取 UART1 强制周期发送开关。
 * 1 表示即使当前模式不是 UART，也额外向 UART1 发周期数据。
 * 0 表示不额外发送。
 */
uint8_t MessageApp_GetUart1AlwaysTxEnable(void);

/*
 * 立即设置 UART1 强制周期发送开关。
 * 常用于调试串口链路是否畅通。
 */
HAL_StatusTypeDef MessageApp_SetUart1AlwaysTxEnable(uint8_t enable);

/*
 * 读取位姿测试模式开关。
 * 位姿测试模式打开后，系统会用测试用的 X/Y/Yaw 自增数据做对外发送。
 */
uint8_t MessageApp_GetPoseTestEnable(void);

/* 设置位姿测试模式开关。 */
HAL_StatusTypeDef MessageApp_SetPoseTestEnable(uint8_t enable);

/* 将 UART 接收到的数据交给消息模块解析。 */
void MessageApp_OnUartRx(const uint8_t *data, uint16_t len);

/* 将 USB 接收到的数据交给消息模块解析。 */
void MessageApp_OnUsbRx(const uint8_t *data, uint16_t len);

/* 将 CAN 接收到的一帧数据交给消息模块解析。 */
void MessageApp_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/*
 * 按指定接口主动发送一帧数据。
 * `mode` 决定从 UART / CAN / USB 哪个通道发出去。
 * `can_std_id` 仅在 CAN 模式下有意义。
 */
HAL_StatusTypeDef MessageApp_SendFrame(message_comm_mode_t mode,
                                       uint32_t can_std_id,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms);

/*
 * 按当前已经生效的主通信模式发送一帧数据。
 * 常用于统一的状态上报和 ACK 回传。
 */
HAL_StatusTypeDef MessageApp_SendCurrentFrame(uint32_t can_std_id,
                                              const uint8_t *data,
                                              uint16_t len,
                                              uint32_t timeout_ms);

/*
 * UART 发送调试计数器。
 * 这些变量建议直接加入 Watch，便于判断：
 * 1. 是否尝试过发送；
 * 2. 实际是否发送成功；
 * 3. 最近一次失败返回值是什么；
 * 4. 最近一次准备发送的长度是多少。
 */
extern volatile uint32_t g_message_uart_tx_try_cnt;
extern volatile uint32_t g_message_uart_tx_ok_cnt;
extern volatile uint32_t g_message_uart_tx_fail_cnt;
extern volatile int32_t g_message_uart_tx_last_ret;
extern volatile uint16_t g_message_uart_tx_last_len;

/*
 * Flash 配置保存过程中的诊断计数器。
 * 主要用于排查参数掉电保存、日志区重建、写入失败等问题。
 */
extern volatile uint32_t g_message_cfg_save_try_cnt;
extern volatile uint32_t g_message_cfg_save_direct_ok_cnt;
extern volatile uint32_t g_message_cfg_rebuild_try_cnt;
extern volatile uint32_t g_message_cfg_rebuild_ok_cnt;
extern volatile uint32_t g_message_cfg_save_fail_cnt;

#ifdef __cplusplus
}
#endif

#endif
