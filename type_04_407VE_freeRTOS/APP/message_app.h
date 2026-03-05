#ifndef __MESSAGE_APP_H
#define __MESSAGE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32f4xx_hal.h"

/**
 * @brief Communication mode used by message module.
 * @brief 消息模块使用的通信模式。
 */
typedef enum
{
  MESSAGE_COMM_UART = 1U,
  MESSAGE_COMM_CAN  = 2U,
  /* USB stays resident and is not part of mode switching.
     USB常驻，仅用于数据通道，不参与CAN/UART模式切换。 */
  MESSAGE_COMM_USB  = 3U
} message_comm_mode_t;

/**
 * @brief Source interface that submits a mode-switch request.
 * @brief 提交模式切换请求的来源接口。
 */
typedef enum
{
  MESSAGE_SRC_UART = 1U,
  MESSAGE_SRC_CAN  = 2U,
  MESSAGE_SRC_USB  = 3U
} message_comm_src_t;

/* CAN bus mapping macros.
   CAN通道映射宏定义。
   Change these two macros when hardware routing changes.
   硬件路由变化时，只需修改这两个宏。 */
#define MESSAGE_APP_CAN_PORT_CAN1       (1U)
#define MESSAGE_APP_CAN_PORT_CAN2       (2U)

#ifndef MESSAGE_APP_CAN_PORT_IMU
#define MESSAGE_APP_CAN_PORT_IMU        MESSAGE_APP_CAN_PORT_CAN1
#endif

#ifndef MESSAGE_APP_CAN_PORT_COMM
#define MESSAGE_APP_CAN_PORT_COMM       MESSAGE_APP_CAN_PORT_CAN2
#endif

/* CAN IDs kept by current protocol design.
   当前协议固定使用的CAN ID。 */
#define MESSAGE_APP_CAN_SWITCH_STDID  (0x321U)
#define MESSAGE_APP_CAN_DATA_STDID    (0x322U)

/* SEND_TIME range in milliseconds.
   SEND_TIME配置范围，单位毫秒。 */
#define MESSAGE_APP_SEND_TIME_DEFAULT_MS  (100U)
#define MESSAGE_APP_SEND_TIME_MIN_MS      (1U)
#define MESSAGE_APP_SEND_TIME_MAX_MS      (60000U)

/* Software version string for protocol/status report.
   协议/状态上报使用的软件版本字符串。 */
#define MESSAGE_APP_SW_VERSION_STR        ("V1.0.0")

/**
 * @brief Get boot target mode loaded from Flash configuration.
 * @brief 获取从Flash配置读取的“下次上电目标模式”。
 */
message_comm_mode_t MessageApp_GetBootMode(void);

/**
 * @brief Get current runtime mode effective in this boot.
 * @brief 获取当前上电周期内生效的运行模式。
 */
message_comm_mode_t MessageApp_GetActiveMode(void);

/**
 * @brief Get SEND_TIME effective in current boot, unit: ms.
 * @brief 获取本次上电生效的SEND_TIME，单位ms。
 */
uint32_t MessageApp_GetSendTimeMs(void);

/**
 * @brief Get periodic data-stream TX enable state.
 * @brief 获取周期数据流发送使能状态。
 * @retval 1 enabled, 0 disabled.
 * @retval 1表示开启，0表示关闭。
 */
uint8_t MessageApp_GetTxEnable(void);

/**
 * @brief Get software version string.
 * @brief 获取软件版本字符串。
 */
const char *MessageApp_GetSwVersion(void);

/**
 * @brief Initialize message module runtime context.
 * @brief 初始化消息模块运行时上下文。
 */
void MessageApp_Init(void);

/**
 * @brief Poll and process pending requests in task context.
 * @brief 在任务上下文轮询并处理挂起请求。
 */
void MessageApp_Process(void);

/**
 * @brief Request mode switch (saved for next boot, not immediate).
 * @brief 提交模式切换请求（保存为下次上电生效，不立即切换）。
 */
void MessageApp_RequestMode(message_comm_mode_t target_mode, message_comm_src_t source);

/**
 * @brief Persist SEND_TIME into Flash for next boot.
 * @brief 将SEND_TIME持久化到Flash，下次上电生效。
 * @note Call in task/thread context, not ISR.
 * @note 需在任务/线程上下文调用，不可在ISR中调用。
 * @retval HAL_OK on success.
 * @retval HAL_OK 表示成功。
 */
HAL_StatusTypeDef MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms);

/**
 * @brief Set periodic data-stream TX enable and persist to Flash.
 * @brief 设置周期数据流发送使能，并持久化到Flash。
 * @note Takes effect immediately and is retained across power cycles.
 * @note 当前上电周期立即生效，断电后仍保持。
 * @note This controls periodic telemetry only; command ACK still works.
 * @note 仅控制周期遥测数据，不影响命令应答通道。
 */
HAL_StatusTypeDef MessageApp_SetTxEnable(uint8_t enable);

/**
 * @brief Get UART1 force-periodic-TX enable state.
 * @brief 获取UART1强制周期发送使能状态。
 * @retval 1 enabled, 0 disabled.
 * @retval 1开启，0关闭。
 */
uint8_t MessageApp_GetUart1AlwaysTxEnable(void);

/**
 * @brief Set UART1 force-periodic-TX enable state immediately.
 * @brief 立即设置UART1强制周期发送使能。
 * @note When enabled, message task also sends telemetry to USART1
 *       even if current active mode is CAN.
 * @note 开启后，消息任务即使当前模式为CAN，也会额外向USART1发送周期遥测。
 */
HAL_StatusTypeDef MessageApp_SetUart1AlwaysTxEnable(uint8_t enable);

/**
 * @brief Get telemetry pose test mode switch.
 * @brief 获取遥测姿态测试模式开关（X/Y/Yaw自增发送）。
 * @retval 1 enabled, 0 disabled.
 */
uint8_t MessageApp_GetPoseTestEnable(void);

/**
 * @brief Enable/disable telemetry pose test mode immediately.
 * @brief 立即开关遥测姿态测试模式（X/Y/Yaw自增发送）。
 * @param enable 0: disable, non-zero: enable.
 */
HAL_StatusTypeDef MessageApp_SetPoseTestEnable(uint8_t enable);

/**
 * @brief Feed UART RX payload to parser.
 * @brief 将UART接收数据送入解析器。
 */
void MessageApp_OnUartRx(const uint8_t *data, uint16_t len);

/**
 * @brief Feed USB RX payload to parser.
 * @brief 将USB接收数据送入解析器。
 */
void MessageApp_OnUsbRx(const uint8_t *data, uint16_t len);

/**
 * @brief Feed CAN RX frame to parser.
 * @brief 将CAN接收帧送入解析器。
 */
void MessageApp_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/**
 * @brief Send frame through specified interface.
 * @brief 通过指定接口发送数据帧。
 */
HAL_StatusTypeDef MessageApp_SendFrame(message_comm_mode_t mode,
                                       uint32_t can_std_id,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms);

/**
 * @brief Send frame through current active mode.
 * @brief 通过当前生效模式发送数据帧。
 */
HAL_StatusTypeDef MessageApp_SendCurrentFrame(uint32_t can_std_id,
                                              const uint8_t *data,
                                              uint16_t len,
                                              uint32_t timeout_ms);

/**
 * @brief UART TX debug counters (for debugger watch window).
 * @brief UART发送调试计数（用于调试器Watch窗口）。
 */
extern volatile uint32_t g_message_uart_tx_try_cnt;
extern volatile uint32_t g_message_uart_tx_ok_cnt;
extern volatile uint32_t g_message_uart_tx_fail_cnt;
extern volatile int32_t g_message_uart_tx_last_ret;
extern volatile uint16_t g_message_uart_tx_last_len;

/* Flash config save diagnostic counters (for debugger watch). */
extern volatile uint32_t g_message_cfg_save_try_cnt;
extern volatile uint32_t g_message_cfg_save_direct_ok_cnt;
extern volatile uint32_t g_message_cfg_rebuild_try_cnt;
extern volatile uint32_t g_message_cfg_rebuild_ok_cnt;
extern volatile uint32_t g_message_cfg_save_fail_cnt;

#ifdef __cplusplus
}
#endif

#endif
