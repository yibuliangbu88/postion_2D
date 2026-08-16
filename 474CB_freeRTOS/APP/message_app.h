#ifndef __MESSAGE_APP_H
#define __MESSAGE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32g4xx_hal.h"
#include "can.h"

/**
 * @brief 消息模块支持的对外通信模式。
 *
 * 说明：
 * 1. `UART` 表示默认从串口 1 对外发送数据；
 * 2. `CAN` 表示通过通信 CAN 总线发送控制应答和遥测数据；
 * 3. `USB` 表示通过 USB CDC 输出，同时允许通过 CAN/UART 触发模式切换。
 */
typedef enum
{
  MESSAGE_COMM_UART = 1U,
  MESSAGE_COMM_CAN  = 2U,
  MESSAGE_COMM_USB  = 3U
} message_comm_mode_t;

/**
 * @brief 命令请求的来源通道。
 *
 * 用于标记当前请求是从 USB、UART 还是 CAN 进入，
 * 便于后续决定 ACK 从哪一路返回，以及哪些命令允许跨链路执行。
 */
typedef enum
{
  MESSAGE_SRC_UART = 1U,
  MESSAGE_SRC_CAN  = 2U,
  MESSAGE_SRC_USB  = 3U
} message_comm_src_t;

/*
 * CAN 端口选择定义。
 * 用于区分 IMU 所在 CAN 口和对外通信使用的 CAN 口，
 * 便于在不同硬件接线下通过宏切换对应控制器。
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
 * 消息协议使用的标准 CAN 帧 ID。
 * `SWITCH_STDID` 用于模式切换命令；
 * `DATA_STDID` 用于常规数据帧和应答帧。
 */
#define MESSAGE_APP_CAN_SWITCH_STDID    (0x321U)
#define MESSAGE_APP_CAN_DATA_STDID      (0x322U)

/*
 * 周期发送时间配置，单位 ms。
 * 这些范围会同时用于 UART/CAN/USB 命令里的 SEND_TIME 参数校验。
 */
#define MESSAGE_APP_SEND_TIME_DEFAULT_MS  (100U)
#define MESSAGE_APP_SEND_TIME_MIN_MS      (1U)
#define MESSAGE_APP_SEND_TIME_MAX_MS      (60000U)

/* 软件版本字符串，会出现在状态查询与启动广播里。 */
#define MESSAGE_APP_SW_VERSION_STR        ("V1.0.0")

/* 获取上电加载出的启动通信模式。 */
message_comm_mode_t MessageApp_GetBootMode(void);

/* 获取当前正在生效的通信模式。 */
message_comm_mode_t MessageApp_GetActiveMode(void);

/* 获取当前周期发送时间，单位 ms。 */
uint32_t MessageApp_GetSendTimeMs(void);

/*
 * 获取总发送开关状态。
 * 返回值说明：
 * 1 表示允许发送遥测和 ACK；
 * 0 表示禁止主动发送数据。
 */
uint8_t MessageApp_GetTxEnable(void);

/* 获取当前软件版本字符串。 */
const char *MessageApp_GetSwVersion(void);

/* 初始化消息模块内部状态。 */
void MessageApp_Init(void);
void MessageApp_DefaultTask(void *argument);
void MessageApp_Task(void *argument);

/* 在主线程中处理待执行请求和周期发送逻辑。 */
void MessageApp_Process(void);

/*
 * 请求切换通信模式。
 * 注意：
 * 目标模式会成为新的当前有效模式，
 * 并影响后续数据帧默认从 UART/CAN 哪一路输出。
 */
void MessageApp_RequestMode(message_comm_mode_t target_mode, message_comm_src_t source);

/*
 * 设置下次启动生效的 SEND_TIME，单位 ms。
 * 内部会尝试写入 Flash，因此应放在线程上下文中调用，而不是 ISR 中直接调用。
 */
HAL_StatusTypeDef MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms);

/*
 * 设置总发送开关，并把结果持久化到 Flash。
 * 关闭后，消息模块会停止主动发送周期数据和大部分 ACK。
 */
HAL_StatusTypeDef MessageApp_SetTxEnable(uint8_t enable);

/*
 * 获取 UART1 强制发送开关。
 * 1 表示即使当前模式不是 UART，仍允许 UART1 输出调试/观测数据；
 * 0 表示关闭该旁路发送。
 */
uint8_t MessageApp_GetUart1AlwaysTxEnable(void);

/*
 * 设置 UART1 强制发送开关。
 * 该功能主要用于调试链路旁路输出。
 */
HAL_StatusTypeDef MessageApp_SetUart1AlwaysTxEnable(uint8_t enable);

/*
 * 获取位姿测试模式开关。
 * 位姿测试打开后，外部命令可以直接清零或注入 X/Y/Yaw 等位姿量。
 */
uint8_t MessageApp_GetPoseTestEnable(void);

/* 设置位姿测试模式开关。 */
HAL_StatusTypeDef MessageApp_SetPoseTestEnable(uint8_t enable);

/* 处理 UART 收到的一帧完整消息。 */
void MessageApp_OnUartRx(const uint8_t *data, uint16_t len);

/* 处理 USB 收到的一帧完整消息。 */
void MessageApp_OnUsbRx(const uint8_t *data, uint16_t len);

/* 处理 CAN 收到的一帧完整消息。 */
void MessageApp_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/*
 * 按指定模式发送一帧数据。
 * `mode` 决定走 UART / CAN / USB 哪条链路；
 * `can_std_id` 仅在 CAN 发送时作为标准帧 ID 使用。
 */
HAL_StatusTypeDef MessageApp_SendFrame(message_comm_mode_t mode,
                                       uint32_t can_std_id,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms);

/*
 * 按当前有效通信模式发送一帧数据。
 * 常用于回复 ACK 或发送当前周期观测数据。
 */
HAL_StatusTypeDef MessageApp_SendCurrentFrame(uint32_t can_std_id,
                                              const uint8_t *data,
                                              uint16_t len,
                                              uint32_t timeout_ms);

/*
 * UART 发送调试计数器。
 * 这些变量可以直接在 Watch 里观察，帮助判断：
 * 1. 是否真正发起过发送；
 * 2. 发送是否成功；
 * 3. 最近一次错误码是什么；
 * 4. 最近一次发送长度是多少。
 */
extern volatile uint32_t g_message_uart_tx_try_cnt;
extern volatile uint32_t g_message_uart_tx_ok_cnt;
extern volatile uint32_t g_message_uart_tx_fail_cnt;
extern volatile int32_t g_message_uart_tx_last_ret;
extern volatile uint16_t g_message_uart_tx_last_len;

/*
 * Flash 配置写入过程中的调试计数器。
 * 用于区分直接追加保存、日志重建写入以及最终失败次数。
 */
extern volatile uint32_t g_message_cfg_save_try_cnt;
extern volatile uint32_t g_message_cfg_save_direct_ok_cnt;
extern volatile uint32_t g_message_cfg_rebuild_try_cnt;
extern volatile uint32_t g_message_cfg_rebuild_ok_cnt;
extern volatile uint32_t g_message_cfg_save_fail_cnt;

extern volatile uint32_t g_message_task_heartbeat;
extern volatile uint32_t g_message_task_last_tick;
extern volatile uint32_t g_message_task_create_ok;
extern volatile uint32_t g_message_task_entry_cnt;
extern volatile uint32_t g_message_task_init_done;
extern volatile uint32_t g_rtos_malloc_fail_cnt;
extern volatile uint32_t g_rtos_stack_overflow_cnt;
extern volatile uint32_t g_rtos_stack_overflow_task;
extern volatile uint32_t g_rtos_heap_free_bytes;
extern volatile uint32_t g_rtos_heap_min_ever_free_bytes;
extern volatile uint32_t g_rtos_cpu_idle_permille;
extern volatile uint32_t g_rtos_cpu_load_permille;
extern volatile uint32_t g_rtos_idle_runtime_counter;
extern volatile uint32_t g_rtos_total_runtime_counter;
extern volatile uint32_t g_rtos_runtime_sample_tick;

#ifdef __cplusplus
}
#endif

#endif
