#ifndef __MESSAGE_APP_H
#define __MESSAGE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "app_platform.h"


/* UART is the only external communication transport. */
#define MESSAGE_COMM_UART              (1U)

typedef enum
{
  MESSAGE_SRC_UART = 1U
} message_comm_src_t;

#define MESSAGE_APP_SEND_TIME_DEFAULT_MS  (100U)
#define MESSAGE_APP_SEND_TIME_MIN_MS      (1U)
#define MESSAGE_APP_SEND_TIME_MAX_MS      (60000U)
#define MESSAGE_APP_SW_VERSION_STR         ("V1.0.0")

uint32_t MessageApp_GetSendTimeMs(void);
uint8_t MessageApp_GetTxEnable(void);
const char *MessageApp_GetSwVersion(void);

void MessageApp_Init(void);
void MessageApp_DefaultTask(void *argument);
void MessageApp_Task(void *argument);
void MessageApp_Process(void);

/* Persistent setters update runtime state only after Flash commit succeeds. */
app_status_t MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms);
app_status_t MessageApp_SetTxEnable(uint8_t enable);
uint8_t MessageApp_GetUart1AlwaysTxEnable(void);
app_status_t MessageApp_SetUart1AlwaysTxEnable(uint8_t enable);
uint8_t MessageApp_GetPoseTestEnable(void);
app_status_t MessageApp_SetPoseTestEnable(uint8_t enable);

/* Feed complete UART receive chunks into the V2 binary parser. */
void MessageApp_OnUartRx(const uint8_t *data, uint16_t len);

/* UART transmission and Flash persistence diagnostics. */
extern volatile uint32_t g_message_uart_tx_try_cnt;
extern volatile uint32_t g_message_uart_tx_ok_cnt;
extern volatile uint32_t g_message_uart_tx_fail_cnt;
extern volatile int32_t g_message_uart_tx_last_ret;
extern volatile uint16_t g_message_uart_tx_last_len;

/*
 * Flash ����д������еĵ��Լ�������
 * ��������ֱ��׷�ӱ��桢��־�ؽ�д���Լ�����ʧ�ܴ�����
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
