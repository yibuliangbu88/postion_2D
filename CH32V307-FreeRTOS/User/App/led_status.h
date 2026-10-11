#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 上电初始化阶段调用，LED 保持熄灭。 */
void LedStatus_Init(void);

/* 系统完成外设和任务初始化后调用，开始显示运行状态。 */
void LedStatus_Start(void);

/* LED 状态任务入口。 */
void LedStatus_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif
