#ifndef APP_BUILD_CONFIG_H
#define APP_BUILD_CONFIG_H

/*
 * Build mode switch (single switch):
 * - APP_BUILD_DEBUG: enable debug logs/printf output.
 * - APP_BUILD_RELEASE: disable debug logs/printf output.
 *
 * 构建模式单开关：
 * - APP_BUILD_DEBUG：开启调试日志/printf输出。
 * - APP_BUILD_RELEASE：关闭调试日志/printf输出。
 */
#define APP_BUILD_DEBUG     (1U)
#define APP_BUILD_RELEASE   (0U)

#ifndef APP_BUILD_MODE
#define APP_BUILD_MODE      APP_BUILD_DEBUG
#endif

#if (APP_BUILD_MODE == APP_BUILD_DEBUG)
#define APP_LOG_ENABLE      (1U)
#else
#define APP_LOG_ENABLE      (0U)
#endif


/* Early sensor init switch in main.c (before RTOS start).
 * 1: enable legacy pre-RTOS sensor init.
 * 0: disable to avoid blocking boot when sensors are absent.
 */
#ifndef APP_EARLY_SENSOR_INIT_ENABLE
#define APP_EARLY_SENSOR_INIT_ENABLE    (0U)
#endif


/* LiDAR task switch in RTOS.
 * 1: enable lidar task.
 * 0: disable lidar task (recommended when TOF sensor is absent).
 */
#ifndef APP_LIDAR_TASK_ENABLE
#define APP_LIDAR_TASK_ENABLE         (0U)
#endif

/* I2C2 peripheral init switch in main.c.
 * 1: enable MX_I2C2_Init().
 * 0: disable I2C2 init temporarily to avoid impacting communication.
 */
#ifndef APP_I2C2_INIT_ENABLE
#define APP_I2C2_INIT_ENABLE          (0U)
#endif
#endif /* APP_BUILD_CONFIG_H */




