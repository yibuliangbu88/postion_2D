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
#define APP_EARLY_SENSOR_INIT_ENABLE    (1U)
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

/* High-rate AS5048 diagnostic sampling in timer ISR.
 * 1: enable TIM11 interrupt sampling path.
 * 0: disable ISR sampling and keep task-only sampling.
 */
#ifndef APP_AS5048_ISR_DIAG_ENABLE
#define APP_AS5048_ISR_DIAG_ENABLE     (0U)
#endif

/* Target sampling frequency for AS5048 ISR diagnostic path. */
#ifndef APP_AS5048_ISR_DIAG_FREQ_HZ
#define APP_AS5048_ISR_DIAG_FREQ_HZ    (100U)
#endif

/* AS5047P SPI channel enable switches.
 * 1: channel enabled
 * 0: channel disabled
 */
#ifndef APP_AS5047_SPI1_ENABLE
#define APP_AS5047_SPI1_ENABLE         (1U)
#endif
#ifndef APP_AS5047_SPI2_ENABLE
#define APP_AS5047_SPI2_ENABLE         (1U)
#endif

/* AS5047P boot command:
 * send one raw 16-bit word right after AS5048_init().
 * User requirement: send 0x0001 at power-on.
 */
#ifndef APP_AS5047_SEND_BOOT_WORD_ENABLE
#define APP_AS5047_SEND_BOOT_WORD_ENABLE  (0U)
#endif
#ifndef APP_AS5047_BOOT_WORD
#define APP_AS5047_BOOT_WORD              (0x0001U)
#endif

/* AS5047P boot self-test switch.
 * 1: run SPI/GPIO loopback self-test during boot.
 * 0: skip self-test and keep SPI in normal sensor-read state.
 */
#ifndef APP_AS5047_BOOT_SELF_TEST_ENABLE
#define APP_AS5047_BOOT_SELF_TEST_ENABLE  (0U)
#endif
#endif /* APP_BUILD_CONFIG_H */




