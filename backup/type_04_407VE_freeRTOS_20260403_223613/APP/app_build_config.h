#ifndef APP_BUILD_CONFIG_H
#define APP_BUILD_CONFIG_H

/*
 * 工程总开关配置文件�?
 *
 * 使用方法�?
 * 1. 这里放的是“编译期决定”的功能开关；
 * 2. 修改后需要重新编译下载才会生效；
 * 3. 这些开关主要用于快速切换调试路径、屏蔽缺失外设、启用虚拟传感器�?
 */

#define APP_BUILD_DEBUG                     (1U)
#define APP_BUILD_RELEASE                   (0U)

#ifndef APP_BUILD_MODE
#define APP_BUILD_MODE                      APP_BUILD_DEBUG
#endif

#if (APP_BUILD_MODE == APP_BUILD_DEBUG)
#define APP_LOG_ENABLE                      (1U)
#else
#define APP_LOG_ENABLE                      (0U)
#endif

#ifndef APP_EARLY_SENSOR_INIT_ENABLE
#define APP_EARLY_SENSOR_INIT_ENABLE        (1U)
#endif

#ifndef APP_LIDAR_TASK_ENABLE
#define APP_LIDAR_TASK_ENABLE               (1U)
#endif

#ifndef APP_I2C2_INIT_ENABLE
#define APP_I2C2_INIT_ENABLE                (0U)
#endif

#ifndef APP_CLOCK_FORCE_HSI
#define APP_CLOCK_FORCE_HSI                 (1U)
#endif

#ifndef APP_AS5048_ISR_DIAG_ENABLE
#define APP_AS5048_ISR_DIAG_ENABLE          (0U)
#endif

#ifndef APP_AS5048_ISR_DIAG_FREQ_HZ
#define APP_AS5048_ISR_DIAG_FREQ_HZ         (100U)
#endif

#ifndef APP_AS5047_SPI1_ENABLE
#define APP_AS5047_SPI1_ENABLE              (1U)
#endif

#ifndef APP_AS5047_SPI2_ENABLE
#define APP_AS5047_SPI2_ENABLE              (1U)
#endif

/*
 * 兼容别名�?
 * 当前工程已经接回实际 AS5048A 编码器，上层建议优先使用 APP_AS5048_xxx 宏�?
 * 为了不破坏旧代码里保留的 APP_AS5047_xxx 名称，这里做一层映射�?
 */
#ifndef APP_AS5048_SPI1_ENABLE
#define APP_AS5048_SPI1_ENABLE              APP_AS5047_SPI1_ENABLE
#endif

#ifndef APP_AS5048_SPI2_ENABLE
#define APP_AS5048_SPI2_ENABLE              APP_AS5047_SPI2_ENABLE
#endif

#ifndef APP_AS5047_SEND_BOOT_WORD_ENABLE
#define APP_AS5047_SEND_BOOT_WORD_ENABLE    (0U)
#endif

#ifndef APP_AS5047_BOOT_WORD
#define APP_AS5047_BOOT_WORD                (0x0001U)
#endif

#ifndef APP_AS5047_BOOT_SELF_TEST_ENABLE
#define APP_AS5047_BOOT_SELF_TEST_ENABLE    (0U)
#endif

#ifndef APP_AS5048_BOOT_SELF_TEST_ENABLE
#define APP_AS5048_BOOT_SELF_TEST_ENABLE    APP_AS5047_BOOT_SELF_TEST_ENABLE
#endif

#ifndef APP_AS5048_MAX_VALID_STEP_CNT
#define APP_AS5048_MAX_VALID_STEP_CNT       (4096)
#endif

/* Encoder frame: SPI1 -> X, facing the chip clockwise is positive. */
#ifndef APP_ENCODE_SENSOR1_SIGN
#define APP_ENCODE_SENSOR1_SIGN             (+1.0f)
#endif

/* Encoder frame: SPI2 -> Y, facing the chip clockwise is negative. */
#ifndef APP_ENCODE_SENSOR2_SIGN
#define APP_ENCODE_SENSOR2_SIGN             (-1.0f)
#endif

#ifndef APP_ENCODE_RAW_DEADBAND_CNT
/*
 * ??????????????????
 * ?? 32 ??? 35mm ???????????? 2ms ??? 0.43mm ??????????
 * ????????????????????? 0?
 */
#define APP_ENCODE_RAW_DEADBAND_CNT         (2)
#endif

#ifndef APP_ENCODE_ORTHOGONAL_MODEL_ENABLE
#define APP_ENCODE_ORTHOGONAL_MODEL_ENABLE  (1U)
#endif

/* Body frame keeps the same X/Y orientation after sensor sign mapping. */
#ifndef APP_ENCODE_BODY_X_SIGN
#define APP_ENCODE_BODY_X_SIGN              (+1.0f)
#endif

#ifndef APP_ENCODE_BODY_Y_SIGN
#define APP_ENCODE_BODY_Y_SIGN              (+1.0f)
#endif

#ifndef APP_ENCODE_STATIC_LOCK_CNT
/*
 * ?????????????????
 * ????????????????????????
 * ???????????????????????????????????
 */
#define APP_ENCODE_STATIC_LOCK_CNT          (3)
#endif

#ifndef APP_ENCODE_STATIC_LOCK_CONFIRM
/* ?????????????????????500Hz ? 8 ???? 16ms? */
#define APP_ENCODE_STATIC_LOCK_CONFIRM      (4U)
#endif

#ifndef APP_ENCODE_STATIC_UNLOCK_CNT
/*
 * ???????????????????
 * ?? 160 ???????????????????
 */
#define APP_ENCODE_STATIC_UNLOCK_CNT        (3)
#endif

#ifndef APP_ENCODE_STATIC_UNLOCK_CONFIRM
/* ????????????????????? */
#define APP_ENCODE_STATIC_UNLOCK_CONFIRM    (1U)
#endif

#ifndef APP_ENCODER_TEXT_DEBUG_ENABLE
#define APP_ENCODER_TEXT_DEBUG_ENABLE       (0U)
#endif

#ifndef APP_IMU_TEXT_DEBUG_ENABLE
#define APP_IMU_TEXT_DEBUG_ENABLE           (0U)
#endif

#ifndef APP_CAN_TEXT_DEBUG_ENABLE
#define APP_CAN_TEXT_DEBUG_ENABLE           (0U)
#endif

#ifndef APP_AS5047_SPI_PRESCALER
#define APP_AS5047_SPI_PRESCALER            SPI_BAUDRATEPRESCALER_256
#endif

#ifndef APP_AS5047_CS_GUARD_NOP_COUNT
#define APP_AS5047_CS_GUARD_NOP_COUNT       (256U)
#endif

#ifndef APP_AS5047_INTERFRAME_NOP_COUNT
#define APP_AS5047_INTERFRAME_NOP_COUNT     (512U)
#endif

#ifndef APP_AS5047_DISABLE_AUTO_ERRFL_CLEAR
#define APP_AS5047_DISABLE_AUTO_ERRFL_CLEAR (1U)
#endif

#ifndef APP_AS5047_PRIMARY_PHASE
#define APP_AS5047_PRIMARY_PHASE            SPI_PHASE_1EDGE
#endif

#ifndef APP_AS5047_PRIMARY_NOP_IS_READ
#define APP_AS5047_PRIMARY_NOP_IS_READ      (0U)
#endif

#ifndef APP_AS5047_COMPARE_ENABLE
#define APP_AS5047_COMPARE_ENABLE           (1U)
#endif

#ifndef APP_AS5047_COMPARE_PHASE
#define APP_AS5047_COMPARE_PHASE            SPI_PHASE_2EDGE
#endif

#ifndef APP_AS5047_COMPARE_NOP_IS_READ
#define APP_AS5047_COMPARE_NOP_IS_READ      (1U)
#endif

#ifndef APP_AS5047_USE_SOFT_SPI_DIAG
#define APP_AS5047_USE_SOFT_SPI_DIAG        (1U)
#endif

#ifndef APP_AS5047_SOFT_SPI_HALF_CYCLE_NOP
#define APP_AS5047_SOFT_SPI_HALF_CYCLE_NOP  (64U)
#endif

#ifndef APP_VIRTUAL_SENSOR_ENABLE
#define APP_VIRTUAL_SENSOR_ENABLE           (0U)
#endif

/*
 * 使用真实 AS5048A 编码器时，请�?APP_VIRTUAL_SENSOR_ENABLE 改为 0�?
 * 否则编码器应用层会继续使用虚拟角度快照，真实 SPI 读数不会进入融合链路�?
 */

#ifndef APP_VIRTUAL_VX_BASE_MMS
#define APP_VIRTUAL_VX_BASE_MMS             (180.0f)
#endif

#ifndef APP_VIRTUAL_VY_AMPL_MMS
#define APP_VIRTUAL_VY_AMPL_MMS             (90.0f)
#endif

#ifndef APP_VIRTUAL_VY_FREQ_HZ
#define APP_VIRTUAL_VY_FREQ_HZ              (0.35f)
#endif

#ifndef APP_VIRTUAL_YAW_RATE_DEG_S
#define APP_VIRTUAL_YAW_RATE_DEG_S          (18.0f)
#endif

#ifndef APP_VIRTUAL_SLIP_ENABLE
#define APP_VIRTUAL_SLIP_ENABLE             (1U)
#endif

#ifndef APP_VIRTUAL_SLIP_START_MS
#define APP_VIRTUAL_SLIP_START_MS           (4000U)
#endif

#ifndef APP_VIRTUAL_SLIP_END_MS
#define APP_VIRTUAL_SLIP_END_MS             (6500U)
#endif

#ifndef APP_VIRTUAL_SLIP_ENCODER_SCALE
#define APP_VIRTUAL_SLIP_ENCODER_SCALE      (0.55f)
#endif

#endif /* APP_BUILD_CONFIG_H */
