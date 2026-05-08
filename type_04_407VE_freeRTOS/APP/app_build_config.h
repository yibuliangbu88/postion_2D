#ifndef APP_BUILD_CONFIG_H
#define APP_BUILD_CONFIG_H

/*
 * 工程总开关配置文件??
 *
 * 使用方法??
 * 1. 这里放的是“编译期决定”的功能开关；
 * 2. 修改后需要重新编译下载才会生效；
 * 3. 这些开关主要用于快速切换调试路径、屏蔽缺失外设、启用虚拟传感器??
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
#define APP_I2C2_INIT_ENABLE                (1U)
#endif

#ifndef APP_I2C2_CLOCK_SPEED
#define APP_I2C2_CLOCK_SPEED              (50000U)
#endif

#ifndef APP_TOF_I2C_ADDR_7BIT
#define APP_TOF_I2C_ADDR_7BIT             (0x29U)
#endif

#ifndef APP_TOF_I2C_ADDR_7BIT_ALT1
#define APP_TOF_I2C_ADDR_7BIT_ALT1        (0x30U)
#endif

#ifndef APP_TOF_I2C_ADDR_7BIT_ALT2
#define APP_TOF_I2C_ADDR_7BIT_ALT2        (0x31U)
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
 * 兼容别名??
 * 当前工程已经接回实际 AS5048A 编码器，上层建议优先使用 APP_AS5048_xxx 宏??
 * 为了不破坏旧代码里保留的 APP_AS5047_xxx 名称，这里做一层映射??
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

/* Encoder frame: SPI2 -> Y, facing the chip counterclockwise is positive. */
#ifndef APP_ENCODE_SENSOR2_SIGN
#define APP_ENCODE_SENSOR2_SIGN             (-1.0f)
#endif

#ifndef APP_ENCODE_RAW_DEADBAND_CNT
/*
 * ?????
 * ?? 32 ?? 35mm ????? 2ms ?? 0.43mm ????
 * ??????? 0?
 */
#define APP_ENCODE_RAW_DEADBAND_CNT         (0)
#endif

#ifndef APP_ENCODE_MAX_STEP_CNT
/* Encoder-side per-cycle max valid delta count for spike rejection at 500Hz. */
#define APP_ENCODE_MAX_STEP_CNT            (4096)
#endif

#ifndef APP_ENCODE_ORTHOGONAL_MODEL_ENABLE
#define APP_ENCODE_ORTHOGONAL_MODEL_ENABLE  (1U)
#endif

#ifndef APP_ENCODE_WHEEL_DIAMETER_MM
#define APP_ENCODE_WHEEL_DIAMETER_MM        (70.0f)
#endif

#ifndef APP_ENCODE_WHEEL_RADIUS_ID1_MM
#define APP_ENCODE_WHEEL_RADIUS_ID1_MM      (APP_ENCODE_WHEEL_DIAMETER_MM * 0.5f)
#endif

#ifndef APP_ENCODE_WHEEL_RADIUS_ID2_MM
#define APP_ENCODE_WHEEL_RADIUS_ID2_MM      (APP_ENCODE_WHEEL_DIAMETER_MM * 0.5f)
#endif

#ifndef APP_ENCODE_WHEEL_ANGLE_DEG
#define APP_ENCODE_WHEEL_ANGLE_DEG          (90.0f)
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
 * ?????
 * ???????
 * ??????????
 */
#define APP_ENCODE_STATIC_LOCK_CNT          (3)
#endif

#ifndef APP_ENCODE_STATIC_LOCK_CONFIRM
/* ???????500Hz ? 8 ??? 16ms? */
#define APP_ENCODE_STATIC_LOCK_CONFIRM      (4U)
#endif

#ifndef APP_ENCODE_STATIC_UNLOCK_CNT
/*
 * ?????
 * ?? 160 ?????
 */
#define APP_ENCODE_STATIC_UNLOCK_CNT        (1)
#endif

#ifndef APP_ENCODE_STATIC_UNLOCK_CONFIRM
/* ??????? */
#define APP_ENCODE_STATIC_UNLOCK_CONFIRM    (1U)
#endif

#ifndef APP_ENCODER_TEXT_DEBUG_ENABLE
#define APP_ENCODER_TEXT_DEBUG_ENABLE       (0U)
#endif

#ifndef APP_IMU_TEXT_DEBUG_ENABLE
#define APP_IMU_TEXT_DEBUG_ENABLE           (0U)
#endif

#ifndef APP_IMU_BODY_X_SIGN
#define APP_IMU_BODY_X_SIGN                 (-1.0f)
#endif

#ifndef APP_IMU_BODY_Y_SIGN
#define APP_IMU_BODY_Y_SIGN                 (-1.0f)
#endif

#ifndef APP_IMU_BODY_Z_SIGN
#define APP_IMU_BODY_Z_SIGN                 (+1.0f)
#endif
#ifndef APP_INSTALL_PLANE_DETECT_ENABLE
#define APP_INSTALL_PLANE_DETECT_ENABLE     (1U)
#endif

#ifndef APP_INSTALL_PLANE_WARN_DEG
#define APP_INSTALL_PLANE_WARN_DEG          (7.0f)
#endif

#ifndef APP_INSTALL_PLANE_RELEASE_DEG
#define APP_INSTALL_PLANE_RELEASE_DEG       (5.0f)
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
 * 使用真实 AS5048A 编码器时，请??APP_VIRTUAL_SENSOR_ENABLE 改为 0??
 * 否则编码器应用层会继续使用虚拟角度快照，真实 SPI 读数不会进入融合链路??
 */

/*
 * ?????
 * 1. X/Y ????Σ?????λ??
 * 2. MIN_VEL / MIN_DELTA ???ж?????
 * 3. ACC_BASE / ACC_SCALE / ACC_MAX ??????????
 * 4. VEL_SCALE ??????????
 * 5. CONFIRM / RELEASE ???????
 */
#ifndef APP_FUSION_MOVE_SPEED_TH_MMS
#define APP_FUSION_MOVE_SPEED_TH_MMS          (12.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_VEL_X_MMS
#define APP_FUSION_IMU_SLIP_MIN_VEL_X_MMS     (60.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_VEL_Y_MMS
#define APP_FUSION_IMU_SLIP_MIN_VEL_Y_MMS     (30.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_DELTA_X_MM
#define APP_FUSION_IMU_SLIP_MIN_DELTA_X_MM    (0.25f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_DELTA_Y_MM
#define APP_FUSION_IMU_SLIP_MIN_DELTA_Y_MM    (0.25f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_BASE_X_MPS2
#define APP_FUSION_IMU_SLIP_ACC_BASE_X_MPS2   (0.015f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_BASE_Y_MPS2
#define APP_FUSION_IMU_SLIP_ACC_BASE_Y_MPS2   (0.010f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_SCALE_X
#define APP_FUSION_IMU_SLIP_ACC_SCALE_X       (0.00030f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_SCALE_Y
#define APP_FUSION_IMU_SLIP_ACC_SCALE_Y       (0.00020f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_MAX_X_MPS2
#define APP_FUSION_IMU_SLIP_ACC_MAX_X_MPS2    (0.18f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_SCALE_X
#define APP_FUSION_IMU_SLIP_VEL_SCALE_X       (0.00040f)
#endif

#ifndef APP_FUSION_IMU_SLIP_ACC_MAX_Y_MPS2
#define APP_FUSION_IMU_SLIP_ACC_MAX_Y_MPS2    (0.12f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_SCALE_Y
#define APP_FUSION_IMU_SLIP_VEL_SCALE_Y       (0.00025f)
#endif

#ifndef APP_FUSION_IMU_SLIP_CONFIRM_CNT
#define APP_FUSION_IMU_SLIP_CONFIRM_CNT       (18U)
#endif

#ifndef APP_FUSION_IMU_SLIP_RELEASE_CNT
#define APP_FUSION_IMU_SLIP_RELEASE_CNT       (2U)
#endif

#ifndef APP_FUSION_IMU_SLIP_CONFIRM_X_CNT
#define APP_FUSION_IMU_SLIP_CONFIRM_X_CNT     (16U)
#endif

#ifndef APP_FUSION_IMU_SLIP_RELEASE_X_CNT
#define APP_FUSION_IMU_SLIP_RELEASE_X_CNT     (2U)
#endif

#ifndef APP_FUSION_IMU_SLIP_THRESHOLD_GAIN_X
#define APP_FUSION_IMU_SLIP_THRESHOLD_GAIN_X  (2.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_ACC_X_MMS2
#define APP_FUSION_IMU_SLIP_MIN_ACC_X_MMS2    (1200.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_MIN_ACC_Y_MMS2
#define APP_FUSION_IMU_SLIP_MIN_ACC_Y_MMS2    (1200.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_DIFF_X_MMS
#define APP_FUSION_IMU_SLIP_VEL_DIFF_X_MMS    (260.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_DIFF_Y_MMS
#define APP_FUSION_IMU_SLIP_VEL_DIFF_Y_MMS    (180.0f)
#endif

#ifndef APP_FUSION_IMU_VEL_COMPARE_SCALE_X
#define APP_FUSION_IMU_VEL_COMPARE_SCALE_X (1.00f)
#endif

#ifndef APP_FUSION_IMU_VEL_COMPARE_SCALE_Y
#define APP_FUSION_IMU_VEL_COMPARE_SCALE_Y (1.00f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_EPS_MMS
#define APP_FUSION_IMU_SLIP_VEL_RATIO_EPS_MMS (20.0f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_X
#define APP_FUSION_IMU_SLIP_VEL_RATIO_X     (0.60f)
#endif

#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_Y
#define APP_FUSION_IMU_SLIP_VEL_RATIO_Y     (0.45f)
#endif

#ifndef APP_FUSION_IMU_STATIC_ENC_X_MMS
#define APP_FUSION_IMU_STATIC_ENC_X_MMS     (8.0f)
#endif

#ifndef APP_FUSION_IMU_STATIC_ENC_Y_MMS
#define APP_FUSION_IMU_STATIC_ENC_Y_MMS     (8.0f)
#endif

#ifndef APP_FUSION_IMU_STATIC_VEL_X_MMS
#define APP_FUSION_IMU_STATIC_VEL_X_MMS     (8.0f)
#endif

#ifndef APP_FUSION_IMU_STATIC_VEL_Y_MMS
#define APP_FUSION_IMU_STATIC_VEL_Y_MMS     (8.0f)
#endif

#ifndef APP_FUSION_SLIP_ENC_VEL_LPF_ALPHA
#define APP_FUSION_SLIP_ENC_VEL_LPF_ALPHA   (0.20f)
#endif

#ifndef APP_FUSION_SLIP_IMU_VEL_LPF_ALPHA
#define APP_FUSION_SLIP_IMU_VEL_LPF_ALPHA   (0.12f)
#endif
#ifndef APP_FUSION_SLIP_BASELINE_LPF_ALPHA
#define APP_FUSION_SLIP_BASELINE_LPF_ALPHA  (0.02f)
#endif

#ifndef APP_FUSION_SLIP_SCORE_FULL_SCALE_MMS
#define APP_FUSION_SLIP_SCORE_FULL_SCALE_MMS (400.0f)
#endif

#ifndef APP_FUSION_ENCODER_WEIGHT_NORMAL
#define APP_FUSION_ENCODER_WEIGHT_NORMAL    (1.0f)
#endif

#ifndef APP_FUSION_ENCODER_WEIGHT_SLIP
#define APP_FUSION_ENCODER_WEIGHT_SLIP      (0.35f)
#endif
#ifndef APP_FUSION_HEIGHT_OFFSET_MM
#define APP_FUSION_HEIGHT_OFFSET_MM           (40.0f)
#endif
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












