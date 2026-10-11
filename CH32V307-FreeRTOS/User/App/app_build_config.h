#ifndef APP_BUILD_CONFIG_H
#define APP_BUILD_CONFIG_H

/*
 * 工程总开关配置文件
 *
 * 说明：
 * 1. 本文件集中放置编译期生效的功能开关和默认参数；
 * 2. 修改后需要重新编译并下载程序，运行中的设备不会自动更新；
 * 3. 这里的参数主要用于快速切换调试路径、屏蔽缺失外设、修改传感器方向、
 *    调整编码器静止锁定、打滑检测和虚拟传感器行为等；
 * 4. 如果某个宏已经在编译命令或其他头文件中定义，这里使用 #ifndef 保留外部优先级。
 */

/* 调试模式标志：用于区分调试版与发布版。 */
#define APP_BUILD_DEBUG                     (1U)
#define APP_BUILD_RELEASE                   (0U)

/* 当前编译模式：
 * APP_BUILD_DEBUG  表示默认打开更多调试能力；
 * APP_BUILD_RELEASE 表示关闭大部分文本日志。
 */
#ifndef APP_BUILD_MODE
#define APP_BUILD_MODE                      APP_BUILD_DEBUG
#endif

/* 文本日志总开关：
 * 调试模式下默认打开，发布模式下默认关闭。
 * 该开关用于控制 message_app 等模块中的调试信息输出。
 */
#if (APP_BUILD_MODE == APP_BUILD_DEBUG)
#define APP_LOG_ENABLE                      (1U)
#else
#define APP_LOG_ENABLE                      (0U)
#endif
/* UART1 telemetry baud rate. Keep the host at the same 8N1 rate. */
#ifndef APP_MESSAGE_UART1_BAUDRATE
#define APP_MESSAGE_UART1_BAUDRATE          (921600U)
#endif

/* USART1 输出策略：
 * APP_MESSAGE_ASCII_HEARTBEAT_ENABLE 置 1 时会周期性输出 MSG LOOP 文本，
 * 只适合查任务是否还活着；正常接 VOFA 或二进制上位机时必须保持 0。
 * APP_MESSAGE_FORCE_TX_ENABLE 置 1 时忽略 Flash 里保存的发送开关，默认持续输出数据帧，
 * 避免旧参数把新工程的串口数据关掉。
 */
#ifndef APP_MESSAGE_ASCII_HEARTBEAT_ENABLE
#define APP_MESSAGE_ASCII_HEARTBEAT_ENABLE  (0U)
#endif

#ifndef APP_MESSAGE_FORCE_TX_ENABLE
#define APP_MESSAGE_FORCE_TX_ENABLE         (1U)
#endif

/* 是否在系统早期初始化阶段主动初始化传感器。
 * 置 1 时，上电后更早完成相关设备初始化；
 * 置 0 时，可用于排查初始化顺序问题。
 */
#ifndef APP_EARLY_SENSOR_INIT_ENABLE
#define APP_EARLY_SENSOR_INIT_ENABLE        (1U)
#endif

/* 是否启用激光测距任务。
 * 当 ToF 模块未安装、I2C 存在问题或只想验证主定位链路时，可临时关闭。
 */
#ifndef APP_LIDAR_TASK_ENABLE
#define APP_LIDAR_TASK_ENABLE               (0U)
#endif

/* 是否启用 I2C2 初始化。
 * 若 ToF 模块完全不用，或需要排查 I2C 总线对系统启动的影响，可关闭。
 */
#ifndef APP_I2C2_INIT_ENABLE
#define APP_I2C2_INIT_ENABLE                (0U)
#endif

/* I2C2 时钟速度，单位 Hz。
 * 该值决定 ToF 所在 I2C 总线的通信速率，过高可能导致不稳定，过低会降低刷新速度。
 */
#ifndef APP_I2C2_CLOCK_SPEED
#define APP_I2C2_CLOCK_SPEED                (50000U)
#endif

/* ToF 默认 7 位地址。
 * 通常 VL53L0X 默认地址为 0x29，若模块做过地址改写，可修改下面几个地址宏。
 */
#ifndef APP_TOF_I2C_ADDR_7BIT
#define APP_TOF_I2C_ADDR_7BIT               (0x29U)
#endif

/* ToF 备用地址 1。
 * 用于尝试兼容非默认地址模块或调试不同地址配置场景。
 */
#ifndef APP_TOF_I2C_ADDR_7BIT_ALT1
#define APP_TOF_I2C_ADDR_7BIT_ALT1          (0x30U)
#endif

/* ToF 备用地址 2。 */
#ifndef APP_TOF_I2C_ADDR_7BIT_ALT2
#define APP_TOF_I2C_ADDR_7BIT_ALT2          (0x31U)
#endif

/* 是否强制系统时钟走 HSI 路径。
 * 置 1 时更偏向使用内部时钟，适合在外部晶振不稳定或时钟链排查阶段使用；
 * 置 0 时按正常外部时钟配置工作。
 */
#ifndef APP_CLOCK_FORCE_HSI
#define APP_CLOCK_FORCE_HSI                 (1U)
#endif

/* 磁编码器芯片型号选择。
 * 1 = AS5048A，14bit，保持当前硬件默认；
 * 2 = MT6826S，15bit，下一版低成本高分辨率方案。
 */
#ifndef APP_MAG_ENCODER_TYPE_AS5048A
#define APP_MAG_ENCODER_TYPE_AS5048A        (1U)
#endif

#ifndef APP_MAG_ENCODER_TYPE_MT6826S
#define APP_MAG_ENCODER_TYPE_MT6826S        (2U)
#endif

#ifndef APP_MAG_ENCODER_TYPE
#define APP_MAG_ENCODER_TYPE                APP_MAG_ENCODER_TYPE_MT6826S
#endif

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
#define APP_MAG_ENCODER_CPR                 (32768)
#define APP_MAG_ENCODER_HALF_CPR            (16384)
#define APP_MAG_ENCODER_SPI_DATASIZE        SPI_DATASIZE_8BIT
#define APP_MAG_ENCODER_SPI_POLARITY        SPI_POLARITY_HIGH
#define APP_MAG_ENCODER_SPI_PHASE           SPI_PHASE_2EDGE
#define APP_MAG_ENCODER_SPI_PRESCALER       SPI_BAUDRATEPRESCALER_16
#else
#define APP_MAG_ENCODER_CPR                 (16384)
#define APP_MAG_ENCODER_HALF_CPR            (8192)
#define APP_MAG_ENCODER_SPI_DATASIZE        SPI_DATASIZE_16BIT
#define APP_MAG_ENCODER_SPI_POLARITY        SPI_POLARITY_LOW
#define APP_MAG_ENCODER_SPI_PHASE           SPI_PHASE_2EDGE
#define APP_MAG_ENCODER_SPI_PRESCALER       SPI_BAUDRATEPRESCALER_16
#endif
/* MT6826S uses a different CPR from AS5048A. Do not apply old Flash calibration by default. */
#ifndef APP_ENCODE_CAL_USE_DEFAULT
#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
#define APP_ENCODE_CAL_USE_DEFAULT          (0U)
#else
#define APP_ENCODE_CAL_USE_DEFAULT          (1U)
#endif
#endif/* 是否启用磁编码器中断诊断逻辑。
 * 该功能主要用于调试编码器读数节奏或外部诊断，不属于正常业务路径。
 */
#ifndef APP_MAG_ENCODER_ISR_DIAG_ENABLE
#define APP_MAG_ENCODER_ISR_DIAG_ENABLE     (0U)
#endif

/* 磁编码器中断诊断频率，单位 Hz。 */
#ifndef APP_MAG_ENCODER_ISR_DIAG_FREQ_HZ
#define APP_MAG_ENCODER_ISR_DIAG_FREQ_HZ    (100U)
#endif

/* 是否启用 SPI1 上的编码器。
 * 当前约定 SPI1 对应 X 向编码器。
 */
#ifndef APP_MAG_ENCODER_SPI1_ENABLE
#define APP_MAG_ENCODER_SPI1_ENABLE         (1U)
#endif

/* 是否启用 SPI2 上的编码器。
 * 当前约定 SPI2 对应 Y 向编码器。
 */
#ifndef APP_MAG_ENCODER_SPI2_ENABLE
#define APP_MAG_ENCODER_SPI2_ENABLE         (1U)
#endif

/*
 * 兼容别名说明：
 * 新代码统一使用 APP_MAG_ENCODER_xxx 命名；旧版本代码沿用 APP_AS5047/APP_AS5048 命名。
 * 为了不破坏历史代码，这里保留旧名到新名的映射。
 */
#ifndef APP_AS5048_ISR_DIAG_ENABLE
#define APP_AS5048_ISR_DIAG_ENABLE          APP_MAG_ENCODER_ISR_DIAG_ENABLE
#endif

#ifndef APP_AS5048_ISR_DIAG_FREQ_HZ
#define APP_AS5048_ISR_DIAG_FREQ_HZ         APP_MAG_ENCODER_ISR_DIAG_FREQ_HZ
#endif

#ifndef APP_AS5047_SPI1_ENABLE
#define APP_AS5047_SPI1_ENABLE              APP_MAG_ENCODER_SPI1_ENABLE
#endif

#ifndef APP_AS5047_SPI2_ENABLE
#define APP_AS5047_SPI2_ENABLE              APP_MAG_ENCODER_SPI2_ENABLE
#endif

#ifndef APP_AS5048_SPI1_ENABLE
#define APP_AS5048_SPI1_ENABLE              APP_MAG_ENCODER_SPI1_ENABLE
#endif

#ifndef APP_AS5048_SPI2_ENABLE
#define APP_AS5048_SPI2_ENABLE              APP_MAG_ENCODER_SPI2_ENABLE
#endif

/* 上电后是否向磁编码器发送启动字。
 * 一般保持关闭，仅在特定启动流程验证时使用。
 */
#ifndef APP_MAG_ENCODER_SEND_BOOT_WORD_ENABLE
#define APP_MAG_ENCODER_SEND_BOOT_WORD_ENABLE (0U)
#endif

/* 启动字内容。 */
#ifndef APP_MAG_ENCODER_BOOT_WORD
#define APP_MAG_ENCODER_BOOT_WORD           (0x0001U)
#endif

/* 是否在启动阶段执行编码器自检逻辑。 */
#ifndef APP_MAG_ENCODER_BOOT_SELF_TEST_ENABLE
#define APP_MAG_ENCODER_BOOT_SELF_TEST_ENABLE (0U)
#endif

/* 旧启动配置名兼容映射。 */
#ifndef APP_AS5047_SEND_BOOT_WORD_ENABLE
#define APP_AS5047_SEND_BOOT_WORD_ENABLE    APP_MAG_ENCODER_SEND_BOOT_WORD_ENABLE
#endif

#ifndef APP_AS5047_BOOT_WORD
#define APP_AS5047_BOOT_WORD                APP_MAG_ENCODER_BOOT_WORD
#endif

#ifndef APP_AS5047_BOOT_SELF_TEST_ENABLE
#define APP_AS5047_BOOT_SELF_TEST_ENABLE    APP_MAG_ENCODER_BOOT_SELF_TEST_ENABLE
#endif

#ifndef APP_AS5048_BOOT_SELF_TEST_ENABLE
#define APP_AS5048_BOOT_SELF_TEST_ENABLE    APP_MAG_ENCODER_BOOT_SELF_TEST_ENABLE
#endif

/* 磁编码器单周期最大合法计数步长。
 * 超过该值通常认为是尖峰、读错或回绕处理异常，不应直接参与位置积分。
 */
#ifndef APP_MAG_ENCODER_MAX_VALID_STEP_CNT
#define APP_MAG_ENCODER_MAX_VALID_STEP_CNT  (4096)
#endif

#ifndef APP_AS5048_MAX_VALID_STEP_CNT
#define APP_AS5048_MAX_VALID_STEP_CNT       APP_MAG_ENCODER_MAX_VALID_STEP_CNT
#endif
/* 编码器 1 的方向符号。
 * SPI1 -> X 向编码器，面对芯片顺时针为正时保持 +1.0f；
 * 若装配方向相反或极性颠倒，可改为 -1.0f。
 */
#ifndef APP_ENCODE_SENSOR1_SIGN
#define APP_ENCODE_SENSOR1_SIGN             (-1.0f)
#endif

/* 编码器 2 的方向符号。
 * SPI2 -> Y 向编码器，默认按当前装配关系取 -1.0f。
 */
#ifndef APP_ENCODE_SENSOR2_SIGN
#define APP_ENCODE_SENSOR2_SIGN             (-1.0f)
#endif

/*
 * 编码器原始死区计数阈值。
 * 含义：单个采样周期内若计数增量绝对值不超过该阈值，则直接置零。
 * 作用：抑制静止抖动、微小机械间隙和电噪声。
 * 影响：该值越大，越容易屏蔽低速、小行程真实运动；该值越小，越容易保留微小动作。
 */
#ifndef APP_ENCODE_RAW_DEADBAND_CNT
#define APP_ENCODE_RAW_DEADBAND_CNT         (0)
#endif

/* 编码器单周期最大有效步长。
 * 用于尖峰剔除。若单次增量超过该值，通常认为不是正常运动量。
 */
#ifndef APP_ENCODE_MAX_STEP_CNT
#define APP_ENCODE_MAX_STEP_CNT             (4096)
#endif

/* 是否启用正交建模。
 * 置 1 时，按正交里程结构计算机体系 X/Y 位移；
 * 置 0 时，可用于排查几何映射问题。
 */
#ifndef APP_ENCODE_ORTHOGONAL_MODEL_ENABLE
#define APP_ENCODE_ORTHOGONAL_MODEL_ENABLE  (1U)
#endif

/* 测量轮直径，单位 mm。 */
#ifndef APP_ENCODE_WHEEL_DIAMETER_MM
#define APP_ENCODE_WHEEL_DIAMETER_MM        (48.0f)
#endif

/* 编码器 1 对应测量轮半径，单位 mm。 */
#ifndef APP_ENCODE_WHEEL_RADIUS_ID1_MM
#define APP_ENCODE_WHEEL_RADIUS_ID1_MM      (APP_ENCODE_WHEEL_DIAMETER_MM * 0.5f)
#endif

/* 编码器 2 对应测量轮半径，单位 mm。 */
#ifndef APP_ENCODE_WHEEL_RADIUS_ID2_MM
#define APP_ENCODE_WHEEL_RADIUS_ID2_MM      (APP_ENCODE_WHEEL_DIAMETER_MM * 0.5f)
#endif

/* 两个正交测量方向之间的夹角，单位 deg。
 * 标准正交模型一般为 90 度。
 */
#ifndef APP_ENCODE_WHEEL_ANGLE_DEG
#define APP_ENCODE_WHEEL_ANGLE_DEG          (90.0f)
#endif

/* 机体系 X 向符号修正。
 * 编码器方向处理后，若最终机体系 X 向仍与实际定义相反，可在这里翻转。
 */
#ifndef APP_ENCODE_BODY_X_SIGN
#define APP_ENCODE_BODY_X_SIGN              (+1.0f)
#endif

/* 机体系 Y 向符号修正。 */
#ifndef APP_ENCODE_BODY_Y_SIGN
#define APP_ENCODE_BODY_Y_SIGN              (+1.0f)
#endif

/* ??????????????????
 * ? 1 ?????? T ???????????????????
 * ? 0 ???????????????????????
 */
#ifndef APP_ENCODE_STATIC_WINDOW_ENABLE
#define APP_ENCODE_STATIC_WINDOW_ENABLE     (1U)
#endif

/* ?????????????????????
 * ??????????? T ?????? T ?????????????????????
 */
#ifndef APP_ENCODE_STATIC_WINDOW_PERIOD_MAX
#define APP_ENCODE_STATIC_WINDOW_PERIOD_MAX (32U)
#endif

/* 短窗周期 T，单位为编码器任务周期。
 * 当前编码器任务周期为 1 ms，T=18 对应约 18 ms，与原 500 Hz 配置保持相同物理窗口长度。
 */
#ifndef APP_ENCODE_STATIC_WINDOW_PERIOD
#define APP_ENCODE_STATIC_WINDOW_PERIOD     (18U)
#endif

/* 窗口内有效增量次数判据的分母。
 * 静止条件为 active_count * divisor < T。1 kHz 下取 6，可保持原 500 Hz 配置的解锁速度门槛。
 * 数值越大，低速运动越容易解锁；数值越小，静止抖动抑制越强。
 */
#ifndef APP_ENCODE_STATIC_WINDOW_ACTIVE_DIVISOR
#define APP_ENCODE_STATIC_WINDOW_ACTIVE_DIVISOR (6U)
#endif

/* 窗口方向一致性阈值，单位为百分比。
 * 净位移占累计绝对位移的比例达到该值，才把连续非零样本视为单向运动。
 */
#ifndef APP_ENCODE_STATIC_WINDOW_DIRECTION_PERCENT
#define APP_ENCODE_STATIC_WINDOW_DIRECTION_PERCENT (60U)
#endif
#if (APP_ENCODE_STATIC_WINDOW_PERIOD > APP_ENCODE_STATIC_WINDOW_PERIOD_MAX)
#error APP_ENCODE_STATIC_WINDOW_PERIOD_must_not_exceed_MAX
#endif

#if (APP_ENCODE_STATIC_WINDOW_ACTIVE_DIVISOR == 0U)
#error APP_ENCODE_STATIC_WINDOW_ACTIVE_DIVISOR_must_be_nonzero
#endif

/* 窗口累计绝对位移阈值，单位 mm。
 * 累计位移达到该值时立即解除静止判定；减小该值会提高低速响应灵敏度。
 */
#ifndef APP_ENCODE_STATIC_WINDOW_DISP_MM
#define APP_ENCODE_STATIC_WINDOW_DISP_MM    (0.12f)
#endif

/*
 * 是否在静止窗口锁定时清零位置增量。
 * 0：静止窗口只用于输出静止状态，编码器位移仍然参与位置积分；
 * 1：保持旧行为，静止窗口锁定后清零位置增量。
 * 默认关闭，避免低速运动被误判为静止后导致位置不更新。
 */
#ifndef APP_ENCODE_STATIC_WINDOW_ZERO_POSITION_ENABLE
#define APP_ENCODE_STATIC_WINDOW_ZERO_POSITION_ENABLE (0U)
#endif

/* ?????????? APP_ENCODE_STATIC_WINDOW_ENABLE ? 0 ?????????? */

/*
 * 编码器静止锁定阈值，单位为计数。
 * 含义：当单次增量绝对值不超过该值时，当前样本会被视为“近似静止样本”。
 * 作用：为静止锁定状态机提供输入，抑制长时间静止时的小幅抖动累积。
 * 影响：该值越大，低速小行程越容易被当成静止。
 */
#ifndef APP_ENCODE_STATIC_LOCK_CNT
#define APP_ENCODE_STATIC_LOCK_CNT          (3)
#endif

/*
 * 静止锁定确认次数。
 * 含义：连续多少个“近似静止样本”后，系统才真正进入静止锁定状态。
 * 作用：避免单次偶然小增量就触发锁定。
 */
#ifndef APP_ENCODE_STATIC_LOCK_CONFIRM
#define APP_ENCODE_STATIC_LOCK_CONFIRM      (4U)
#endif

/*
 * 静止解锁阈值，单位为计数。
 * 含义：进入静止锁定后，只有当单次增量达到该阈值，才会被视为“重新运动样本”。
 * 影响：该值越大，系统从静止锁定中恢复越困难。
 */
#ifndef APP_ENCODE_STATIC_UNLOCK_CNT
#define APP_ENCODE_STATIC_UNLOCK_CNT        (1)
#endif

/*
 * 静止解锁确认次数。
 * 含义：连续多少个“重新运动样本”后，才真正退出静止锁定状态。
 */
#ifndef APP_ENCODE_STATIC_UNLOCK_CONFIRM
#define APP_ENCODE_STATIC_UNLOCK_CONFIRM    (3U)
#endif

/* 是否启用编码器文本调试输出。 */
#ifndef APP_ENCODER_TEXT_DEBUG_ENABLE
#define APP_ENCODER_TEXT_DEBUG_ENABLE       (1U)
#endif

/* 是否启用 IMU 文本调试输出。 */
#ifndef APP_IMU_TEXT_DEBUG_ENABLE
#define APP_IMU_TEXT_DEBUG_ENABLE           (0U)
#endif

/* IMU 机体系 X 向符号修正。 */
#ifndef APP_IMU_BODY_X_SIGN
#define APP_IMU_BODY_X_SIGN                 (-1.0f)
#endif

/* IMU 机体系 Y 向符号修正。 */
#ifndef APP_IMU_BODY_Y_SIGN
#define APP_IMU_BODY_Y_SIGN                 (-1.0f)
#endif

/* IMU 机体系 Z 向符号修正。 */
#ifndef APP_IMU_BODY_Z_SIGN
#define APP_IMU_BODY_Z_SIGN                 (+1.0f)
#endif

/* 是否启用 UART IMU 主动请求帧。
 * 当前 G4 迁移阶段的新 IMU 协议尚未固定，默认只保留 USART2 接收入口，
 * 不主动发送旧 DM-IMU 的 8 字节寄存器读取命令；后续如需兼容主动查询模式，可置 1。
 */
#ifndef APP_IMU_UART_ACTIVE_REQUEST_ENABLE
#define APP_IMU_UART_ACTIVE_REQUEST_ENABLE  (0U)
#endif

/* Enable MCU reboot command from UART/USB/CAN. Keep 0 during bring-up to avoid accidental reset loops. */
#ifndef APP_MESSAGE_MCU_REBOOT_ENABLE
#define APP_MESSAGE_MCU_REBOOT_ENABLE       (1U)
#endif
/* USART2 IMU 接收波特率。
 * 69 字节 IMU 帧按 1 kHz 输出时使用 921600、8N1，模块端必须同步设置。
 */
#ifndef APP_IMU_UART_BAUDRATE
#define APP_IMU_UART_BAUDRATE               (921600U)
#endif

/* 1: drain USART2 RX ring in IMU task; 0: keep RX interrupt only, skip IMU parsing. */
#ifndef APP_IMU_UART_TASK_DRAIN_ENABLE
#define APP_IMU_UART_TASK_DRAIN_ENABLE      (1U)
#endif

/* IMU task parses up to 128 bytes per cycle, enough for one 69-byte frame at 921600 baud. */
#ifndef APP_IMU_UART_TASK_DRAIN_MAX_BYTES
#define APP_IMU_UART_TASK_DRAIN_MAX_BYTES   (128U)
#endif

/* IMU processing task enable.
 * 0 keeps only USART2 RX binding and skips attitude/integration/slip processing.
 */
#ifndef APP_IMU_TASK_ENABLE
#define APP_IMU_TASK_ENABLE                 (1U)
#endif

/* 是否直接信任 IMU 数据源输出。
 * 置 1 时，IMU 任务仍然运行，但姿态角和加速度直接来自 IMU，不再做内部滤波和四元数兜底覆盖。
 */
#ifndef APP_IMU_TRUST_SOURCE_ENABLE
#define APP_IMU_TRUST_SOURCE_ENABLE         (1U)
#endif

/* 是否启用安装面检测。
 * 通过 IMU 姿态角判断当前安装面是否超出允许范围。
 */
#ifndef APP_INSTALL_PLANE_DETECT_ENABLE
#define APP_INSTALL_PLANE_DETECT_ENABLE     (1U)
#endif

/* 安装面告警阈值，单位 deg。
 * 超过该角度时，系统提示安装不平。
 */
#ifndef APP_INSTALL_PLANE_WARN_DEG
#define APP_INSTALL_PLANE_WARN_DEG          (7.0f)
#endif

/* 安装面告警释放阈值，单位 deg。
 * 低于该值时，安装面告警允许解除。
 */
#ifndef APP_INSTALL_PLANE_RELEASE_DEG
#define APP_INSTALL_PLANE_RELEASE_DEG       (5.0f)
#endif

/* 是否启用 FDCAN 运行链路。
 * 当前 G4 迁移阶段默认关闭，保留类型兼容和后续扩展入口。
 */
#ifndef APP_CAN_ENABLE
#define APP_CAN_ENABLE                      (0U)
#endif

/* 是否启用 CAN 文本调试输出。 */
#ifndef APP_CAN_TEXT_DEBUG_ENABLE
#define APP_CAN_TEXT_DEBUG_ENABLE           (0U)
#endif

/* AS5047/AS5048 SPI 分频设置。
 * 直接影响编码器 SPI 读数速度与时序裕量。
 */
#ifndef APP_AS5047_SPI_PRESCALER
#define APP_AS5047_SPI_PRESCALER            SPI_BAUDRATEPRESCALER_256
#endif

/* 片选保护空转次数。
 * 在拉低/拉高 CS 前后插入少量空操作，给器件时序留出缓冲。
 */
#ifndef APP_AS5047_CS_GUARD_NOP_COUNT
#define APP_AS5047_CS_GUARD_NOP_COUNT       (256U)
#endif

/* 帧间保护空转次数。 */
#ifndef APP_AS5047_INTERFRAME_NOP_COUNT
#define APP_AS5047_INTERFRAME_NOP_COUNT     (512U)
#endif

/* 是否关闭自动清 ERRFL 行为。
 * 置 1 时更保守，便于观察原始错误状态。
 */
#ifndef APP_AS5047_DISABLE_AUTO_ERRFL_CLEAR
#define APP_AS5047_DISABLE_AUTO_ERRFL_CLEAR (1U)
#endif

/* 主读路径使用的 SPI 相位。 */
#ifndef APP_AS5047_PRIMARY_PHASE
#define APP_AS5047_PRIMARY_PHASE            SPI_PHASE_1EDGE
#endif

/* 主读路径中的 NOP 帧是否视作读帧。 */
#ifndef APP_AS5047_PRIMARY_NOP_IS_READ
#define APP_AS5047_PRIMARY_NOP_IS_READ      (0U)
#endif

/* 是否启用对比读路径。
 * 可用于调试不同 SPI 相位、不同读法之间的一致性。
 */
#ifndef APP_AS5047_COMPARE_ENABLE
#define APP_AS5047_COMPARE_ENABLE           (1U)
#endif

/* 对比读路径使用的 SPI 相位。 */
#ifndef APP_AS5047_COMPARE_PHASE
#define APP_AS5047_COMPARE_PHASE            SPI_PHASE_2EDGE
#endif

/* 对比读路径中的 NOP 帧是否视作读帧。 */
#ifndef APP_AS5047_COMPARE_NOP_IS_READ
#define APP_AS5047_COMPARE_NOP_IS_READ      (1U)
#endif

/* 是否启用软 SPI 诊断路径。 */
#ifndef APP_AS5047_USE_SOFT_SPI_DIAG
#define APP_AS5047_USE_SOFT_SPI_DIAG        (1U)
#endif

/* 软 SPI 半周期空转次数，用于拉长模拟时钟周期。 */
#ifndef APP_AS5047_SOFT_SPI_HALF_CYCLE_NOP
#define APP_AS5047_SOFT_SPI_HALF_CYCLE_NOP  (64U)
#endif

/* 是否启用虚拟传感器模式。
 * 置 1 时，编码器/IMU 数据可由虚拟轨迹生成；
 * 置 0 时，系统使用真实硬件数据。
 */
#ifndef APP_VIRTUAL_SENSOR_ENABLE
#define APP_VIRTUAL_SENSOR_ENABLE           (0U)
#endif

/*
 * 使用真实 AS5048A 编码器时，请保持 APP_VIRTUAL_SENSOR_ENABLE 为 0。
 * 若仍然置 1，上层会继续使用虚拟角度快照，真实 SPI 读数不会进入融合链路。
 */

/*
 * 融合与打滑检测参数说明：
 * 1. MIN_VEL / MIN_DELTA 用于限制进入打滑判别的最小运动量；
 * 2. ACC_BASE / ACC_SCALE / ACC_MAX 用于根据运动强度构造自适应加速度阈值；
 * 3. VEL_SCALE 用于对 IMU 辅助速度比较量进行缩放；
 * 4. CONFIRM / RELEASE 用于控制打滑状态机的置位与释放速度；
 * 5. STATIC_ENC / STATIC_VEL 用于 IMU 静止判据与速度回拉相关逻辑。
 */

/* 融合层运动速度阈值，单位 mm/s。
 * 低于该值时，系统更倾向认为当前处于静止或微动状态。
 */
/* Encoder-window-only fusion mode.
 * 1: planar position uses only the encoder static-window output; IMU, slip and ToF do not scale or clamp it.
 * 0: restore the original IMU-assisted slip detection and fusion path.
 * IMU orientation remains passthrough telemetry and does not participate in planar position calculation.
 */
#ifndef APP_FUSION_ENCODER_WINDOW_ONLY_ENABLE
#define APP_FUSION_ENCODER_WINDOW_ONLY_ENABLE (1U)
#endif

#ifndef APP_FUSION_MOVE_SPEED_TH_MMS
#define APP_FUSION_MOVE_SPEED_TH_MMS        (12.0f)
#endif

/* X 向进入 IMU 打滑判别的最小编码器速度，单位 mm/s。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_VEL_X_MMS
#define APP_FUSION_IMU_SLIP_MIN_VEL_X_MMS   (8.0f)
#endif

/* Y 向进入 IMU 打滑判别的最小编码器速度，单位 mm/s。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_VEL_Y_MMS
#define APP_FUSION_IMU_SLIP_MIN_VEL_Y_MMS   (5.0f)
#endif

/* X 向进入 IMU 打滑判别的最小位移增量，单位 mm。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_DELTA_X_MM
#define APP_FUSION_IMU_SLIP_MIN_DELTA_X_MM  (0.25f)
#endif

/* Y 向进入 IMU 打滑判别的最小位移增量，单位 mm。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_DELTA_Y_MM
#define APP_FUSION_IMU_SLIP_MIN_DELTA_Y_MM  (0.25f)
#endif

/* X 向打滑判别的基础加速度阈值，单位 m/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_BASE_X_MPS2
#define APP_FUSION_IMU_SLIP_ACC_BASE_X_MPS2 (0.015f)
#endif

/* Y 向打滑判别的基础加速度阈值，单位 m/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_BASE_Y_MPS2
#define APP_FUSION_IMU_SLIP_ACC_BASE_Y_MPS2 (0.010f)
#endif

/* X 向打滑判别加速度缩放系数。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_SCALE_X
#define APP_FUSION_IMU_SLIP_ACC_SCALE_X     (0.00030f)
#endif

/* Y 向打滑判别加速度缩放系数。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_SCALE_Y
#define APP_FUSION_IMU_SLIP_ACC_SCALE_Y     (0.00020f)
#endif

/* X 向打滑判别允许的最大自适应加速度阈值，单位 m/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_MAX_X_MPS2
#define APP_FUSION_IMU_SLIP_ACC_MAX_X_MPS2  (0.18f)
#endif

/* X 向 IMU 辅助速度比较缩放系数。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_SCALE_X
#define APP_FUSION_IMU_SLIP_VEL_SCALE_X     (0.00040f)
#endif

/* Y 向打滑判别允许的最大自适应加速度阈值，单位 m/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_ACC_MAX_Y_MPS2
#define APP_FUSION_IMU_SLIP_ACC_MAX_Y_MPS2  (0.12f)
#endif

/* Y 向 IMU 辅助速度比较缩放系数。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_SCALE_Y
#define APP_FUSION_IMU_SLIP_VEL_SCALE_Y     (0.00025f)
#endif

/* Y 向打滑确认次数。数值越大，置位越慢，但抗误判能力更强。 */
#ifndef APP_FUSION_IMU_SLIP_CONFIRM_CNT
#define APP_FUSION_IMU_SLIP_CONFIRM_CNT     (6U)
#endif

/* Y 向打滑释放次数。 */
#ifndef APP_FUSION_IMU_SLIP_RELEASE_CNT
#define APP_FUSION_IMU_SLIP_RELEASE_CNT     (2U)
#endif

/* X 向打滑确认次数。 */
#ifndef APP_FUSION_IMU_SLIP_CONFIRM_X_CNT
#define APP_FUSION_IMU_SLIP_CONFIRM_X_CNT   (6U)
#endif

/* X 向打滑释放次数。 */
#ifndef APP_FUSION_IMU_SLIP_RELEASE_X_CNT
#define APP_FUSION_IMU_SLIP_RELEASE_X_CNT   (2U)
#endif

/* X 向打滑阈值增益。
 * 用于放大或收紧 X 向判据。
 */
#ifndef APP_FUSION_IMU_SLIP_THRESHOLD_GAIN_X
#define APP_FUSION_IMU_SLIP_THRESHOLD_GAIN_X (2.0f)
#endif

/* X 向打滑判别的最小加速度差门槛，单位 mm/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_ACC_X_MMS2
#define APP_FUSION_IMU_SLIP_MIN_ACC_X_MMS2  (1200.0f)
#endif

/* Y 向打滑判别的最小加速度差门槛，单位 mm/s^2。 */
#ifndef APP_FUSION_IMU_SLIP_MIN_ACC_Y_MMS2
#define APP_FUSION_IMU_SLIP_MIN_ACC_Y_MMS2  (1200.0f)
#endif

/* X 向编码器速度与 IMU 速度的最小差值门槛，单位 mm/s。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_DIFF_X_MMS
#define APP_FUSION_IMU_SLIP_VEL_DIFF_X_MMS  (100.0f)
#endif

/* Y 向编码器速度与 IMU 速度的最小差值门槛，单位 mm/s。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_DIFF_Y_MMS
#define APP_FUSION_IMU_SLIP_VEL_DIFF_Y_MMS  (70.0f)
#endif

/* X 向 IMU 速度比较整体缩放系数。 */
#ifndef APP_FUSION_IMU_VEL_COMPARE_SCALE_X
#define APP_FUSION_IMU_VEL_COMPARE_SCALE_X  (1.00f)
#endif

/* Y 向 IMU 速度比较整体缩放系数。 */
#ifndef APP_FUSION_IMU_VEL_COMPARE_SCALE_Y
#define APP_FUSION_IMU_VEL_COMPARE_SCALE_Y  (1.00f)
#endif

/* 速度比例判据中的防零除保护量，单位 mm/s。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_EPS_MMS
#define APP_FUSION_IMU_SLIP_VEL_RATIO_EPS_MMS (20.0f)
#endif

/* X 向相对速度缺口比例阈值。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_X
#define APP_FUSION_IMU_SLIP_VEL_RATIO_X     (0.25f)
#endif

/* Y 向相对速度缺口比例阈值。 */
#ifndef APP_FUSION_IMU_SLIP_VEL_RATIO_Y
#define APP_FUSION_IMU_SLIP_VEL_RATIO_Y     (0.20f)
#endif

/* IMU 静止判据中，X 向允许的编码器速度阈值，单位 mm/s。 */
#ifndef APP_FUSION_IMU_STATIC_ENC_X_MMS
#define APP_FUSION_IMU_STATIC_ENC_X_MMS     (8.0f)
#endif

/* IMU 静止判据中，Y 向允许的编码器速度阈值，单位 mm/s。 */
#ifndef APP_FUSION_IMU_STATIC_ENC_Y_MMS
#define APP_FUSION_IMU_STATIC_ENC_Y_MMS     (8.0f)
#endif

/* IMU 静止判据中，X 向允许的辅助速度阈值，单位 mm/s。 */
#ifndef APP_FUSION_IMU_STATIC_VEL_X_MMS
#define APP_FUSION_IMU_STATIC_VEL_X_MMS     (8.0f)
#endif

/* IMU 静止判据中，Y 向允许的辅助速度阈值，单位 mm/s。 */
#ifndef APP_FUSION_IMU_STATIC_VEL_Y_MMS
#define APP_FUSION_IMU_STATIC_VEL_Y_MMS     (8.0f)
#endif

/* 打滑检测中编码器速度低通滤波系数。 */
#ifndef APP_FUSION_SLIP_ENC_VEL_LPF_ALPHA
#define APP_FUSION_SLIP_ENC_VEL_LPF_ALPHA   (0.20f)
#endif

/* 打滑检测中 IMU 速度低通滤波系数。 */
#ifndef APP_FUSION_SLIP_IMU_VEL_LPF_ALPHA
#define APP_FUSION_SLIP_IMU_VEL_LPF_ALPHA   (0.12f)
#endif

/* 打滑检测中慢基线低通滤波系数。数值越小，基线跟踪越慢。 */
#ifndef APP_FUSION_SLIP_BASELINE_LPF_ALPHA
#define APP_FUSION_SLIP_BASELINE_LPF_ALPHA  (0.02f)
#endif

/* 打滑评分满量程对应速度差，单位 mm/s。 */
#ifndef APP_FUSION_SLIP_SCORE_FULL_SCALE_MMS
#define APP_FUSION_SLIP_SCORE_FULL_SCALE_MMS (400.0f)
#endif

/* 正常状态下编码器在融合中的权重。 */
#ifndef APP_FUSION_ENCODER_WEIGHT_NORMAL
#define APP_FUSION_ENCODER_WEIGHT_NORMAL    (1.0f)
#endif

/* 打滑状态下编码器在融合中的权重。
 * 该值越小，打滑时越依赖其他信息而减少编码器影响。
 */
#ifndef APP_FUSION_ENCODER_WEIGHT_SLIP
#define APP_FUSION_ENCODER_WEIGHT_SLIP      (0.35f)
#endif

/* 高度补偿偏移量，单位 mm。
 * 用于把 ToF 原始高度换算到系统定义的参考高度。
 */
#ifndef APP_FUSION_HEIGHT_OFFSET_MM
#define APP_FUSION_HEIGHT_OFFSET_MM         (40.0f)
#endif

/* 虚拟传感器模式下 X 向基准速度，单位 mm/s。 */
#ifndef APP_VIRTUAL_VX_BASE_MMS
#define APP_VIRTUAL_VX_BASE_MMS             (180.0f)
#endif

/* 虚拟传感器模式下 Y 向速度摆幅，单位 mm/s。 */
#ifndef APP_VIRTUAL_VY_AMPL_MMS
#define APP_VIRTUAL_VY_AMPL_MMS             (90.0f)
#endif

/* 虚拟传感器模式下 Y 向速度变化频率，单位 Hz。 */
#ifndef APP_VIRTUAL_VY_FREQ_HZ
#define APP_VIRTUAL_VY_FREQ_HZ              (0.35f)
#endif

/* 虚拟传感器模式下航向角速度，单位 deg/s。 */
#ifndef APP_VIRTUAL_YAW_RATE_DEG_S
#define APP_VIRTUAL_YAW_RATE_DEG_S          (18.0f)
#endif

/* 是否在虚拟轨迹中注入打滑效果。 */
#ifndef APP_VIRTUAL_SLIP_ENABLE
#define APP_VIRTUAL_SLIP_ENABLE             (1U)
#endif

/* 虚拟打滑开始时刻，单位 ms。 */
#ifndef APP_VIRTUAL_SLIP_START_MS
#define APP_VIRTUAL_SLIP_START_MS           (4000U)
#endif

/* 虚拟打滑结束时刻，单位 ms。 */
#ifndef APP_VIRTUAL_SLIP_END_MS
#define APP_VIRTUAL_SLIP_END_MS             (6500U)
#endif

/* 虚拟打滑期间编码器缩放系数。
 * 小于 1 表示编码器运动量被压缩，用于模拟打滑后里程失真。
 */
#ifndef APP_VIRTUAL_SLIP_ENCODER_SCALE
#define APP_VIRTUAL_SLIP_ENCODER_SCALE      (0.55f)
#endif

#endif /* APP_BUILD_CONFIG_H */


