#ifndef BSP_ODOM_H
#define BSP_ODOM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
/*
 * 将此宏替换为工程中的串口中断发送函数。
 * 示例：#define BSP_ODOM_UART_WRITE(data, length) uart_tran_it((data), (length))
 * 默认宏为空操作，便于在串口尚未接入时单独编译驱动。
 */
#ifndef BSP_ODOM_UART_WRITE
#define BSP_ODOM_UART_WRITE(data, length) \
    do { (void)(data); (void)(length); } while (0)
#endif

/*
 * CH32V307 里程计 V2 协议驱动。
 * 通信接口为 UART，波特率 921600，8 位数据位、1 位停止位、无校验。
 * 所有多字节数据均采用小端字节序。
 */
#define BSP_ODOM_PROTOCOL_VERSION       (0x02U)
#define BSP_ODOM_TYPE_ODOMETRY          (0x01U)
#define BSP_ODOM_TYPE_COMMAND           (0x10U)
#define BSP_ODOM_TYPE_ACK               (0x11U)
#define BSP_ODOM_TYPE_STATUS            (0x12U)
#define BSP_ODOM_TAIL                   (0xA5U)
#define BSP_ODOM_COMMAND_FRAME_LEN      (15U)
#define BSP_ODOM_MAX_FRAME_LEN          (128U)

/* 命令编号，CMD 0x02 为保留值，不可使用。 */
#define BSP_ODOM_CMD_COMM_ENABLE        (0x01U)
#define BSP_ODOM_CMD_SEND_TIME          (0x03U)
#define BSP_ODOM_CMD_IMU_TEMP_CTRL      (0x04U)
#define BSP_ODOM_CMD_GET_STATUS         (0x05U)
#define BSP_ODOM_CMD_IMU_CALIB          (0x06U)
#define BSP_ODOM_CMD_IMU_REBOOT         (0x07U)
#define BSP_ODOM_CMD_IMU_SAVE_PARAM     (0x08U)
#define BSP_ODOM_CMD_MCU_REBOOT         (0x09U)
#define BSP_ODOM_CMD_UART1_FORCE_TX     (0x0AU)
#define BSP_ODOM_CMD_POSE_TEST          (0x0BU)
#define BSP_ODOM_CMD_RECORD_START       (0x0CU)
#define BSP_ODOM_CMD_RECORD_STOP        (0x0DU)
#define BSP_ODOM_CMD_POS_CLEAR          (0x0EU)
#define BSP_ODOM_CMD_ENC_DIAMETER       (0x0FU)
#define BSP_ODOM_CMD_TOF_MAX_HEIGHT     (0x10U)
#define BSP_ODOM_CMD_PLANE_DETECT       (0x11U)
#define BSP_ODOM_CMD_PLANE_IGNORE       (0x12U)
#define BSP_ODOM_CMD_ENC_CALIB          (0x13U)
#define BSP_ODOM_CMD_ENC_CAL_USE        (0x14U)
#define BSP_ODOM_CMD_DEBUG_TX           (0x15U)

/* ACK 应答状态值。 */
#define BSP_ODOM_ACK_OK                 (0x00U)
#define BSP_ODOM_ACK_INVALID_PARAM      (0x01U)
#define BSP_ODOM_ACK_UNSUPPORTED        (0x02U)
#define BSP_ODOM_ACK_EXEC_FAIL          (0x03U)

typedef struct
{
    /* 最近一次 TYPE=0x01 遥测数据。 */
    uint16_t sequence;
    int32_t global_x_q01mm;
    int32_t global_y_q01mm;
    int32_t yaw_mdeg;
    int32_t body_vx_q001mms;
    int32_t body_vy_q001mms;
    int32_t body_ax_q001mms2;
    int32_t body_ay_q001mms2;

    /* 为便于使用而换算得到的浮点数据。 */
    float global_x_mm;
    float global_y_mm;
    float yaw_deg;
    float body_vx_mms;
    float body_vy_mms;
    float body_ax_mms2;
    float body_ay_mms2;

    /* 最近一次 ACK 应答数据。 */
    uint8_t ack_valid;
    uint16_t ack_sequence;
    uint8_t ack_cmd;
    uint8_t ack_status;
    uint32_t ack_value;

    /* 最近一次 TYPE=0x12 状态数据。 */
    uint8_t status_valid;
    uint16_t status_sequence;
    uint8_t comm_enable;
    uint8_t mode_run;
    uint8_t mode_boot;
    uint32_t send_current_ms;
    uint32_t send_boot_ms;
    uint8_t imu_temp_enable;
    uint16_t imu_temp_target_cdeg;
    uint8_t uart1_force_tx;
    uint8_t pose_test;
    uint8_t record_tx;
    uint8_t debug_tx;
    uint8_t plane_detect;
    uint8_t plane_ignore;
    uint16_t enc_diameter_mm;
    uint16_t tof_max_height_mm;
    uint8_t enc_cal_use;
    uint8_t enc_cal_valid_mask;
    uint32_t cfg_sequence;
    uint8_t cfg_writable;
    uint32_t cfg_save_fail;
    uint32_t flash_last_status;
    uint32_t flash_statr;
    uint32_t flash_addr;
    uint32_t flash_readback;

    /* 帧解析和通信链路统计数据。 */
    uint32_t valid_frame_count;
    uint32_t crc_error_count;
    uint32_t sync_error_count;
    uint32_t dropped_frame_count;
} bsp_odom_data_t;

/*
 * 输入接收到的 UART 数据，可以传入任意长度的数据块。
 * 函数能够处理半帧、多帧连续数据以及帧头前的无效干扰数据。
 * 返回值为本次调用成功解析出的 V2 有效帧数量。
 */
uint16_t BSP_Odom_Receive(const uint8_t *data, uint16_t length);

/*
 * 生成并发送一条 V2 二进制配置命令。
 * 返回 1 表示命令被驱动接受，返回 0 表示本地参数不合法。
 * 目标设备的参数错误或执行错误会通过 ACK 帧返回。
 */
uint8_t BSP_Odom_Config(uint8_t cmd, uint32_t value);

/* 获取驱动内部状态的只读指针，禁止去除 const 后修改数据。 */
const bsp_odom_data_t *BSP_Odom_GetData(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ODOM_H */
