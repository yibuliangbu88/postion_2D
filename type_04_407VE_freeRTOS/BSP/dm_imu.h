#ifndef __DM_IMU_H__
#define __DM_IMU_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* 加速度 CAN 量程上限，单位 m/s^2，对应 16bit 有符号整数映射上界。 */
#define ACCEL_CAN_MAX                 (235.2f)
/* 加速度 CAN 量程下限，单位 m/s^2，对应 16bit 有符号整数映射下界。 */
#define ACCEL_CAN_MIN                 (-235.2f)
/* 角速度 CAN 量程上限，单位 rad/s，对应 16bit 有符号整数映射上界。 */
#define GYRO_CAN_MAX                  (34.88f)
/* 角速度 CAN 量程下限，单位 rad/s，对应 16bit 有符号整数映射下界。 */
#define GYRO_CAN_MIN                  (-34.88f)
/* 俯仰角量程上限，单位 degree。 */
#define PITCH_CAN_MAX                 (90.0f)
/* 俯仰角量程下限，单位 degree。 */
#define PITCH_CAN_MIN                 (-90.0f)
/* 横滚角量程上限，单位 degree。 */
#define ROLL_CAN_MAX                  (180.0f)
/* 横滚角量程下限，单位 degree。 */
#define ROLL_CAN_MIN                  (-180.0f)
/* 航向角量程上限，单位 degree。 */
#define YAW_CAN_MAX                   (180.0f)
/* 航向角量程下限，单位 degree。 */
#define YAW_CAN_MIN                   (-180.0f)
/* 温度量程下限，单位摄氏度，用于协议缩放边界。 */
#define TEMP_MIN                      (0.0f)
/* 温度量程上限，单位摄氏度，用于协议缩放边界。 */
#define TEMP_MAX                      (60.0f)
/* 四元数量程下限。 */
#define Quaternion_MIN                (-1.0f)
/* 四元数量程上限。 */
#define Quaternion_MAX                (1.0f)

/* 寄存器访问命令中的读操作。 */
#define CMD_READ                      (0U)
/* 寄存器访问命令中的写操作。 */
#define CMD_WRITE                     (1U)

/* IMU 输出数据时可切换的通信接口。 */
typedef enum
{
  /* 通过 USB 输出。 */
  COM_USB = 0,
  /* 通过 RS485 输出。 */
  COM_RS485,
  /* 通过 CAN 输出。 */
  COM_CAN,
  /* 通过 VOFA 输出。 */
  COM_VOFA
} imu_com_port_e;

/* IMU CAN 通信支持的波特率枚举。 */
typedef enum
{
  /* 1Mbps。 */
  CAN_BAUD_1M = 0,
  /* 500kbps。 */
  CAN_BAUD_500K,
  /* 400kbps。 */
  CAN_BAUD_400K,
  /* 250kbps。 */
  CAN_BAUD_250K,
  /* 200kbps。 */
  CAN_BAUD_200K,
  /* 100kbps。 */
  CAN_BAUD_100K,
  /* 50kbps。 */
  CAN_BAUD_50K,
  /* 25kbps。 */
  CAN_BAUD_25K
} imu_baudrate_e;

/* IMU 对外暴露的寄存器/命令编号。 */
typedef enum
{
  /* 重启 IMU。 */
  REBOOT_IMU = 0,
  /* 输出加速度数据。 */
  ACCEL_DATA,
  /* 输出角速度数据。 */
  GYRO_DATA,
  /* 输出欧拉角数据。 */
  EULER_DATA,
  /* 输出四元数数据。 */
  QUAT_DATA,
  /* 设置当前姿态为零点。 */
  SET_ZERO,
  /* 执行加速度计校准。 */
  ACCEL_CALI,
  /* 执行陀螺仪校准。 */
  GYRO_CALI,
  /* 执行磁力计校准。 */
  MAG_CALI,
  /* 切换通信接口。 */
  CHANGE_COM,
  /* 设置主动模式周期。 */
  SET_DELAY,
  /* 切换主动/查询模式。 */
  CHANGE_ACTIVE,
  /* 设置 CAN 波特率。 */
  SET_BAUD,
  /* 设置设备 CAN ID。 */
  SET_CAN_ID,
  /* 设置主机 ID。 */
  SET_MST_ID,
  /* 配置输出数据类型。 */
  DATA_OUTPUT_SELECTION,
  /* 保存参数到设备。 */
  SAVE_PARAM = 254,
  /* 恢复出厂设置。 */
  RESTORE_SETTING = 255
} reg_id_e;

/* IMU 驱动运行态对象，保存设备标识、姿态和传感器数据。 */
typedef struct
{
  /* 设备 CAN ID。 */
  uint8_t can_id;
  /* 主机 ID。 */
  uint8_t mst_id;
  /* 预留字段。 */
  uint8_t reserved0[2];
  /* 当前绑定的 HAL CAN 句柄。 */
  CAN_HandleTypeDef *can_handle;
  /* 俯仰角。 */
  float pitch;
  /* 横滚角。 */
  float roll;
  /* 航向角。 */
  float yaw;
  /* 角速度 xyz。 */
  float gyro[3];
  /* 加速度 xyz。 */
  float accel[3];
  /* 四元数 wxyz。 */
  float q[4];
  /* 当前温度。 */
  float cur_temp;
  /* 本周期是否收到新数据，置 1 表示有更新。 */
  uint8_t update;
  /* 预留字段。 */
  uint8_t reserved1[3];
} imu_t;

/* 最近一次接收帧追踪信息，便于调试 watch 观察。 */
typedef struct
{
  /* 最近一次收到的 8 字节 CAN 数据。 */
  uint8_t last_frame[8];
  /* 最近一帧的数据类型，即 data[0]。 */
  uint8_t last_frame_type;
  /* 最近一帧长度。 */
  uint8_t last_frame_len;
  /* 预留字段。 */
  uint8_t reserved0[2];
  /* 按 16bit 小端拆出的原始字。 */
  uint16_t raw_word[4];
  /* 累计更新次数。 */
  uint32_t update_count;
  /* 最近更新时间 tick。 */
  uint32_t last_update_tick;
} imu_rx_trace_t;

/* 最近一次发送帧追踪信息，便于调试命令写入链路。 */
typedef struct
{
  /* 最近一次发送的 8 字节命令帧。 */
  uint8_t last_frame[8];
  /* 最近一次写入的寄存器 ID。 */
  uint8_t last_reg_id;
  /* 最近一次访问类型。 */
  uint8_t last_access;
  /* 预留字段。 */
  uint8_t reserved0[2];
  /* 最近一次发送的 32bit 数据。 */
  uint32_t last_data;
  /* 调用 HAL_CAN_AddTxMessage 成功次数。 */
  uint32_t tx_ok_count;
  /* 发送失败次数。 */
  uint32_t tx_err_count;
  /* 最近一次 HAL 返回状态。 */
  uint32_t last_hal_status;
  /* 最近一次 HAL CAN 错误码。 */
  uint32_t last_hal_error;
  /* 最近一次发送时间 tick。 */
  uint32_t last_tx_tick;
} imu_tx_trace_t;

/* 全局 IMU 运行对象。 */
extern imu_t imu;
/* 接收调试追踪对象。 */
extern volatile imu_rx_trace_t imuRxTrace;
/* 发送调试追踪对象。 */
extern volatile imu_tx_trace_t imuTxTrace;

/* 初始化 IMU 驱动并绑定 CAN 设备参数。 */
void imu_init(uint8_t can_id, uint8_t mst_id, CAN_HandleTypeDef *hcan);
/* 写入指定寄存器的 32bit 数据。 */
void imu_write_reg(uint8_t reg_id, uint32_t data);
/* 读取指定寄存器。 */
void imu_read_reg(uint8_t reg_id);
/* 发送 IMU 重启命令。 */
void imu_reboot(void);
/* 发送加速度计校准命令。 */
void imu_accel_calibration(void);
/* 发送陀螺仪校准命令。 */
void imu_gyro_calibration(void);
/* 切换 IMU 输出接口。 */
void imu_change_com_port(imu_com_port_e port);
/* 设置主动模式输出周期。 */
void imu_set_active_mode_delay(uint32_t delay);
/* 切换到主动输出模式。 */
void imu_change_to_active(void);
/* 切换到查询模式。 */
void imu_change_to_request(void);
/* 设置 IMU CAN 波特率。 */
void imu_set_baud(imu_baudrate_e baud);
/* 设置 IMU 设备 CAN ID。 */
void imu_set_can_id(uint8_t can_id);
/* 设置 IMU 主机 ID。 */
void imu_set_mst_id(uint8_t mst_id);
/* 保存 IMU 参数。 */
void imu_save_parameters(void);
/* 恢复 IMU 默认设置。 */
void imu_restore_settings(void);
/* 请求加速度数据。 */
void imu_request_accel(void);
/* 请求角速度数据。 */
void imu_request_gyro(void);
/* 请求欧拉角数据。 */
void imu_request_euler(void);
/* 请求四元数数据。 */
void imu_request_quat(void);
/* 用收到的 8 字节数据帧更新 IMU 状态。 */
void IMU_UpdateData(const uint8_t *pData);

#endif
