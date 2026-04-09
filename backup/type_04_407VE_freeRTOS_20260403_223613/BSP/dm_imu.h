#ifndef __DM_IMU_H__
#define __DM_IMU_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* 定义加速度量程上限，单位为 m/s^2，对应协议里的 16bit 无符号映射上边界。 */
#define ACCEL_CAN_MAX                 (235.2f)
/* 定义加速度量程下限，单位为 m/s^2，对应协议里的 16bit 无符号映射下边界。 */
#define ACCEL_CAN_MIN                 (-235.2f)
/* 定义角速度量程上限，单位为 rad/s，对应协议里的 16bit 无符号映射上边界。 */
#define GYRO_CAN_MAX                  (34.88f)
/* 定义角速度量程下限，单位为 rad/s，对应协议里的 16bit 无符号映射下边界。 */
#define GYRO_CAN_MIN                  (-34.88f)
/* 定义俯仰角上限，单位为 degree。 */
#define PITCH_CAN_MAX                 (90.0f)
/* 定义俯仰角下限，单位为 degree。 */
#define PITCH_CAN_MIN                 (-90.0f)
/* 定义横滚角上限，单位为 degree。 */
#define ROLL_CAN_MAX                  (180.0f)
/* 定义横滚角下限，单位为 degree。 */
#define ROLL_CAN_MIN                  (-180.0f)
/* 定义航向角上限，单位为 degree。 */
#define YAW_CAN_MAX                   (180.0f)
/* 定义航向角下限，单位为 degree。 */
#define YAW_CAN_MIN                   (-180.0f)
/* 定义温度下限，当前结构体保留该字段，但暂未在协议里单独解析。 */
#define TEMP_MIN                      (0.0f)
/* 定义温度上限，当前结构体保留该字段，但暂未在协议里单独解析。 */
#define TEMP_MAX                      (60.0f)
/* 定义四元数量化结果的理论最小值。 */
#define Quaternion_MIN                (-1.0f)
/* 定义四元数量化结果的理论最大值。 */
#define Quaternion_MAX                (1.0f)

/* 定义寄存器访问类型中的读操作编码。 */
#define CMD_READ                      (0U)
/* 定义寄存器访问类型中的写操作编码。 */
#define CMD_WRITE                     (1U)

/* 定义 IMU 通信端口枚举，便于后续通过寄存器切换输出接口。 */
typedef enum
{
  /* 选择 USB 通信口。 */
  COM_USB = 0,
  /* 选择 RS485 通信口。 */
  COM_RS485,
  /* 选择 CAN 通信口。 */
  COM_CAN,
  /* 选择 VOFA 通信口。 */
  COM_VOFA
} imu_com_port_e;

/* 定义 IMU CAN 波特率配置枚举，便于调用驱动寄存器接口。 */
typedef enum
{
  /* 配置为 1Mbps。 */
  CAN_BAUD_1M = 0,
  /* 配置为 500kbps。 */
  CAN_BAUD_500K,
  /* 配置为 400kbps。 */
  CAN_BAUD_400K,
  /* 配置为 250kbps。 */
  CAN_BAUD_250K,
  /* 配置为 200kbps。 */
  CAN_BAUD_200K,
  /* 配置为 100kbps。 */
  CAN_BAUD_100K,
  /* 配置为 50kbps。 */
  CAN_BAUD_50K,
  /* 配置为 25kbps。 */
  CAN_BAUD_25K
} imu_baudrate_e;

/* 定义 IMU 寄存器编号枚举，与官方例程保持一致。 */
typedef enum
{
  /* 重启 IMU。 */
  REBOOT_IMU = 0,
  /* 请求加速度数据。 */
  ACCEL_DATA,
  /* 请求角速度数据。 */
  GYRO_DATA,
  /* 请求欧拉角数据。 */
  EULER_DATA,
  /* 请求四元数数据。 */
  QUAT_DATA,
  /* 设置当前姿态为零点。 */
  SET_ZERO,
  /* 执行加速度校准。 */
  ACCEL_CALI,
  /* 执行陀螺仪校准。 */
  GYRO_CALI,
  /* 执行磁力计校准。 */
  MAG_CALI,
  /* 切换通信接口。 */
  CHANGE_COM,
  /* 设置主动上报延时。 */
  SET_DELAY,
  /* 切换主动/请求模式。 */
  CHANGE_ACTIVE,
  /* 设置 CAN 波特率。 */
  SET_BAUD,
  /* 设置设备 CAN ID。 */
  SET_CAN_ID,
  /* 设置主站 ID。 */
  SET_MST_ID,
  /* 设置数据输出内容。 */
  DATA_OUTPUT_SELECTION,
  /* 保存参数到内部存储。 */
  SAVE_PARAM = 254,
  /* 恢复出厂设置。 */
  RESTORE_SETTING = 255
} reg_id_e;

/* 定义 IMU 原始驱动对象，保存当前设备地址、句柄和最近一次解析结果。 */
typedef struct
{
  /* 保存设备自身的标准帧 ID。 */
  uint8_t can_id;
  /* 保存主站的标准帧 ID。 */
  uint8_t mst_id;
  /* 预留对齐字节，避免后续结构体布局混乱。 */
  uint8_t reserved0[2];
  /* 保存当前使用的 HAL CAN 句柄。 */
  CAN_HandleTypeDef *can_handle;
  /* 保存最近一次解析得到的俯仰角。 */
  float pitch;
  /* 保存最近一次解析得到的横滚角。 */
  float roll;
  /* 保存最近一次解析得到的航向角。 */
  float yaw;
  /* 保存最近一次解析得到的三轴角速度。 */
  float gyro[3];
  /* 保存最近一次解析得到的三轴加速度。 */
  float accel[3];
  /* 保存最近一次解析得到的四元数。 */
  float q[4];
  /* 保存当前温度缓存，当前协议路径下主要用于上层展示。 */
  float cur_temp;
  /* 保存最近一次是否有新数据写入，1 表示有更新。 */
  uint8_t update;
  /* 预留对齐字节，避免编译器因结构体对齐引入差异。 */
  uint8_t reserved1[3];
} imu_t;

/* 定义接收追踪结构，便于串口状态页和 watch 里直接看最后一帧原始数据。 */
typedef struct
{
  /* 保存最后一次收到的 8 字节原始 CAN 数据。 */
  uint8_t last_frame[8];
  /* 保存最后一次收到的数据类型，即 data[0]。 */
  uint8_t last_frame_type;
  /* 保存最后一次收到的数据长度。 */
  uint8_t last_frame_len;
  /* 预留对齐字节。 */
  uint8_t reserved0[2];
  /* 按 16bit 小端拆分保存最近一帧，便于上层直接观察。 */
  uint16_t raw_word[4];
  /* 统计收到并成功送入解析函数的帧数。 */
  uint32_t update_count;
  /* 保存最后一次收到帧时的系统 tick。 */
  uint32_t last_update_tick;
} imu_rx_trace_t;

/* 定义发送追踪结构，便于定位命令是否成功入邮箱以及最后一次发送内容。 */
typedef struct
{
  /* 保存最后一次发送出去的 8 字节命令帧。 */
  uint8_t last_frame[8];
  /* 保存最后一次发送的寄存器号。 */
  uint8_t last_reg_id;
  /* 保存最后一次发送的访问类型。 */
  uint8_t last_access;
  /* 预留对齐字节。 */
  uint8_t reserved0[2];
  /* 保存最后一次发送时携带的 32bit 数据负载。 */
  uint32_t last_data;
  /* 统计成功调用 HAL_CAN_AddTxMessage 的次数。 */
  uint32_t tx_ok_count;
  /* 统计发送失败或邮箱无空位的次数。 */
  uint32_t tx_err_count;
  /* 保存最近一次 HAL 发送返回状态。 */
  uint32_t last_hal_status;
  /* 保存最近一次发送后的 HAL CAN 错误码。 */
  uint32_t last_hal_error;
  /* 保存最后一次发送时的系统 tick。 */
  uint32_t last_tx_tick;
} imu_tx_trace_t;

/* 声明全局 IMU 驱动对象，供应用层读取当前原始解析结果。 */
extern imu_t imu;
/* 声明接收追踪对象，供调试状态页和 watch 使用。 */
extern volatile imu_rx_trace_t imuRxTrace;
/* 声明发送追踪对象，供调试状态页和 watch 使用。 */
extern volatile imu_tx_trace_t imuTxTrace;

/* 初始化驱动对象，并绑定 CAN 句柄与设备地址。 */
void imu_init(uint8_t can_id, uint8_t mst_id, CAN_HandleTypeDef *hcan);
/* 向指定寄存器写入 32bit 数据。 */
void imu_write_reg(uint8_t reg_id, uint32_t data);
/* 从指定寄存器读取数据。 */
void imu_read_reg(uint8_t reg_id);
/* 发送 IMU 重启命令。 */
void imu_reboot(void);
/* 发送加速度校准命令。 */
void imu_accel_calibration(void);
/* 发送陀螺仪校准命令。 */
void imu_gyro_calibration(void);
/* 切换 IMU 通信接口。 */
void imu_change_com_port(imu_com_port_e port);
/* 设置主动模式下的上报延时。 */
void imu_set_active_mode_delay(uint32_t delay);
/* 切换到主动上报模式。 */
void imu_change_to_active(void);
/* 切换到请求应答模式。 */
void imu_change_to_request(void);
/* 设置 IMU 的 CAN 波特率。 */
void imu_set_baud(imu_baudrate_e baud);
/* 设置 IMU 设备 CAN ID。 */
void imu_set_can_id(uint8_t can_id);
/* 设置 IMU 主站 ID。 */
void imu_set_mst_id(uint8_t mst_id);
/* 保存当前参数。 */
void imu_save_parameters(void);
/* 恢复默认参数。 */
void imu_restore_settings(void);
/* 请求一帧加速度数据。 */
void imu_request_accel(void);
/* 请求一帧角速度数据。 */
void imu_request_gyro(void);
/* 请求一帧欧拉角数据。 */
void imu_request_euler(void);
/* 请求一帧四元数数据。 */
void imu_request_quat(void);
/* 把收到的 8 字节数据送入协议解析入口。 */
void IMU_UpdateData(const uint8_t *pData);

#endif
