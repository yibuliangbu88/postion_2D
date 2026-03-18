#ifndef __DM_IMU_H
#define __DM_IMU_H

#include "stm32f4xx_hal.h"


#define ACCEL_CAN_MAX (235.2f)
#define ACCEL_CAN_MIN	(-235.2f)
#define GYRO_CAN_MAX	(34.88f)
#define GYRO_CAN_MIN	(-34.88f)
#define PITCH_CAN_MAX	(90.0f)
#define PITCH_CAN_MIN	(-90.0f)
#define ROLL_CAN_MAX	(180.0f)
#define ROLL_CAN_MIN	(-180.0f)
#define YAW_CAN_MAX		(180.0f)
#define YAW_CAN_MIN 	(-180.0f)
#define TEMP_MIN			(0.0f)
#define TEMP_MAX			(60.0f)
#define Quaternion_MIN	(-1.0f)
#define Quaternion_MAX	(1.0f)

#define CMD_READ 0
#define CMD_WRITE 1

typedef enum
{
	COM_USB=0,
	COM_RS485,
	COM_CAN,
	COM_VOFA

}imu_com_port_e;

typedef enum
{
	CAN_BAUD_1M=0,
	CAN_BAUD_500K,
	CAN_BAUD_400K,
	CAN_BAUD_250K,
	CAN_BAUD_200K,
	CAN_BAUD_100K,
	CAN_BAUD_50K,
	CAN_BAUD_25K
	
}imu_baudrate_e;

typedef enum 
{
	REBOOT_IMU=0,
	ACCEL_DATA,
	GYRO_DATA,
	EULER_DATA,
	QUAT_DATA,
	SET_ZERO,
	ACCEL_CALI,
	GYRO_CALI,
	MAG_CALI,
	CHANGE_COM,
	SET_DELAY,
	CHANGE_ACTIVE,
	SET_BAUD,
	SET_CAN_ID,
	SET_MST_ID,
	DATA_OUTPUT_SELECTION,
	SAVE_PARAM=254,
	RESTORE_SETTING=255
}reg_id_e;



typedef struct
{
	uint8_t can_id;
	uint8_t mst_id;
	uint8_t cali;
	uint8_t update;
	
	CAN_HandleTypeDef *can_handle;
	
	float pitch;
	float roll;
	float yaw;

	float gyro[3];
	float accel[3];
	
	float q[4];

	float cur_temp;

}imu_t;

extern imu_t imu;

/*
 * IMU 最近一次接收帧追踪信息。
 * 用于在调试窗口中直接确认：
 * 1. 最近收到的是哪一类数据
 * 2. 原始 8 字节内容是什么
 * 3. 解析前的原始 16bit 数据是什么
 */
typedef struct
{
	uint8_t last_frame[8];
	uint8_t last_frame_type;
	uint8_t last_frame_len;
	uint8_t update_count;
	uint16_t raw_word[4];
	uint32_t last_update_tick;
} imu_rx_trace_t;

/*
 * IMU 最近一次发送命令追踪信息。
 * 用于确认主控到底给 IMU 发了什么、HAL 是否发送成功。
 */
typedef struct
{
	uint8_t last_frame[8];
	uint8_t last_reg_id;
	uint8_t last_access;
	uint8_t reserved;
	uint32_t last_data;
	uint32_t tx_ok_count;
	uint32_t tx_err_count;
	uint32_t last_hal_status;
	uint32_t last_hal_error;
	uint32_t last_tx_tick;
} imu_tx_trace_t;

extern volatile imu_rx_trace_t imuRxTrace;
extern volatile imu_tx_trace_t imuTxTrace;

void imu_init(uint8_t can_id,uint8_t mst_id,CAN_HandleTypeDef *hfdcan);
void imu_write_reg(uint8_t reg_id,uint32_t data);
void imu_read_reg(uint8_t reg_id);
void imu_reboot(void);
void imu_accel_calibration(void);
void imu_gyro_calibration(void);
void imu_change_com_port(imu_com_port_e port);
void imu_set_active_mode_delay(uint32_t delay);
void imu_change_to_active(void);
void imu_change_to_request(void);
void imu_set_baud(imu_baudrate_e baud);
void imu_set_can_id(uint8_t can_id);
void imu_set_mst_id(uint8_t mst_id);
void imu_save_parameters(void);
void imu_restore_settings(void);
void imu_request_accel(void);
void imu_request_gyro(void);
void imu_request_euler(void);
void imu_request_quat(void);
void IMU_UpdateData(const uint8_t *pData);

#endif
