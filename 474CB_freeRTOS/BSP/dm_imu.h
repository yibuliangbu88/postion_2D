#ifndef __DM_IMU_H__
#define __DM_IMU_H__

#include "stm32g4xx_hal.h"
#include <stdint.h>

#define IMU_UART_FRAME_SIZE     (69U)
#define IMU_UART_FLOAT_NUM      (14U)

#define CMD_READ                (0U)
#define CMD_WRITE               (1U)

typedef enum
{
  COM_USB = 0,
  COM_RS485,
  COM_CAN,
  COM_VOFA
} imu_com_port_e;

typedef enum
{
  CAN_BAUD_1M = 0,
  CAN_BAUD_500K,
  CAN_BAUD_400K,
  CAN_BAUD_250K,
  CAN_BAUD_200K,
  CAN_BAUD_100K,
  CAN_BAUD_50K,
  CAN_BAUD_25K
} imu_baudrate_e;

typedef enum
{
  REBOOT_IMU = 0,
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
  SAVE_PARAM = 254,
  RESTORE_SETTING = 255
} reg_id_e;

typedef struct
{
  uint8_t can_id;
  uint8_t mst_id;
  uint8_t reserved0[2];
  UART_HandleTypeDef *uart_handle;
  float pitch;
  float roll;
  float yaw;
  float gyro[3];
  float accel[3];
  float q[4];
  float cur_temp;
  uint8_t update;
  uint8_t reserved1[3];
} imu_t;

typedef struct
{
  uint8_t last_frame[IMU_UART_FRAME_SIZE];
  uint8_t last_frame_len;
  uint8_t version;
  uint8_t clk_src;
  uint8_t status;
  uint8_t float_count;
  uint8_t last_checksum;
  uint8_t reserved0[2];
  uint32_t time_ms;
  uint32_t update_count;
  uint32_t frame_error_count;
  uint32_t checksum_error_count;
  uint32_t last_update_tick;
  uint32_t rx_byte_count;
  uint32_t rx_event_count;
  uint32_t fixed_frame_count;
  uint32_t justfloat_frame_count;
  uint32_t uart_error_count;
  uint32_t uart_restart_fail_count;
  uint32_t last_uart_error;
  uint16_t last_rx_size;
  uint8_t parser_index;
  uint8_t last_rx_byte;
} imu_rx_trace_t;

typedef struct
{
  uint8_t last_frame[8];
  uint8_t last_reg_id;
  uint8_t last_access;
  uint8_t reserved0[2];
  uint32_t last_data;
  uint32_t tx_ok_count;
  uint32_t tx_err_count;
  uint32_t last_hal_status;
  uint32_t last_hal_error;
  uint32_t last_tx_tick;
} imu_tx_trace_t;

extern imu_t imu;
extern volatile imu_rx_trace_t imuRxTrace;
extern volatile imu_tx_trace_t imuTxTrace;

void imu_init(uint8_t can_id, uint8_t mst_id, void *transport_handle);
void imu_uart_bind(UART_HandleTypeDef *huart);
void imu_uart_on_rx_data(const uint8_t *data, uint16_t len);
void imu_write_reg(uint8_t reg_id, uint32_t data);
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
