#ifndef __YB_IMU_H__
#define __YB_IMU_H__

#include "app_platform.h"
#include <stdint.h>

#define YB_IMU_UART_FRAME_SIZE     (69U)
#define YB_IMU_UART_FLOAT_NUM      (14U)

#define CMD_READ                (0U)
#define CMD_WRITE               (1U)

typedef enum
{
  COM_USB = 0,
  COM_RS485,
  COM_CAN,
  COM_VOFA
} yb_imu_com_port_e;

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
} yb_imu_baudrate_e;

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
  USART_TypeDef *uart_instance;
  float pitch;
  float roll;
  float yaw;
  float gyro[3];
  float accel[3];
  float q[4];
  float cur_temp;
  uint8_t update;
  uint8_t reserved1[3];
} yb_imu_t;

typedef struct
{
  uint8_t last_frame[YB_IMU_UART_FRAME_SIZE];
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
  uint32_t raw_byte_count;
  uint32_t sync_drop_count;
  uint32_t header_error_count;
  uint8_t last_rx_byte;
  uint8_t reserved1[3];
} yb_imu_rx_trace_t;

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
  uint32_t last_APP_ERROR;
  uint32_t last_tx_tick;
} yb_imu_tx_trace_t;

extern yb_imu_t ybImu;
extern volatile yb_imu_rx_trace_t ybImuRxTrace;
extern volatile yb_imu_tx_trace_t ybImuTxTrace;

void YB_IMU_Init(uint8_t can_id, uint8_t mst_id, void *transport_handle);
void YB_IMU_BindUart(USART_TypeDef *uart);
void YB_IMU_OnRxData(const uint8_t *data, uint16_t len);
void YB_IMU_WriteReg(uint8_t reg_id, uint32_t data);
void YB_IMU_ReadReg(uint8_t reg_id);
void YB_IMU_Reboot(void);
void YB_IMU_AccelCalibration(void);
void YB_IMU_GyroCalibration(void);
void YB_IMU_ChangeComPort(yb_imu_com_port_e port);
void YB_IMU_SetActiveModeDelay(uint32_t delay);
void YB_IMU_ChangeToActive(void);
void YB_IMU_ChangeToRequest(void);
void YB_IMU_SetBaud(yb_imu_baudrate_e baud);
void YB_IMU_SetCanId(uint8_t can_id);
void YB_IMU_SetMstId(uint8_t mst_id);
void YB_IMU_SaveParameters(void);
void YB_IMU_RestoreSettings(void);
void YB_IMU_RequestAccel(void);
void YB_IMU_RequestGyro(void);
void YB_IMU_RequestEuler(void);
void YB_IMU_RequestQuat(void);
void YB_IMU_UpdateData(const uint8_t *pData);
void YB_IMU_OnUartByte(uint8_t byte);
void YB_IMU_OnUartError(USART_TypeDef *uart);

#endif


