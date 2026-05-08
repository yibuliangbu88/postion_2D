#include "dm_imu.h"
#include "cmsis_os.h"
#include <string.h>

/* 当前 IMU 设备对象，保存最近一次解析出的姿态、角速度、加速度和温度。 */
imu_t imu;
/* 接收链路调试信息，用于确认 CAN 回包是否到达以及字段是否解析正常。 */
volatile imu_rx_trace_t imuRxTrace = {0};
/* 发送链路调试信息，用于确认寄存器读写命令是否真正发出。 */
volatile imu_tx_trace_t imuTxTrace = {0};

/* 把 IMU 固件上报的定点整数按量程换算成浮点物理量。 */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* 统一获取系统节拍，便于在收发调试信息里记录时间戳。 */
static uint32_t IMU_GetTick(void)
{
    return HAL_GetTick();
}

/* 初始化 IMU 驱动上下文，并清空收发调试计数。 */
void imu_init(uint8_t can_id, uint8_t mst_id, CAN_HandleTypeDef *hcan)
{
    imu.can_id = can_id;
    imu.mst_id = mst_id;
    imu.can_handle = hcan;
    imu.pitch = 0.0f;
    imu.roll = 0.0f;
    imu.yaw = 0.0f;
    memset((void *)imu.gyro, 0, sizeof(imu.gyro));
    memset((void *)imu.accel, 0, sizeof(imu.accel));
    memset((void *)imu.q, 0, sizeof(imu.q));
    imu.cur_temp = 0.0f;
    imu.update = 0U;
    memset((void *)&imuRxTrace, 0, sizeof(imuRxTrace));
    memset((void *)&imuTxTrace, 0, sizeof(imuTxTrace));
}

/* 按 DM-IMU 协议封装一帧 CAN 指令，支持寄存器读写与调试留痕。 */
static void imu_send_cmd(uint8_t reg_id, uint8_t ac, uint32_t data)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox = 0U;
    HAL_StatusTypeDef hal_status;
    uint8_t buf[8] = {0xCCU, reg_id, ac, 0xDDU, 0U, 0U, 0U, 0U};

    if (imu.can_handle == NULL)
  {
        imuTxTrace.tx_err_count++;
        imuTxTrace.last_hal_status = (uint32_t)HAL_ERROR;
        imuTxTrace.last_hal_error = 0U;
        imuTxTrace.last_tx_tick = IMU_GetTick();
        return;
  }

    memcpy((void *)&buf[4], (const void *)&data, sizeof(data));
    memcpy((void *)imuTxTrace.last_frame, (const void *)buf, sizeof(buf));
    imuTxTrace.last_reg_id = reg_id;
    imuTxTrace.last_access = ac;
    imuTxTrace.last_data = data;
    imuTxTrace.last_tx_tick = IMU_GetTick();

    tx_header.StdId = imu.can_id;
    tx_header.ExtId = 0U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8U;
    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(imu.can_handle) > 0U)
  {
        hal_status = HAL_CAN_AddTxMessage(imu.can_handle, &tx_header, buf, &tx_mailbox);
        imuTxTrace.last_hal_status = (uint32_t)hal_status;
        imuTxTrace.last_hal_error = HAL_CAN_GetError(imu.can_handle);
        if (hal_status == HAL_OK)
    {
            imuTxTrace.tx_ok_count++;
    }
    else
    {
            imuTxTrace.tx_err_count++;
    }
  }
  else
  {
        imuTxTrace.tx_err_count++;
        imuTxTrace.last_hal_status = (uint32_t)HAL_BUSY;
        imuTxTrace.last_hal_error = HAL_CAN_GetError(imu.can_handle);
  }
}

/* 以下接口是常用寄存器访问封装，供上层任务直接调用。 */
void imu_write_reg(uint8_t reg_id, uint32_t data)
{
    imu_send_cmd(reg_id, CMD_WRITE, data);
}

void imu_read_reg(uint8_t reg_id)
{
    imu_send_cmd(reg_id, CMD_READ, 0U);
}

void imu_reboot(void)
{
    imu_write_reg(REBOOT_IMU, 0U);
}

void imu_accel_calibration(void)
{
    imu_write_reg(ACCEL_CALI, 0U);
}

void imu_gyro_calibration(void)
{
    imu_write_reg(GYRO_CALI, 0U);
}

void imu_change_com_port(imu_com_port_e port)
{
    imu_write_reg(CHANGE_COM, (uint32_t)port);
}

void imu_set_active_mode_delay(uint32_t delay)
{
    imu_write_reg(SET_DELAY, delay);
}

void imu_change_to_active(void)
{
    imu_write_reg(CHANGE_ACTIVE, 1U);
}

void imu_change_to_request(void)
{
    imu_write_reg(CHANGE_ACTIVE, 0U);
}

void imu_set_baud(imu_baudrate_e baud)
{
    imu_write_reg(SET_BAUD, (uint32_t)baud);
}

void imu_set_can_id(uint8_t can_id)
{
    imu_write_reg(SET_CAN_ID, (uint32_t)can_id);
}

void imu_set_mst_id(uint8_t mst_id)
{
    imu_write_reg(SET_MST_ID, (uint32_t)mst_id);
}

void imu_save_parameters(void)
{
    imu_write_reg(SAVE_PARAM, 0U);
}

void imu_restore_settings(void)
{
    imu_write_reg(RESTORE_SETTING, 0U);
}

void imu_request_accel(void)
{
    imu_read_reg(ACCEL_DATA);
}

void imu_request_gyro(void)
{
    imu_read_reg(GYRO_DATA);
}

void imu_request_euler(void)
{
    imu_read_reg(EULER_DATA);
}

void imu_request_quat(void)
{
    imu_read_reg(QUAT_DATA);
}

static void IMU_UpdateAccel(const uint8_t *pData)
{
    uint16_t accel[3];
    accel[0] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
    accel[1] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
    accel[2] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
    imu.accel[0] = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu.accel[1] = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu.accel[2] = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

static void IMU_UpdateGyro(const uint8_t *pData)
{
    uint16_t gyro[3];
    gyro[0] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
    gyro[1] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
    gyro[2] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
    imu.gyro[0] = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu.gyro[1] = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu.gyro[2] = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

static void IMU_UpdateEuler(const uint8_t *pData)
{
    int euler[3];
    euler[0] = ((int)pData[3] << 8) | pData[2];
    euler[1] = ((int)pData[5] << 8) | pData[4];
    euler[2] = ((int)pData[7] << 8) | pData[6];
    imu.pitch = uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    imu.yaw = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    imu.roll = uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

static void IMU_UpdateQuaternion(const uint8_t *pData)
{
    int w;
    int x;
    int y;
    int z;

    w = ((int)pData[1] << 6) | ((pData[2] & 0xF8) >> 2);
    x = ((pData[2] & 0x03) << 12) | ((int)pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
    y = ((pData[4] & 0x0F) << 10) | ((int)pData[5] << 2) | ((pData[6] & 0xC0) >> 6);
    z = ((pData[6] & 0x3F) << 8) | pData[7];

    imu.q[0] = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
    imu.q[1] = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
    imu.q[2] = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
    imu.q[3] = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
}

void IMU_UpdateData(const uint8_t *pData)
{
    if (pData == NULL)
  {
        return;
  }

    memcpy((void *)imuRxTrace.last_frame, (const void *)pData, 8U);
    imuRxTrace.last_frame_type = pData[0];
    imuRxTrace.last_frame_len = 8U;
    imuRxTrace.raw_word[0] = (uint16_t)(((uint16_t)pData[1] << 8) | pData[0]);
    imuRxTrace.raw_word[1] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
    imuRxTrace.raw_word[2] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
    imuRxTrace.raw_word[3] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
    imuRxTrace.update_count++;
    imuRxTrace.last_update_tick = IMU_GetTick();

    switch (pData[0])
  {
        case 1U:
            IMU_UpdateAccel(pData);
            break;

        case 2U:
            IMU_UpdateGyro(pData);
            break;

        case 3U:
            IMU_UpdateEuler(pData);
            break;

        case 4U:
            IMU_UpdateQuaternion(pData);
            break;

        default:
            break;
  }

    imu.update = 1U;
}
