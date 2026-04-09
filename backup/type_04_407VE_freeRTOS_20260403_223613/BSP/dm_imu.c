#include "dm_imu.h"
#include "cmsis_os.h"
#include <string.h>

/* 定义全局 IMU 原始驱动对象，供整个工程共享最近一次解析结果。 */
imu_t imu;
/* 定义接收追踪对象，供 watch 和状态打印直接查看最后一帧原始值。 */
volatile imu_rx_trace_t imuRxTrace = {0};
/* 定义发送追踪对象，供 watch 和状态打印直接查看最后一帧命令。 */
volatile imu_tx_trace_t imuTxTrace = {0};

/* 把协议里的无符号整数按给定量程还原成浮点物理量。 */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
  /* 计算整个映射量程的宽度。 */
  float span = x_max - x_min;
  /* 记录量程下限，用于最终把整数结果平移回实际物理区间。 */
  float offset = x_min;
  /* 按位宽把整数编码线性还原成浮点物理量。 */
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* 获取当前系统 tick，优先使用 HAL 的基础时基，这样在调度器启动前也安全。 */
static uint32_t IMU_GetTick(void)
{
  /* 直接返回 HAL 全局时基计数。 */
  return HAL_GetTick();
}

/* 初始化驱动对象，只做地址和句柄绑定，不主动发送任何命令。 */
void imu_init(uint8_t can_id, uint8_t mst_id, CAN_HandleTypeDef *hcan)
{
  /* 保存设备 CAN ID，后续所有命令帧都会发给这个 ID。 */
  imu.can_id = can_id;
  /* 保存主站 ID，后续接收过滤时会用到这个值。 */
  imu.mst_id = mst_id;
  /* 绑定当前工程实际使用的 HAL CAN 句柄。 */
  imu.can_handle = hcan;
  /* 清零姿态缓存，避免上层读取到脏值。 */
  imu.pitch = 0.0f;
  /* 清零横滚角缓存。 */
  imu.roll = 0.0f;
  /* 清零航向角缓存。 */
  imu.yaw = 0.0f;
  /* 清零三轴角速度缓存。 */
  memset((void *)imu.gyro, 0, sizeof(imu.gyro));
  /* 清零三轴加速度缓存。 */
  memset((void *)imu.accel, 0, sizeof(imu.accel));
  /* 清零四元数缓存。 */
  memset((void *)imu.q, 0, sizeof(imu.q));
  /* 初始化温度缓存为 0。 */
  imu.cur_temp = 0.0f;
  /* 初始化更新标志为 0，表示上电后尚未收到有效数据。 */
  imu.update = 0U;
  /* 清零接收追踪结构，避免把历史工程残留误当成当前值。 */
  memset((void *)&imuRxTrace, 0, sizeof(imuRxTrace));
  /* 清零发送追踪结构，便于后续直接观察发送过程。 */
  memset((void *)&imuTxTrace, 0, sizeof(imuTxTrace));
}

/* 按例程协议格式组一帧 8 字节命令并通过 HAL CAN 发送出去。 */
static void imu_send_cmd(uint8_t reg_id, uint8_t ac, uint32_t data)
{
  /* 定义标准 CAN 发送头，用于描述一帧普通 11bit 数据帧。 */
  CAN_TxHeaderTypeDef tx_header;
  /* 定义邮箱号变量，用来接收 HAL 返回的邮箱索引。 */
  uint32_t tx_mailbox = 0U;
  /* 定义 HAL 返回状态，便于记录是否发送成功。 */
  HAL_StatusTypeDef hal_status;
  /* 按官方例程格式准备 8 字节命令帧缓存。 */
  uint8_t buf[8] = {0xCCU, reg_id, ac, 0xDDU, 0U, 0U, 0U, 0U};

  /* 如果当前还没有绑定有效 CAN 句柄，则直接记录失败并返回。 */
  if (imu.can_handle == NULL)
  {
    /* 发送失败计数加 1，方便在 watch 里直接看到。 */
    imuTxTrace.tx_err_count++;
    /* 记录最近一次 HAL 状态为错误。 */
    imuTxTrace.last_hal_status = (uint32_t)HAL_ERROR;
    /* 由于没有句柄，错误码记录为 0。 */
    imuTxTrace.last_hal_error = 0U;
    /* 记录最近一次尝试发送的时刻。 */
    imuTxTrace.last_tx_tick = IMU_GetTick();
    /* 直接结束本次发送。 */
    return;
  }

  /* 把 32bit 参数拷贝到命令帧最后 4 个字节，保持和例程相同的内存布局。 */
  memcpy((void *)&buf[4], (const void *)&data, sizeof(data));
  /* 保存最后一次发出的完整命令帧，方便状态页直接打印。 */
  memcpy((void *)imuTxTrace.last_frame, (const void *)buf, sizeof(buf));
  /* 保存最后一次发送的寄存器号。 */
  imuTxTrace.last_reg_id = reg_id;
  /* 保存最后一次发送的访问类型。 */
  imuTxTrace.last_access = ac;
  /* 保存最后一次发送携带的 32bit 负载。 */
  imuTxTrace.last_data = data;
  /* 保存最后一次发送时刻。 */
  imuTxTrace.last_tx_tick = IMU_GetTick();

  /* 设置标准帧 ID 为设备 ID。 */
  tx_header.StdId = imu.can_id;
  /* 扩展帧 ID 在标准帧模式下不使用，这里置零。 */
  tx_header.ExtId = 0U;
  /* 指定当前发送的是标准 11bit CAN 帧。 */
  tx_header.IDE = CAN_ID_STD;
  /* 指定当前发送的是数据帧而不是远程帧。 */
  tx_header.RTR = CAN_RTR_DATA;
  /* 指定当前发送长度固定为 8 字节。 */
  tx_header.DLC = 8U;
  /* 不使用时间戳全局时间标记。 */
  tx_header.TransmitGlobalTime = DISABLE;

  /* 如果当前至少有一个邮箱空闲，则尝试发送。 */
  if (HAL_CAN_GetTxMailboxesFreeLevel(imu.can_handle) > 0U)
  {
    /* 调用 HAL 发送接口，把一帧命令送入 CAN 邮箱。 */
    hal_status = HAL_CAN_AddTxMessage(imu.can_handle, &tx_header, buf, &tx_mailbox);
    /* 保存最近一次 HAL 发送状态。 */
    imuTxTrace.last_hal_status = (uint32_t)hal_status;
    /* 保存最近一次发送后的 CAN 错误码。 */
    imuTxTrace.last_hal_error = HAL_CAN_GetError(imu.can_handle);
    /* 如果 HAL 返回成功，则成功计数加 1。 */
    if (hal_status == HAL_OK)
    {
      /* 记录一次成功发送。 */
      imuTxTrace.tx_ok_count++;
    }
    else
    {
      /* 记录一次失败发送。 */
      imuTxTrace.tx_err_count++;
    }
  }
  else
  {
    /* 如果邮箱没有空位，则也记作一次发送失败。 */
    imuTxTrace.tx_err_count++;
    /* 记录最近一次 HAL 状态为忙。 */
    imuTxTrace.last_hal_status = (uint32_t)HAL_BUSY;
    /* 保存此刻的 CAN 错误码，便于后续分析是否总线异常。 */
    imuTxTrace.last_hal_error = HAL_CAN_GetError(imu.can_handle);
  }
}

/* 对外提供寄存器写接口，本质上只是把访问类型设置为写。 */
void imu_write_reg(uint8_t reg_id, uint32_t data)
{
  /* 发送一帧写寄存器命令。 */
  imu_send_cmd(reg_id, CMD_WRITE, data);
}

/* 对外提供寄存器读接口，本质上只是把访问类型设置为读。 */
void imu_read_reg(uint8_t reg_id)
{
  /* 发送一帧读寄存器命令。 */
  imu_send_cmd(reg_id, CMD_READ, 0U);
}

/* 发送 IMU 重启命令。 */
void imu_reboot(void)
{
  /* 往重启寄存器写 0 即可触发重启。 */
  imu_write_reg(REBOOT_IMU, 0U);
}

/* 发送加速度校准命令。 */
void imu_accel_calibration(void)
{
  /* 往加速度校准寄存器写 0 触发校准。 */
  imu_write_reg(ACCEL_CALI, 0U);
}

/* 发送陀螺仪校准命令。 */
void imu_gyro_calibration(void)
{
  /* 往陀螺仪校准寄存器写 0 触发校准。 */
  imu_write_reg(GYRO_CALI, 0U);
}

/* 切换 IMU 的通信端口。 */
void imu_change_com_port(imu_com_port_e port)
{
  /* 把目标通信端口枚举值写入切换寄存器。 */
  imu_write_reg(CHANGE_COM, (uint32_t)port);
}

/* 设置主动模式下的上报延时。 */
void imu_set_active_mode_delay(uint32_t delay)
{
  /* 把延时时间直接写入对应寄存器。 */
  imu_write_reg(SET_DELAY, delay);
}

/* 切换到主动上报模式。 */
void imu_change_to_active(void)
{
  /* 往模式切换寄存器写 1 表示主动模式。 */
  imu_write_reg(CHANGE_ACTIVE, 1U);
}

/* 切换到请求应答模式。 */
void imu_change_to_request(void)
{
  /* 往模式切换寄存器写 0 表示请求模式。 */
  imu_write_reg(CHANGE_ACTIVE, 0U);
}

/* 设置 IMU 的 CAN 波特率。 */
void imu_set_baud(imu_baudrate_e baud)
{
  /* 把波特率枚举值写入对应寄存器。 */
  imu_write_reg(SET_BAUD, (uint32_t)baud);
}

/* 设置 IMU 设备 CAN ID。 */
void imu_set_can_id(uint8_t can_id)
{
  /* 把新的设备 ID 写入对应寄存器。 */
  imu_write_reg(SET_CAN_ID, (uint32_t)can_id);
}

/* 设置 IMU 主站 ID。 */
void imu_set_mst_id(uint8_t mst_id)
{
  /* 把新的主站 ID 写入对应寄存器。 */
  imu_write_reg(SET_MST_ID, (uint32_t)mst_id);
}

/* 保存当前参数到设备内部。 */
void imu_save_parameters(void)
{
  /* 往保存参数寄存器写 0 触发保存。 */
  imu_write_reg(SAVE_PARAM, 0U);
}

/* 恢复设备默认参数。 */
void imu_restore_settings(void)
{
  /* 往恢复默认寄存器写 0 触发恢复。 */
  imu_write_reg(RESTORE_SETTING, 0U);
}

/* 请求一帧加速度数据。 */
void imu_request_accel(void)
{
  /* 读取加速度数据寄存器。 */
  imu_read_reg(ACCEL_DATA);
}

/* 请求一帧角速度数据。 */
void imu_request_gyro(void)
{
  /* 读取角速度数据寄存器。 */
  imu_read_reg(GYRO_DATA);
}

/* 请求一帧欧拉角数据。 */
void imu_request_euler(void)
{
  /* 读取欧拉角数据寄存器。 */
  imu_read_reg(EULER_DATA);
}

/* 请求一帧四元数数据。 */
void imu_request_quat(void)
{
  /* 读取四元数数据寄存器。 */
  imu_read_reg(QUAT_DATA);
}

/* 解析一帧加速度数据，并更新 imu.accel[]。 */
static void IMU_UpdateAccel(const uint8_t *pData)
{
  /* 定义临时数组，用于存放三轴 16bit 原始编码值。 */
  uint16_t accel[3];
  /* 按协议格式解析 X 轴加速度原始值。 */
  accel[0] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
  /* 按协议格式解析 Y 轴加速度原始值。 */
  accel[1] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
  /* 按协议格式解析 Z 轴加速度原始值。 */
  accel[2] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
  /* 把 X 轴编码值映射回真实物理量。 */
  imu.accel[0] = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
  /* 把 Y 轴编码值映射回真实物理量。 */
  imu.accel[1] = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
  /* 把 Z 轴编码值映射回真实物理量。 */
  imu.accel[2] = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

/* 解析一帧角速度数据，并更新 imu.gyro[]。 */
static void IMU_UpdateGyro(const uint8_t *pData)
{
  /* 定义临时数组，用于存放三轴 16bit 原始编码值。 */
  uint16_t gyro[3];
  /* 按协议格式解析 X 轴角速度原始值。 */
  gyro[0] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
  /* 按协议格式解析 Y 轴角速度原始值。 */
  gyro[1] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
  /* 按协议格式解析 Z 轴角速度原始值。 */
  gyro[2] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
  /* 把 X 轴编码值映射回真实物理量。 */
  imu.gyro[0] = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
  /* 把 Y 轴编码值映射回真实物理量。 */
  imu.gyro[1] = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
  /* 把 Z 轴编码值映射回真实物理量。 */
  imu.gyro[2] = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

/* 解析一帧欧拉角数据，并更新 imu.pitch/imu.yaw/imu.roll。 */
static void IMU_UpdateEuler(const uint8_t *pData)
{
  /* 定义临时数组，用于存放三个 16bit 欧拉角原始编码值。 */
  int euler[3];
  /* 按协议格式解析俯仰角原始值。 */
  euler[0] = ((int)pData[3] << 8) | pData[2];
  /* 按协议格式解析航向角原始值。 */
  euler[1] = ((int)pData[5] << 8) | pData[4];
  /* 按协议格式解析横滚角原始值。 */
  euler[2] = ((int)pData[7] << 8) | pData[6];
  /* 把俯仰角编码值映射回 degree。 */
  imu.pitch = uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
  /* 把航向角编码值映射回 degree。 */
  imu.yaw = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
  /* 把横滚角编码值映射回 degree。 */
  imu.roll = uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

/* 解析一帧四元数数据，并更新 imu.q[]。 */
static void IMU_UpdateQuaternion(const uint8_t *pData)
{
  /* 定义四个临时变量，用于存放压缩打包的四元数编码值。 */
  int w;
  /* 定义 X 分量临时编码值。 */
  int x;
  /* 定义 Y 分量临时编码值。 */
  int y;
  /* 定义 Z 分量临时编码值。 */
  int z;

  /* 按协议格式解析 W 分量 14bit 编码值。 */
  w = ((int)pData[1] << 6) | ((pData[2] & 0xF8) >> 2);
  /* 按协议格式解析 X 分量 14bit 编码值。 */
  x = ((pData[2] & 0x03) << 12) | ((int)pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
  /* 按协议格式解析 Y 分量 14bit 编码值。 */
  y = ((pData[4] & 0x0F) << 10) | ((int)pData[5] << 2) | ((pData[6] & 0xC0) >> 6);
  /* 按协议格式解析 Z 分量 14bit 编码值。 */
  z = ((pData[6] & 0x3F) << 8) | pData[7];

  /* 把 W 分量编码值映射回四元数浮点值。 */
  imu.q[0] = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
  /* 把 X 分量编码值映射回四元数浮点值。 */
  imu.q[1] = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
  /* 把 Y 分量编码值映射回四元数浮点值。 */
  imu.q[2] = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
  /* 把 Z 分量编码值映射回四元数浮点值。 */
  imu.q[3] = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
}

/* 驱动统一数据入口，完全仿照例程：根据 data[0] 决定把这一帧送给哪类解析器。 */
void IMU_UpdateData(const uint8_t *pData)
{
  /* 如果输入指针为空，则直接返回，避免空指针访问。 */
  if (pData == NULL)
  {
    /* 结束本次解析。 */
    return;
  }

  /* 保存最后一次收到的完整 8 字节原始帧。 */
  memcpy((void *)imuRxTrace.last_frame, (const void *)pData, 8U);
  /* 保存最后一次收到的数据类型。 */
  imuRxTrace.last_frame_type = pData[0];
  /* 保存最后一次收到的长度，当前协议固定为 8。 */
  imuRxTrace.last_frame_len = 8U;
  /* 以 16bit 方式保存前两个字节的原始值。 */
  imuRxTrace.raw_word[0] = (uint16_t)(((uint16_t)pData[1] << 8) | pData[0]);
  /* 以 16bit 方式保存中间两个字节的原始值。 */
  imuRxTrace.raw_word[1] = (uint16_t)(((uint16_t)pData[3] << 8) | pData[2]);
  /* 以 16bit 方式保存后续两个字节的原始值。 */
  imuRxTrace.raw_word[2] = (uint16_t)(((uint16_t)pData[5] << 8) | pData[4]);
  /* 以 16bit 方式保存最后两个字节的原始值。 */
  imuRxTrace.raw_word[3] = (uint16_t)(((uint16_t)pData[7] << 8) | pData[6]);
  /* 接收成功计数加 1。 */
  imuRxTrace.update_count++;
  /* 记录最后一次收到数据时刻。 */
  imuRxTrace.last_update_tick = IMU_GetTick();

  /* 根据首字节的数据类型把帧分发到对应解析函数。 */
  switch (pData[0])
  {
    /* 类型 1 表示当前这一帧是加速度数据。 */
    case 1U:
      /* 调用加速度解析函数。 */
      IMU_UpdateAccel(pData);
      /* 结束当前分支。 */
      break;

    /* 类型 2 表示当前这一帧是角速度数据。 */
    case 2U:
      /* 调用角速度解析函数。 */
      IMU_UpdateGyro(pData);
      /* 结束当前分支。 */
      break;

    /* 类型 3 表示当前这一帧是欧拉角数据。 */
    case 3U:
      /* 调用欧拉角解析函数。 */
      IMU_UpdateEuler(pData);
      /* 结束当前分支。 */
      break;

    /* 类型 4 表示当前这一帧是四元数数据。 */
    case 4U:
      /* 调用四元数解析函数。 */
      IMU_UpdateQuaternion(pData);
      /* 结束当前分支。 */
      break;

    /* 其他值表示当前帧不属于已知数据类型。 */
    default:
      /* 不对未知类型做解析，仅保留原始追踪信息。 */
      break;
  }

  /* 标记驱动对象已经收到过新数据。 */
  imu.update = 1U;
}
