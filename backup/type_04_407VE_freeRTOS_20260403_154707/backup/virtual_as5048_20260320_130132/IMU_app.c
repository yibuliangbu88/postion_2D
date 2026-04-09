#include "IMU_app.h"

#include "dm_imu.h"
#include "bsp_can.h"
#include "encode_app.h"
#include "message_app.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* Motion/slip thresholds.
 * 运动/打滑阈值。 */
#define IMU_APP_IMU_MOVE_ACC_MPS2           (0.15f)
#define IMU_APP_ENC_MOVE_SPEED_MMS          (20.0f)
#define IMU_APP_ACC_DIFF_SLIP_MMS2          (1800.0f)

/* Fusion factors.
 * 融合权重。 */
#define IMU_APP_ALPHA_ENCODER_NORMAL        (0.85f)
#define IMU_APP_ALPHA_ENCODER_SLIP          (0.25f)

/* Unit conversions and timing.
 * 单位换算与时间参数。 */
#define IMU_APP_DT_SEC                      (0.002f)       /* 500Hz */
#define IMU_APP_MPS2_TO_MMS2                (1000.0f)
#define IMU_APP_DEG2RAD                     (0.01745329252f)
#define IMU_APP_RX_TIMEOUT_MS               (50U)

/* DM_IMU vendor register IDs for temperature control.
 * DM_IMU温控寄存器ID（厂商命令寄存器）。
 * Note: if your IMU firmware uses different IDs, adjust here only.
 * 注意：若你的IMU固件寄存器不同，只需修改这里。 */
#define IMU_APP_TEMP_CTRL_REG_ENABLE        (0x30U)
#define IMU_APP_TEMP_CTRL_REG_TARGET        (0x31U)

/* Global runtime state.
 * 全局运行时状态。 */
static volatile imu_app_state_t g_imu_state;
static volatile uint32_t g_last_imu_rx_tick = 0U;
static float g_vel_from_imu_x_mms = 0.0f;
static float g_vel_from_imu_y_mms = 0.0f;
static osMutexId_t g_imu_state_mutex = NULL;
static volatile uint8_t g_temp_ctrl_enable = 0U;
static volatile uint16_t g_temp_ctrl_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;

/*
 * Classify current motion state from IMU + encoder observables.
 * 根据IMU和编码器观测量判定当前运动状态。
 */
static imu_app_motion_state_t IMU_App_ClassifyMotion(float imu_acc_x_mps2,
                                                     float imu_acc_y_mps2,
                                                     float enc_vel_x_mms,
                                                     float enc_vel_y_mms,
                                                     uint8_t slip_flag)
{
  /* Step 1: compute acceleration norm in body plane.
     第1步：计算机体平面加速度模长。 */
  float imu_acc_norm = sqrtf(imu_acc_x_mps2 * imu_acc_x_mps2 + imu_acc_y_mps2 * imu_acc_y_mps2);

  /* Step 2: compute encoder speed norm in body plane.
     第2步：计算编码器速度模长。 */
  float enc_speed_norm = sqrtf(enc_vel_x_mms * enc_vel_x_mms + enc_vel_y_mms * enc_vel_y_mms);

  /* Step 3: explicit slip has highest priority.
     第3步：若明确打滑，优先判定为打滑状态。 */
  if (slip_flag != 0U)
  {
    return IMU_APP_MOTION_SLIP;
  }

  /* Step 4: if accel or speed exceeds threshold, classify as moving.
     第4步：若加速度或速度超过阈值，判定为运动状态。 */
  if ((imu_acc_norm > IMU_APP_IMU_MOVE_ACC_MPS2) || (enc_speed_norm > IMU_APP_ENC_MOVE_SPEED_MMS))
  {
    return IMU_APP_MOTION_MOVING;
  }

  /* Step 5: otherwise classify as stationary.
     第5步：否则判定为静止状态。 */
  return IMU_APP_MOTION_STATIONARY;
}

void IMU_App_Init(void)
{
  /* Step 1: create mutex once for state read/write protection.
     第1步：仅首次创建互斥锁，保护状态读写。 */
  if (g_imu_state_mutex == NULL)
  {
    g_imu_state_mutex = osMutexNew(NULL);
  }

  /* Step 2: lock state before reset.
     第2步：重置状态前先加锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_imu_state_mutex, osWaitForever);
  }

  /* Step 3: clear fused output state.
     第3步：清空融合输出状态结构体。 */
  (void)memset((void *)&g_imu_state, 0, sizeof(g_imu_state));

  /* Step 4: initialize IMU receive freshness timestamp.
     第4步：初始化IMU接收新鲜度时间戳。 */
  g_last_imu_rx_tick = osKernelGetTickCount();

  /* Step 5: reset integrated velocity accumulators.
     第5步：清零IMU积分速度累加器。 */
  g_vel_from_imu_x_mms = 0.0f;
  g_vel_from_imu_y_mms = 0.0f;
  /* Keep temperature-control snapshot if it was preloaded by other module.
     保留可能由其他模块预加载的温控配置，避免在任务启动顺序变化时被覆盖。 */
  if (g_temp_ctrl_enable > 1U)
  {
    g_temp_ctrl_enable = 0U;
  }
  if (g_temp_ctrl_target_cdeg > IMU_APP_TEMP_CTRL_MAX_CDEG)
  {
    g_temp_ctrl_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  }

  /* Step 6: unlock state after initialization.
     第6步：初始化完成后解锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexRelease(g_imu_state_mutex);
  }

  /* Step 7: start configured IMU CAN reception path.
     第7步：按配置启动IMU对应CAN接收链路。 */
#if (MESSAGE_APP_CAN_PORT_IMU == MESSAGE_APP_CAN_PORT_CAN2)
  can2_filter_init();
#else
  can_filter_init();
#endif

  /* Step 8: force IMU to request mode (task actively polls euler/accel).
     第8步：将IMU切到查询模式（由任务主动请求欧拉角/加速度）。 */
  imu_change_to_request();

  /* Step 9: apply latest temperature-control snapshot to IMU registers.
     第9步：将当前温控配置快照同步到IMU寄存器。 */
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_ENABLE, (uint32_t)g_temp_ctrl_enable);
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_TARGET, (uint32_t)g_temp_ctrl_target_cdeg);
}

void IMU_App_TaskStep(void)
{
  /* Step 1: local snapshots and temporaries.
     第1步：定义局部快照与临时变量。 */
  encode_app_state_t enc_state;
  float imu_acc_x_mms2;
  float imu_acc_y_mms2;
  float imu_acc_z_mms2;
  float fused_vel_x_mms;
  float fused_vel_y_mms;
  float yaw_rad;
  float cos_yaw;
  float sin_yaw;
  float diff_ax;
  float diff_ay;
  float diff_a_norm;
  float alpha_enc;
  uint8_t slip_flag;

  /* Step 2: cache current tick for timeout checks.
     第2步：缓存当前tick用于超时判断。 */
  uint32_t now_tick = osKernelGetTickCount();

  /* Step 3: request new IMU data each 2ms loop.
     第3步：每个2ms周期请求一次IMU数据。 */
  imu_request_euler();
  imu_request_accel();

  /* Step 4: read latest encoder state snapshot.
     第4步：读取编码器最新状态快照。 */
  Encode_App_GetState(&enc_state);

  /* Step 5: convert IMU accel from m/s^2 to mm/s^2.
     第5步：将IMU加速度从m/s^2转换到mm/s^2。 */
  imu_acc_x_mms2 = imu.accel[0] * IMU_APP_MPS2_TO_MMS2;
  imu_acc_y_mms2 = imu.accel[1] * IMU_APP_MPS2_TO_MMS2;
  imu_acc_z_mms2 = imu.accel[2] * IMU_APP_MPS2_TO_MMS2;

  /* Step 6: integrate IMU acceleration to short-term velocity estimate.
     第6步：积分IMU加速度得到短时速度估计。 */
  g_vel_from_imu_x_mms += imu_acc_x_mms2 * IMU_APP_DT_SEC;
  g_vel_from_imu_y_mms += imu_acc_y_mms2 * IMU_APP_DT_SEC;

  /* Step 7: if IMU updates are stale, decay integrated velocity to limit drift.
     第7步：若IMU数据超时，衰减积分速度以抑制漂移。 */
  if ((now_tick - g_last_imu_rx_tick) > IMU_APP_RX_TIMEOUT_MS)
  {
    g_vel_from_imu_x_mms *= 0.9f;
    g_vel_from_imu_y_mms *= 0.9f;
  }

  /* Step 8: compare encoder acceleration with IMU acceleration.
     第8步：比较编码器加速度与IMU加速度。 */
  diff_ax = enc_state.acc_body_x_mms2 - imu_acc_x_mms2;
  diff_ay = enc_state.acc_body_y_mms2 - imu_acc_y_mms2;
  diff_a_norm = sqrtf(diff_ax * diff_ax + diff_ay * diff_ay);

  /* Step 9: determine slip by encoder slip flag or accel mismatch threshold.
     第9步：依据编码器打滑标志或加速度差阈值判断打滑。 */
  slip_flag = ((enc_state.slip_flag != 0U) || (diff_a_norm > IMU_APP_ACC_DIFF_SLIP_MMS2)) ? 1U : 0U;

  /* Step 10: choose adaptive encoder trust weight.
     第10步：根据打滑状态选择编码器权重。 */
  alpha_enc = (slip_flag != 0U) ? IMU_APP_ALPHA_ENCODER_SLIP : IMU_APP_ALPHA_ENCODER_NORMAL;

  /* Step 11: fuse body-frame velocity.
     第11步：融合机体坐标系速度。 */
  fused_vel_x_mms = alpha_enc * enc_state.vel_body_x_mms + (1.0f - alpha_enc) * g_vel_from_imu_x_mms;
  fused_vel_y_mms = alpha_enc * enc_state.vel_body_y_mms + (1.0f - alpha_enc) * g_vel_from_imu_y_mms;

  /* Step 12: convert yaw to radian then compute trig values.
     第12步：将航向角转弧度并计算三角函数。 */
  yaw_rad = imu.yaw * IMU_APP_DEG2RAD;
  cos_yaw = cosf(yaw_rad);
  sin_yaw = sinf(yaw_rad);

  /* Step 13: lock global state before write.
     第13步：写入全局状态前加锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_imu_state_mutex, osWaitForever);
  }

  /* Step 14: copy attitude and acceleration raw outputs.
     第14步：写入姿态与原始加速度输出。 */
  g_imu_state.yaw_deg = imu.yaw;
  g_imu_state.pitch_deg = imu.pitch;
  g_imu_state.roll_deg = imu.roll;
  g_imu_state.accel_x_mps2 = imu.accel[0];
  g_imu_state.accel_y_mps2 = imu.accel[1];
  g_imu_state.accel_z_mps2 = imu.accel[2];

  /* Step 15: publish fused body-frame velocity.
     第15步：写入融合后的机体系速度。 */
  g_imu_state.fused_vel_body_x_mms = fused_vel_x_mms;
  g_imu_state.fused_vel_body_y_mms = fused_vel_y_mms;

  /* Step 16: integrate fused velocity to world-frame position.
     第16步：将融合速度积分为世界系位置。 */
  g_imu_state.fused_pos_world_x_mm += (cos_yaw * fused_vel_x_mms - sin_yaw * fused_vel_y_mms) * IMU_APP_DT_SEC;
  g_imu_state.fused_pos_world_y_mm += (sin_yaw * fused_vel_x_mms + cos_yaw * fused_vel_y_mms) * IMU_APP_DT_SEC;

  /* Step 17: publish slip flag and motion classification.
     第17步：写入打滑标志与运动状态分类。 */
  g_imu_state.slip_flag = slip_flag;
  g_imu_state.motion_state = IMU_App_ClassifyMotion(imu_acc_x_mms2 / IMU_APP_MPS2_TO_MMS2,
                                                    imu_acc_y_mms2 / IMU_APP_MPS2_TO_MMS2,
                                                    enc_state.vel_body_x_mms,
                                                    enc_state.vel_body_y_mms,
                                                    slip_flag);

  /* Step 18: unlock global state.
     第18步：解锁全局状态。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexRelease(g_imu_state_mutex);
  }

  /* Step 19: keep z-acc temporary consumed to silence unused-warning.
     第19步：显式使用z向临时变量，避免编译器未使用告警。 */
  (void)imu_acc_z_mms2;
}

void IMU_App_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  /* Step 1: null pointer guard.
     第1步：空指针保护。 */
  if ((header == NULL) || (data == NULL))
  {
    return;
  }

  /* Step 2: only accept standard CAN frame.
     第2步：仅处理标准帧。 */
  if (header->IDE != CAN_ID_STD)
  {
    return;
  }

  /* Step 3: accept only IMU-related IDs.
     第3步：仅接受IMU相关ID。 */
  if ((header->StdId != imu.mst_id) && (header->StdId != imu.can_id))
  {
    return;
  }

  /* Step 4: require full 8-byte payload.
     第4步：要求完整8字节负载。 */
  if (header->DLC < 8U)
  {
    return;
  }

  /* Step 5: payload[0] must be known DM_IMU data type 1~4.
     第5步：payload[0]必须是DM_IMU已知数据类型1~4。 */
  if ((data[0] < 1U) || (data[0] > 4U))
  {
    return;
  }

  /* Step 6: parse payload into imu global object.
     第6步：解析载荷并更新imu全局对象。 */
  IMU_UpdateData(data);

  /* Step 7: mark imu data updated.
     第7步：标记IMU数据已更新。 */
  imu.update = 1U;

  /* Step 8: refresh IMU receive timestamp.
     第8步：刷新IMU接收时间戳。 */
  g_last_imu_rx_tick = osKernelGetTickCount();
}

void IMU_App_GetState(imu_app_state_t *out_state)
{
  /* Step 1: null pointer guard.
     第1步：空指针保护。 */
  if (out_state == NULL)
  {
    return;
  }

  /* Step 2: lock state before copying snapshot.
     第2步：复制快照前加锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_imu_state_mutex, osWaitForever);
  }

  /* Step 3: copy global state to caller buffer.
     第3步：将全局状态复制到调用方缓冲区。 */
  (void)memcpy(out_state, (const void *)&g_imu_state, sizeof(imu_app_state_t));

  /* Step 4: unlock state after copy.
     第4步：复制完成后解锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexRelease(g_imu_state_mutex);
  }
}

HAL_StatusTypeDef IMU_App_SetTempControl(uint8_t enable, uint16_t target_temp_cdeg)
{
  /* Step 1: validate input range.
     第1步：校验输入参数范围。 */
  if ((enable > 1U) ||
      (target_temp_cdeg > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return HAL_ERROR;
  }

  /* Step 2: lock shared state before updating config snapshot.
     第2步：更新配置快照前先加锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_imu_state_mutex, osWaitForever);
  }

  g_temp_ctrl_enable = enable;
  g_temp_ctrl_target_cdeg = target_temp_cdeg;

  /* Step 3: unlock after state update.
     第3步：状态更新后解锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexRelease(g_imu_state_mutex);
  }

  /* Step 4: send configuration command to DM_IMU.
     第4步：向DM_IMU下发温控配置命令。 */
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_ENABLE, (uint32_t)enable);
  imu_write_reg(IMU_APP_TEMP_CTRL_REG_TARGET, (uint32_t)target_temp_cdeg);

  return HAL_OK;
}

void IMU_App_GetTempControl(uint8_t *enable, uint16_t *target_temp_cdeg)
{
  /* Step 1: lock shared snapshot before reading.
     第1步：读取快照前加锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_imu_state_mutex, osWaitForever);
  }

  if (enable != NULL)
  {
    *enable = g_temp_ctrl_enable;
  }

  if (target_temp_cdeg != NULL)
  {
    *target_temp_cdeg = g_temp_ctrl_target_cdeg;
  }

  /* Step 2: unlock after copy.
     第2步：拷贝完成后解锁。 */
  if (g_imu_state_mutex != NULL)
  {
    (void)osMutexRelease(g_imu_state_mutex);
  }
}
