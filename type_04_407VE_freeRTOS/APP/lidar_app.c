#include "lidar_app.h"

#include "TOF050C.h"
#include "cmsis_os.h"

#include <string.h>

/* Exponential smoothing factor for distance output.
 * 距离输出一阶低通滤波系数。 */
#define LIDAR_APP_FILTER_ALPHA              (0.30f)

/* Measurement-ready wait timeout in RTOS ticks.
 * 等待测量就绪超时，单位RTOS tick。 */
#define LIDAR_APP_READY_TIMEOUT_TICKS       (10U)

/* Internal one-shot measurement state machine.
 * 内部单次测距状态机。 */
typedef enum
{
  LIDAR_MEAS_IDLE = 0U,
  LIDAR_MEAS_WAIT_READY = 1U
} lidar_meas_state_t;

/* Global runtime state.
 * 全局运行状态。 */
static volatile lidar_app_state_t g_lidar_state;
static osMutexId_t g_lidar_state_mutex = NULL;
static lidar_meas_state_t g_meas_state = LIDAR_MEAS_IDLE;
static uint32_t g_meas_start_tick = 0U;

static uint8_t Lidar_App_IsRangeValid(uint16_t distance_mm)
{
  /* Step 1: check min/max range window.
     第1步：检查最小/最大有效窗口。 */
  return ((distance_mm >= LIDAR_APP_RANGE_MIN_MM) &&
          (distance_mm <= LIDAR_APP_RANGE_MAX_MM));
}

static void Lidar_App_UpdateState(uint16_t distance_mm, uint8_t valid)
{
  /* Step 1: lock shared state before write.
     第1步：写共享状态前加锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_lidar_state_mutex, osWaitForever);
  }

  /* Step 2: write raw distance and valid flag.
     第2步：写入原始距离与有效标志。 */
  g_lidar_state.raw_distance_mm = distance_mm;
  g_lidar_state.valid = valid;

  /* Step 3: only update filtered output when sample is valid.
     第3步：仅在样本有效时更新滤波输出。 */
  if (valid != 0U)
  {
    /* 3.1 first valid sample initializes filter output directly.
       3.1 首个有效样本直接初始化滤波值。 */
    if (g_lidar_state.sample_count == 0U)
    {
      g_lidar_state.filtered_distance_mm = (float)distance_mm;
    }
    else
    {
      /* 3.2 subsequent samples use exponential smoothing.
         3.2 后续样本使用指数平滑。 */
      g_lidar_state.filtered_distance_mm +=
          LIDAR_APP_FILTER_ALPHA * ((float)distance_mm - g_lidar_state.filtered_distance_mm);
    }

    /* 3.3 count valid samples.
       3.3 累计有效样本数量。 */
    g_lidar_state.sample_count++;

    /* 3.4 refresh update timestamp.
       3.4 更新时间戳。 */
    g_lidar_state.update_tick = osKernelGetTickCount();
  }

  /* Step 4: unlock shared state after write.
     第4步：写入完成后解锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexRelease(g_lidar_state_mutex);
  }
}

void Lidar_App_Init(void)
{
  /* Step 1: create mutex once.
     第1步：仅首次创建互斥锁。 */
  if (g_lidar_state_mutex == NULL)
  {
    g_lidar_state_mutex = osMutexNew(NULL);
  }

  /* Step 2: lock state before reset.
     第2步：状态清零前加锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_lidar_state_mutex, osWaitForever);
  }

  /* Step 3: clear state struct.
     第3步：清空状态结构体。 */
  (void)memset((void *)&g_lidar_state, 0, sizeof(g_lidar_state));

  /* Step 4: unlock after reset.
     第4步：清零后解锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexRelease(g_lidar_state_mutex);
  }

  /* Step 5: configure ToF timeout in driver.
     第5步：配置ToF驱动超时参数。 */
  VL6180X_SetTimeout(1U);

  /* Step 6: clear stale sensor interrupt flags.
     第6步：清除旧的传感器中断状态。 */
  VL6180X_Clear_Interrupt();

  /* Step 7: start one-shot ranging.
     第7步：启动一次单次测距。 */
  (void)VL6180X_Start_Range();

  /* Step 8: switch state machine to wait-ready.
     第8步：状态机切到等待就绪状态。 */
  g_meas_state = LIDAR_MEAS_WAIT_READY;

  /* Step 9: record start tick for timeout check.
     第9步：记录起始tick用于超时判断。 */
  g_meas_start_tick = osKernelGetTickCount();
}

void Lidar_App_TaskStep(void)
{
  /* Step 1: read current tick.
     第1步：读取当前tick。 */
  uint32_t now_tick = osKernelGetTickCount();

  /* Step 2: if in idle, (re)start one-shot measurement and return.
     第2步：若状态为空闲，重启单次测距并返回。 */
  if (g_meas_state == LIDAR_MEAS_IDLE)
  {
    VL6180X_Clear_Interrupt();
    (void)VL6180X_Start_Range();
    g_meas_state = LIDAR_MEAS_WAIT_READY;
    g_meas_start_tick = now_tick;
    return;
  }

  /* Step 3: poll ready flag from RESULT__INTERRUPT_STATUS_GPIO.
     第3步：轮询RESULT__INTERRUPT_STATUS_GPIO就绪标志。 */
  if ((VL6180X_ReadByte(RESULT__INTERRUPT_STATUS_GPIO) & 0x07U) == 0x04U)
  {
    /* 3.1 read raw range value (scaling=1 means mm).
       3.1 读取原始测距值（scaling=1即毫米）。 */
    uint16_t distance_mm = (uint16_t)VL6180_Read_Range();

    /* 3.2 evaluate validity against configured range window.
       3.2 根据有效范围判断样本有效性。 */
    uint8_t valid = Lidar_App_IsRangeValid(distance_mm);

    /* 3.3 publish sample to app state.
       3.3 将样本写入应用层状态。 */
    Lidar_App_UpdateState(distance_mm, valid);

    /* 3.4 clear interrupt and immediately trigger next one-shot.
       3.4 清中断并立刻启动下一次单次测距。 */
    VL6180X_Clear_Interrupt();
    (void)VL6180X_Start_Range();

    /* 3.5 refresh timeout baseline and return.
       3.5 刷新超时基准并返回。 */
    g_meas_start_tick = now_tick;
    return;
  }

  /* Step 4: if not ready for too long, restart one-shot measurement.
     第4步：若长时间未就绪，则重启单次测距流程。 */
  if ((now_tick - g_meas_start_tick) >= LIDAR_APP_READY_TIMEOUT_TICKS)
  {
    VL6180X_Clear_Interrupt();
    (void)VL6180X_Start_Range();
    g_meas_start_tick = now_tick;
  }
}

void Lidar_App_GetState(lidar_app_state_t *out_state)
{
  /* Step 1: null pointer guard.
     第1步：空指针保护。 */
  if (out_state == NULL)
  {
    return;
  }

  /* Step 2: lock shared state before copying.
     第2步：复制前加锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_lidar_state_mutex, osWaitForever);
  }

  /* Step 3: copy full state snapshot.
     第3步：复制完整状态快照。 */
  (void)memcpy(out_state, (const void *)&g_lidar_state, sizeof(lidar_app_state_t));

  /* Step 4: unlock after copy.
     第4步：复制后解锁。 */
  if (g_lidar_state_mutex != NULL)
  {
    (void)osMutexRelease(g_lidar_state_mutex);
  }
}
