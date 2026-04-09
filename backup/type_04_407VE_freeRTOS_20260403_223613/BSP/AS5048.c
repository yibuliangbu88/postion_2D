#include "AS5048.h"

#include "spi.h"

#include <string.h>

#define AS5048_SPI_TIMEOUT_MS               (1000U)
#define AS5048_DATA_MASK                    (0x3FFFU)
#define AS5048_ERR_FLAG_MASK                (0x4000U)
#define AS5048_WRAP_THRESHOLD               (16000)
#define AS5048_FULL_SCALE_COUNT             (16384)

AS5048 AS5048s[AS5048_NUMBER];
volatile as5048_diag_t as5048Diag[AS5048_NUMBER] = {0};
volatile spi_loopback_summary_t spi1LoopbackSummary = {0};
volatile spi_loopback_summary_t spi2LoopbackSummary = {0};

static AS5048 *AS5048_GetDevice(int id)
{
  if ((id == 1) && (APP_AS5048_SPI1_ENABLE == 0U))
  {
    return NULL;
  }

  if ((id == 2) && (APP_AS5048_SPI2_ENABLE == 0U))
  {
    return NULL;
  }

  if ((id <= 0) || (id > (int)AS5048_NUMBER))
  {
    return NULL;
  }

  return &AS5048s[id - 1];
}

static void AS5048_ResetDiag(uint8_t index)
{
  (void)memset((void *)&as5048Diag[index], 0, sizeof(as5048Diag[index]));
}

/*
 * 计算 15bit 数据区的偶校验补位。
 * 目标是让整个 16bit SPI 帧中“1”的个数为偶数。
 */
static uint16_t AS5048_ApplyEvenParity(uint16_t frame_without_parity)
{
  uint16_t value;
  uint16_t parity;

  value = (uint16_t)(frame_without_parity & 0x7FFFU);
  parity = 0U;

  while (value != 0U)
  {
    parity ^= (uint16_t)(value & 0x0001U);
    value >>= 1U;
  }

  if (parity != 0U)
  {
    return (uint16_t)(frame_without_parity | 0x8000U);
  }

  return (uint16_t)(frame_without_parity & 0x7FFFU);
}

/*
 * 检查一个 16bit 字是否满足偶校验。
 * AS5048A 返回帧自身也带奇偶校验位，因此这里可以直接检查整帧。
 */
static uint8_t AS5048_IsEvenParityWord(uint16_t frame_word)
{
  uint16_t value;
  uint16_t parity;

  value = frame_word;
  parity = 0U;

  while (value != 0U)
  {
    parity ^= (uint16_t)(value & 0x0001U);
    value >>= 1U;
  }

  return (parity == 0U) ? 1U : 0U;
}

/*
 * 统一生成 AS5048A 读命令帧。
 * 兼容两种传参方式：
 * 1. 直接传寄存器地址，例如 0x3FFF；
 * 2. 传入历史代码里已经带 READ 位的旧式命令字。
 */
static uint16_t AS5048_PrepareReadFrame(uint16_t registerAddress)
{
  uint16_t frame_body;

  frame_body = (uint16_t)(registerAddress & 0x7FFFU);
  if ((frame_body & SPI_CMD_READ) == 0U)
  {
    frame_body = (uint16_t)((registerAddress & AS5048_DATA_MASK) | SPI_CMD_READ);
  }

  return AS5048_ApplyEvenParity(frame_body);
}

/* NOP 帧统一在这里生成，便于保持偶校验格式一致。 */
static uint16_t AS5048_PrepareNopFrame(void)
{
  return AS5048_ApplyEvenParity(SPI_NOP);
}

/*
 * 执行一次 16bit SPI 传输。
 * AS5048A 每 16 个时钟为一帧，因此这里每次只传一个 16bit 字，
 * 并在帧前后手动控制片选。
 */
static HAL_StatusTypeDef AS5048_TransferWord(AS5048 *device, uint16_t tx_word, uint16_t *rx_word)
{
  HAL_StatusTypeDef status;
  uint16_t tx_data;
  uint16_t rx_data;

  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return HAL_ERROR;
  }

  tx_data = tx_word;
  rx_data = 0U;

  HAL_GPIO_WritePin(device->GPIOx, device->GPIO_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(device->spi_number,
                                   (uint8_t *)&tx_data,
                                   (uint8_t *)&rx_data,
                                   1U,
                                   AS5048_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(device->GPIOx, device->GPIO_Pin, GPIO_PIN_SET);

  if (rx_word != NULL)
  {
    *rx_word = rx_data;
  }

  return status;
}

static void AS5048_RecordFrame(uint8_t index,
                               uint16_t registerAddress,
                               const uint8_t tx_frame[4],
                               const uint8_t rx_frame[4],
                               uint16_t raw_word,
                               uint16_t value_14bit,
                               uint8_t parity_ok,
                               uint8_t ef_flag,
                               HAL_StatusTypeDef status,
                               uint32_t hal_error)
{
  uint8_t byte_index;

  as5048Diag[index].last_register = registerAddress;
  as5048Diag[index].last_raw_word = raw_word;
  as5048Diag[index].last_value_14bit = value_14bit;
  as5048Diag[index].last_parity_ok = parity_ok;
  as5048Diag[index].last_ef_flag = ef_flag;
  as5048Diag[index].last_hal_status = (uint32_t)status;
  as5048Diag[index].last_hal_error = hal_error;

  for (byte_index = 0U; byte_index < 4U; byte_index++)
  {
    as5048Diag[index].last_tx_frame[byte_index] = tx_frame[byte_index];
    as5048Diag[index].last_rx_frame[byte_index] = rx_frame[byte_index];
  }

  if (status == HAL_OK)
  {
    as5048Diag[index].read_ok_count++;
  }
  else
  {
    as5048Diag[index].read_err_count++;
  }

  if (raw_word == 0x0000U)
  {
    as5048Diag[index].raw_zero_count++;
  }

  if (raw_word == 0xFFFFU)
  {
    as5048Diag[index].raw_ffff_count++;
  }

  if (parity_ok == 0U)
  {
    as5048Diag[index].parity_err_count++;
  }

  if (ef_flag != 0U)
  {
    as5048Diag[index].ef_err_count++;
  }
}

void AS5048_init(int AS5048_ID, SPI_HandleTypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
  AS5048 *device;
  uint8_t index;

  device = AS5048_GetDevice(AS5048_ID);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);

  device->AS5048_ID = AS5048_ID;
  device->spi_number = spi;
  device->GPIOx = GPIOx;
  device->GPIO_Pin = GPIO_Pin;
  device->angle = 0;
  device->last_angle = 0;
  device->total_angle = 0;
  device->cirle = 0;
  device->delta_dis = 0;

  AS5048_ResetDiag(index);

  if ((GPIOx != NULL) && (GPIO_Pin != 0U))
  {
    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_SET);
  }
}

uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress)
{
  AS5048 *device;
  uint8_t tx_frame[4];
  uint8_t rx_frame[4];
  HAL_StatusTypeDef status_cmd;
  HAL_StatusTypeDef status_nop;
  HAL_StatusTypeDef status;
  uint16_t cmd_word;
  uint16_t nop_word;
  uint16_t rx_cmd_word;
  uint16_t rx_data_word;
  uint16_t raw_word;
  uint16_t value_14bit;
  uint8_t index;
  uint8_t parity_ok;
  uint8_t ef_flag;

  device = AS5048_GetDevice(AS5048_ID);
  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return 0U;
  }

  index = (uint8_t)(AS5048_ID - 1U);
  cmd_word = AS5048_PrepareReadFrame(registerAddress);
  nop_word = AS5048_PrepareNopFrame();

  tx_frame[0] = (uint8_t)((cmd_word >> 8) & 0xFFU);
  tx_frame[1] = (uint8_t)(cmd_word & 0xFFU);
  tx_frame[2] = (uint8_t)((nop_word >> 8) & 0xFFU);
  tx_frame[3] = (uint8_t)(nop_word & 0xFFU);

  rx_cmd_word = 0U;
  rx_data_word = 0U;

  status_cmd = AS5048_TransferWord(device, cmd_word, &rx_cmd_word);
  if (status_cmd == HAL_OK)
  {
    status_nop = AS5048_TransferWord(device, nop_word, &rx_data_word);
  }
  else
  {
    status_nop = status_cmd;
  }

  status = (status_cmd != HAL_OK) ? status_cmd : status_nop;

  rx_frame[0] = (uint8_t)((rx_cmd_word >> 8) & 0xFFU);
  rx_frame[1] = (uint8_t)(rx_cmd_word & 0xFFU);
  rx_frame[2] = (uint8_t)((rx_data_word >> 8) & 0xFFU);
  rx_frame[3] = (uint8_t)(rx_data_word & 0xFFU);

  /* 第二帧返回的才是目标寄存器数据。 */
  raw_word = rx_data_word;
  value_14bit = (uint16_t)(raw_word & AS5048_DATA_MASK);
  parity_ok = AS5048_IsEvenParityWord(raw_word);
  ef_flag = ((raw_word & AS5048_ERR_FLAG_MASK) != 0U) ? 1U : 0U;

  AS5048_RecordFrame(index,
                     registerAddress,
                     tx_frame,
                     rx_frame,
                     raw_word,
                     value_14bit,
                     parity_ok,
                     ef_flag,
                     status,
                     HAL_SPI_GetError(device->spi_number));

  if (status != HAL_OK)
  {
    return 0U;
  }

  /*
   * 如果返回帧奇偶校验不对，说明这一帧本身就不可信。
   * 这里返回 0，具体是否采用由上层再决定。
   */
  if (parity_ok == 0U)
  {
    return 0U;
  }

  return value_14bit;
}

void AS5048_getREGValue(const int AS5048_ID)
{
  AS5048 *device;
  uint8_t index;
  uint16_t agc_value;
  uint16_t mag_value;
  uint16_t angle_value;

  device = AS5048_GetDevice(AS5048_ID);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);

  /*
   * 先读 AGC/诊断寄存器，再读 MAG，最后读 ANGLE。
   * 这样调试时可以同时看到：
   * 1. 磁场是否建立完成；
   * 2. 磁场是否过强/过弱；
   * 3. 当前角度字是否可信。
   */
  agc_value = AS5048_Read(AS5048_ID, SPI_REG_AGC);
  as5048Diag[index].last_agc_raw_word = as5048Diag[index].last_raw_word;
  as5048Diag[index].agc_parity_ok = as5048Diag[index].last_parity_ok;
  as5048Diag[index].agc_value = (uint16_t)(agc_value & 0x00FFU);
  /*
   * AS5048A DIAAGC/AGC 返回字的高 4bit 为诊断位，低 8bit 为 AGC：
   * bit11 = OCF
   * bit10 = COF
   * bit9  = CompLow
   * bit8  = CompHigh
   *
   * 之前这里把顺序按 8->11 正向拆了，导致 OCF/CompHigh 被反着解释，
   * 从而把本来有效的角度误判成无效。
   */
  as5048Diag[index].ocf = (uint8_t)((agc_value >> 11) & 0x01U);
  as5048Diag[index].cof = (uint8_t)((agc_value >> 10) & 0x01U);
  as5048Diag[index].comp_low = (uint8_t)((agc_value >> 9) & 0x01U);
  as5048Diag[index].comp_high = (uint8_t)((agc_value >> 8) & 0x01U);

  mag_value = AS5048_Read(AS5048_ID, SPI_REG_MAG);
  as5048Diag[index].last_mag_raw_word = as5048Diag[index].last_raw_word;
  as5048Diag[index].mag_parity_ok = as5048Diag[index].last_parity_ok;
  as5048Diag[index].mag_value = (uint16_t)(mag_value & 0x3FFFU);

  angle_value = AS5048_Read(AS5048_ID, SPI_REG_DATA);
  as5048Diag[index].last_angle_raw_word = as5048Diag[index].last_raw_word;
  as5048Diag[index].angle_parity_ok = as5048Diag[index].last_parity_ok;

  /*
   * 只有在下面条件同时满足时，才把本次角度写入上层：
   * 1. 返回帧奇偶校验正确；
   * 2. 当前帧没有 EF 错误标志；
   * 3. OCF=1，说明偏置/跟踪链路已经建立；
   * 4. COF=0，说明没有发生 CORDIC 溢出。
   */
  if ((as5048Diag[index].angle_parity_ok != 0U) &&
      (as5048Diag[index].last_ef_flag == 0U) &&
      (as5048Diag[index].ocf != 0U) &&
      (as5048Diag[index].cof == 0U))
  {
    as5048Diag[index].angle_valid = 1U;
    device->angle = (int)(angle_value & AS5048_DATA_MASK);
  }
  else
  {
    as5048Diag[index].angle_valid = 0U;
    as5048Diag[index].invalid_angle_count++;
  }
}

void AS5048_UpdateAngleFast(const int AS5048_ID)
{
  AS5048 *device;
  uint8_t index;
  uint16_t angle_value;

  device = AS5048_GetDevice(AS5048_ID);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);
  angle_value = AS5048_Read(AS5048_ID, SPI_REG_DATA);
  as5048Diag[index].last_angle_raw_word = as5048Diag[index].last_raw_word;
  as5048Diag[index].angle_parity_ok = as5048Diag[index].last_parity_ok;

  if ((as5048Diag[index].angle_parity_ok != 0U) &&
      (as5048Diag[index].last_ef_flag == 0U))
  {
    as5048Diag[index].angle_valid = 1U;
    device->angle = (int)(angle_value & AS5048_DATA_MASK);
  }
  else
  {
    as5048Diag[index].angle_valid = 0U;
    as5048Diag[index].invalid_angle_count++;
  }
}
void AS5048_dataUpdate(const int AS5048_ID)
{
  AS5048 *device;
  uint8_t index;
  int diff;
  int corrected_diff;

  device = AS5048_GetDevice(AS5048_ID);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);

  /*
   * diff 表示本周期角度增量。
   * 因为编码器是 14bit 环形计数，所以要处理跨零点回卷。
   */
  diff = device->angle - device->last_angle;
  corrected_diff = diff;

  if (corrected_diff > AS5048_WRAP_THRESHOLD)
  {
    corrected_diff -= AS5048_FULL_SCALE_COUNT;
  }
  else if (corrected_diff < -AS5048_WRAP_THRESHOLD)
  {
    corrected_diff += AS5048_FULL_SCALE_COUNT;
  }

  /*
   * 单周期允许的最大有效步长保护。
   * 如果某次 SPI 读数抖成了离谱跳变，就直接丢弃本次样本，
   * 避免把异常角度积分成几百毫米的位置尖峰。
   */
  as5048Diag[index].last_delta_raw = corrected_diff;
  if ((corrected_diff > (int)APP_AS5048_MAX_VALID_STEP_CNT) ||
      (corrected_diff < -(int)APP_AS5048_MAX_VALID_STEP_CNT))
  {
    as5048Diag[index].delta_reject_count++;
    device->angle = device->last_angle;
    device->delta_dis = 0;
    return;
  }

  if (diff > AS5048_WRAP_THRESHOLD)
  {
    device->cirle--;
    device->total_angle = device->angle + device->cirle * AS5048_FULL_SCALE_COUNT;
    device->delta_dis = diff - AS5048_FULL_SCALE_COUNT;
  }
  else if (diff < -AS5048_WRAP_THRESHOLD)
  {
    device->cirle++;
    device->total_angle = device->angle + device->cirle * AS5048_FULL_SCALE_COUNT;
    device->delta_dis = diff + AS5048_FULL_SCALE_COUNT;
  }
  else
  {
    device->total_angle += diff;
    device->delta_dis = diff;
  }

  device->last_angle = device->angle;
}

void AS5048_Debug_RunSpiPatternTest(int AS5048_ID, uint16_t word0, uint16_t word1)
{
  AS5048 *device;
  uint8_t tx_frame[4];
  uint8_t rx_frame[4];
  uint8_t index;
  HAL_StatusTypeDef status0;
  HAL_StatusTypeDef status1;
  HAL_StatusTypeDef status;
  uint16_t rx0;
  uint16_t rx1;
  uint16_t raw_word;

  device = AS5048_GetDevice(AS5048_ID);
  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);
  tx_frame[0] = (uint8_t)((word0 >> 8) & 0xFFU);
  tx_frame[1] = (uint8_t)(word0 & 0xFFU);
  tx_frame[2] = (uint8_t)((word1 >> 8) & 0xFFU);
  tx_frame[3] = (uint8_t)(word1 & 0xFFU);

  rx0 = 0U;
  rx1 = 0U;
  status0 = AS5048_TransferWord(device, word0, &rx0);
  if (status0 == HAL_OK)
  {
    status1 = AS5048_TransferWord(device, word1, &rx1);
  }
  else
  {
    status1 = status0;
  }

  status = (status0 != HAL_OK) ? status0 : status1;
  rx_frame[0] = (uint8_t)((rx0 >> 8) & 0xFFU);
  rx_frame[1] = (uint8_t)(rx0 & 0xFFU);
  rx_frame[2] = (uint8_t)((rx1 >> 8) & 0xFFU);
  rx_frame[3] = (uint8_t)(rx1 & 0xFFU);
  raw_word = rx1;

  AS5048_RecordFrame(index,
                     word0,
                     tx_frame,
                     rx_frame,
                     raw_word,
                     (uint16_t)(raw_word & AS5048_DATA_MASK),
                     AS5048_IsEvenParityWord(raw_word),
                     ((raw_word & AS5048_ERR_FLAG_MASK) != 0U) ? 1U : 0U,
                     status,
                     HAL_SPI_GetError(device->spi_number));
}

void AS5048_Debug_RunReadOnce(int AS5048_ID, uint16_t reg_addr)
{
  (void)AS5048_Read(AS5048_ID, reg_addr);
}

void AS5048_Debug_RunSpi1LoopbackCheck(void)
{
  (void)memset((void *)&spi1LoopbackSummary, 0, sizeof(spi1LoopbackSummary));
}

void AS5048_Debug_RunSpi2LoopbackCheck(void)
{
  (void)memset((void *)&spi2LoopbackSummary, 0, sizeof(spi2LoopbackSummary));
}

void AS5048_Debug_RunBootSelfTest(void)
{
  AS5048_Debug_RunSpi1LoopbackCheck();
  AS5048_Debug_RunSpi2LoopbackCheck();
}
