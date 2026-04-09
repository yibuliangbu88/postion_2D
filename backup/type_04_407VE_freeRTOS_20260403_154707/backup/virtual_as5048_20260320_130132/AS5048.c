#include "AS5048.h"

#include "spi.h"

#include <string.h>

AS5048 AS5048s[AS5048_NUMBER];
volatile as5047_diag_t as5047Diag[AS5048_NUMBER] = {0};
volatile spi_loopback_summary_t spi1LoopbackSummary = {0};
volatile spi_loopback_summary_t spi2LoopbackSummary = {0};

static AS5048 *AS5047P_GetDevice(int id);
static void AS5047P_ResetDiag(uint8_t index);
static void AS5047P_PushHistory(uint8_t index, uint16_t raw_word);
static void AS5047P_ShortDelay(uint32_t nop_count);
static uint8_t AS5047P_IsEvenParity16(uint16_t word);
static uint16_t AS5047P_BuildFrame(uint8_t is_read, uint16_t payload);
static HAL_StatusTypeDef AS5047P_ConfigSpi(SPI_HandleTypeDef *hspi, uint32_t phase);
static HAL_StatusTypeDef AS5047P_TransferWord(AS5048 *dev, uint16_t tx_word, uint16_t *rx_word);
static HAL_StatusTypeDef AS5047P_ReadPipeline(AS5048 *dev,
                                              uint16_t reg_addr,
                                              uint32_t phase,
                                              uint8_t nop_is_read,
                                              uint16_t *rx_dummy,
                                              uint16_t *rx_frame);
static void AS5047P_RecordBusinessRead(uint8_t index,
                                       uint16_t reg_addr,
                                       uint16_t cmd_word,
                                       uint16_t nop_word,
                                       uint16_t rx_dummy,
                                       uint16_t rx_frame);
static void AS5047P_RecordErrflRead(uint8_t index,
                                    uint16_t cmd_word,
                                    uint16_t nop_word,
                                    uint16_t rx_dummy,
                                    uint16_t rx_frame);
static void AS5047P_RecordCompareRead(uint8_t index,
                                      uint16_t cmd_word,
                                      uint16_t nop_word,
                                      uint16_t rx_dummy,
                                      uint16_t rx_frame);
static void AS5047P_ClearErrflIfNeeded(AS5048 *dev, uint16_t raw_frame);

static AS5048 *AS5047P_GetDevice(int id)
{
  if ((id == 1) && (APP_AS5047_SPI1_ENABLE == 0U))
  {
    return NULL;
  }

  if ((id == 2) && (APP_AS5047_SPI2_ENABLE == 0U))
  {
    return NULL;
  }

  if ((id <= 0) || (id > (int)AS5048_NUMBER))
  {
    return NULL;
  }

  return &AS5048s[id - 1];
}

static void AS5047P_ResetDiag(uint8_t index)
{
  uint8_t history_index;

  (void)memset((void *)&as5047Diag[index], 0, sizeof(as5047Diag[index]));

  for (history_index = 0U; history_index < AS5047P_RX_HISTORY_SIZE; history_index++)
  {
    as5047Diag[index].rx_history[history_index] = 0U;
  }
}

static void AS5047P_PushHistory(uint8_t index, uint16_t raw_word)
{
  uint8_t write_index;

  write_index = as5047Diag[index].rx_history_head;
  if (write_index >= AS5047P_RX_HISTORY_SIZE)
  {
    write_index = 0U;
  }

  as5047Diag[index].rx_history[write_index] = raw_word;
  write_index++;
  if (write_index >= AS5047P_RX_HISTORY_SIZE)
  {
    write_index = 0U;
  }
  as5047Diag[index].rx_history_head = write_index;
}

static void AS5047P_ShortDelay(uint32_t nop_count)
{
  volatile uint32_t delay_index;

  for (delay_index = 0U; delay_index < nop_count; delay_index++)
  {
    __NOP();
  }
}

/*
 * 偶校验判断：
 * 返回 1 表示 16bit 里面“1”的数量是偶数。
 */
static uint8_t AS5047P_IsEvenParity16(uint16_t word)
{
  uint8_t parity;
  uint8_t bit_index;

  parity = 0U;
  for (bit_index = 0U; bit_index < 16U; bit_index++)
  {
    parity ^= (uint8_t)((word >> bit_index) & 0x1U);
  }

  return (uint8_t)(parity == 0U);
}

/*
 * 组装一帧 AS5047P 命令：
 * bit15: 偶校验位
 * bit14: 读写位，1 为读，0 为写/NOP
 * bit13:0: 地址或数据
 */
static uint16_t AS5047P_BuildFrame(uint8_t is_read, uint16_t payload)
{
  uint16_t frame;
  uint8_t bit_index;
  uint8_t parity;

  frame = (uint16_t)(payload & AS5047P_DATA_MASK);
  if (is_read != 0U)
  {
    frame |= AS5047P_CMD_READ_BIT;
  }

  parity = 0U;
  for (bit_index = 0U; bit_index < 15U; bit_index++)
  {
    parity ^= (uint8_t)((frame >> bit_index) & 0x1U);
  }

  if (parity != 0U)
  {
    frame |= AS5047P_CMD_PARITY_BIT;
  }

  return frame;
}

/*
 * 把 SPI 强制配置为 AS5047P 所需模式：
 * - 主机模式
 * - 双线全双工
 * - 16bit
 * - CPOL=0, CPHA=1
 * - 软件片选
 * - MSB first
 */
static HAL_StatusTypeDef AS5047P_ConfigSpi(SPI_HandleTypeDef *hspi, uint32_t phase)
{
  if (hspi == NULL)
  {
    return HAL_ERROR;
  }

  hspi->Init.Mode = SPI_MODE_MASTER;
  hspi->Init.Direction = SPI_DIRECTION_2LINES;
  hspi->Init.DataSize = SPI_DATASIZE_16BIT;
  hspi->Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi->Init.CLKPhase = phase;
  hspi->Init.NSS = SPI_NSS_SOFT;
  hspi->Init.BaudRatePrescaler = AS5047P_SPI_PRESCALER;
  hspi->Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi->Init.TIMode = SPI_TIMODE_DISABLE;
  hspi->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi->Init.CRCPolynomial = 10U;

  (void)HAL_SPI_DeInit(hspi);
  return HAL_SPI_Init(hspi);
}

/*
 * 发送并接收一个 16bit 原始字。
 * 这里每次都手动控制 CS，保持读写路径最直接。
 */
static HAL_StatusTypeDef AS5047P_TransferWord(AS5048 *dev, uint16_t tx_word, uint16_t *rx_word)
{
  HAL_StatusTypeDef status;
  uint16_t rx_local;
  uint8_t index;

  if ((dev == NULL) || (dev->spi_number == NULL) || (dev->GPIOx == NULL))
  {
    return HAL_ERROR;
  }

  index = (uint8_t)(dev->AS5048_ID - 1U);
  rx_local = 0U;

  HAL_GPIO_WritePin(dev->GPIOx, dev->GPIO_Pin, GPIO_PIN_RESET);
  AS5047P_ShortDelay(AS5047P_CS_GUARD_NOP_COUNT);

  status = HAL_SPI_TransmitReceive(dev->spi_number,
                                   (uint8_t *)&tx_word,
                                   (uint8_t *)&rx_local,
                                   1U,
                                   AS5047P_SPI_TIMEOUT_MS);

  AS5047P_ShortDelay(AS5047P_CS_GUARD_NOP_COUNT);
  HAL_GPIO_WritePin(dev->GPIOx, dev->GPIO_Pin, GPIO_PIN_SET);
  AS5047P_ShortDelay(AS5047P_CS_GUARD_NOP_COUNT);

  as5047Diag[index].hal_status_last = (uint32_t)status;
  as5047Diag[index].hal_error_last = HAL_SPI_GetError(dev->spi_number);
  as5047Diag[index].last_raw_rx = rx_local;
  AS5047P_PushHistory(index, rx_local);

  if (rx_word != NULL)
  {
    *rx_word = rx_local;
  }

  return status;
}

/*
 * 按 AS5047P 两帧流水线协议读取寄存器：
 * 第 1 帧：发送读命令，收到上一条命令的返回值
 * 第 2 帧：发送 NOP，收到本次目标寄存器的返回值
 *
 * 这一版默认使用“读 NOP”方式，即第二帧继续发送 READ|NOP。
 * 这是为了和很多 AS5047P 参考实现保持一致。
 */
static HAL_StatusTypeDef AS5047P_ReadPipeline(AS5048 *dev,
                                              uint16_t reg_addr,
                                              uint32_t phase,
                                              uint8_t nop_is_read,
                                              uint16_t *rx_dummy,
                                              uint16_t *rx_frame)
{
  HAL_StatusTypeDef status;
  uint16_t cmd_word;
  uint16_t nop_word;
  uint16_t dummy_local;
  uint16_t frame_local;
  uint8_t index;

  if (dev == NULL)
  {
    return HAL_ERROR;
  }

  index = (uint8_t)(dev->AS5048_ID - 1U);
  cmd_word = AS5047P_BuildFrame(1U, reg_addr);
  nop_word = AS5047P_BuildFrame(nop_is_read, AS5047P_REG_NOP);
  dummy_local = 0U;
  frame_local = 0U;

  as5047Diag[index].last_request_reg = reg_addr;
  as5047Diag[index].last_cmd_word = cmd_word;
  as5047Diag[index].last_nop_word = nop_word;
  as5047Diag[index].last_rx_dummy = 0U;
  as5047Diag[index].last_rx_raw_frame = 0U;

  status = AS5047P_ConfigSpi(dev->spi_number, phase);
  if (status != HAL_OK)
  {
    as5047Diag[index].hal_status_last = (uint32_t)status;
    as5047Diag[index].hal_error_last = HAL_SPI_GetError(dev->spi_number);
    return status;
  }

  status = AS5047P_TransferWord(dev, cmd_word, &dummy_local);
  if (status != HAL_OK)
  {
    return status;
  }

  AS5047P_ShortDelay(AS5047P_INTERFRAME_NOP_COUNT);

  status = AS5047P_TransferWord(dev, nop_word, &frame_local);
  if (status != HAL_OK)
  {
    return status;
  }

  as5047Diag[index].last_rx_dummy = dummy_local;
  as5047Diag[index].last_rx_raw_frame = frame_local;

  if (rx_dummy != NULL)
  {
    *rx_dummy = dummy_local;
  }

  if (rx_frame != NULL)
  {
    *rx_frame = frame_local;
  }

  return HAL_OK;
}

static void AS5047P_RecordBusinessRead(uint8_t index,
                                       uint16_t reg_addr,
                                       uint16_t cmd_word,
                                       uint16_t nop_word,
                                       uint16_t rx_dummy,
                                       uint16_t rx_frame)
{
  as5047Diag[index].last_request_reg = reg_addr;
  as5047Diag[index].sensor_cmd_word = cmd_word;
  as5047Diag[index].sensor_nop_word = nop_word;
  as5047Diag[index].sensor_rx_dummy = rx_dummy;
  as5047Diag[index].sensor_rx_raw_frame = rx_frame;
  as5047Diag[index].sensor_value_14bit = (uint16_t)(rx_frame & AS5047P_DATA_MASK);

  /* 新版驱动不走软件 SPI，明确置 0。 */
  as5047Diag[index].softspi_active = 0U;
  as5047Diag[index].softspi_cmd_word = 0U;
  as5047Diag[index].softspi_nop_word = 0U;
  as5047Diag[index].softspi_rx_dummy = 0U;
  as5047Diag[index].softspi_rx_raw_frame = 0U;
  as5047Diag[index].softspi_value_14bit = 0U;
}

static void AS5047P_RecordCompareRead(uint8_t index,
                                      uint16_t cmd_word,
                                      uint16_t nop_word,
                                      uint16_t rx_dummy,
                                      uint16_t rx_frame)
{
  as5047Diag[index].compare_cmd_word = cmd_word;
  as5047Diag[index].compare_nop_word = nop_word;
  as5047Diag[index].compare_rx_dummy = rx_dummy;
  as5047Diag[index].compare_rx_raw_frame = rx_frame;
  as5047Diag[index].compare_value_14bit = (uint16_t)(rx_frame & AS5047P_DATA_MASK);
}

static void AS5047P_RecordErrflRead(uint8_t index,
                                    uint16_t cmd_word,
                                    uint16_t nop_word,
                                    uint16_t rx_dummy,
                                    uint16_t rx_frame)
{
  as5047Diag[index].errfl_cmd_word = cmd_word;
  as5047Diag[index].errfl_nop_word = nop_word;
  as5047Diag[index].errfl_rx_dummy = rx_dummy;
  as5047Diag[index].errfl_rx_raw_frame = rx_frame;
}

static void AS5047P_ClearErrflIfNeeded(AS5048 *dev, uint16_t raw_frame)
{
  uint16_t rx_dummy;
  uint16_t rx_frame;
  uint16_t cmd_word;
  uint16_t nop_word;
  uint8_t index;

#if (APP_AS5047_DISABLE_AUTO_ERRFL_CLEAR != 0U)
  (void)dev;
  (void)raw_frame;
  return;
#else
  if ((dev == NULL) || ((raw_frame & AS5047P_RSP_ERROR_FLAG) == 0U))
  {
    return;
  }

  index = (uint8_t)(dev->AS5048_ID - 1U);
  rx_dummy = 0U;
  rx_frame = 0U;

  if (AS5047P_ReadPipeline(dev,
                           AS5047P_REG_ERRFL,
                           APP_AS5047_PRIMARY_PHASE,
                           APP_AS5047_PRIMARY_NOP_IS_READ,
                           &rx_dummy,
                           &rx_frame) == HAL_OK)
  {
    cmd_word = AS5047P_BuildFrame(1U, AS5047P_REG_ERRFL);
    nop_word = AS5047P_BuildFrame(APP_AS5047_PRIMARY_NOP_IS_READ, AS5047P_REG_NOP);
    AS5047P_RecordErrflRead(index, cmd_word, nop_word, rx_dummy, rx_frame);
  }
#endif
}

void AS5048_init(int AS5048_ID, SPI_HandleTypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
  AS5048 *dev;
  uint8_t index;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);

  dev->AS5048_ID = AS5048_ID;
  dev->spi_number = spi;
  dev->GPIOx = GPIOx;
  dev->GPIO_Pin = GPIO_Pin;
  dev->angle = 0;
  dev->last_angle = 0;
  dev->total_angle = 0;
  dev->cirle = 0;
  dev->delta_dis = 0;

  AS5047P_ResetDiag(index);

  if ((GPIOx != NULL) && (GPIO_Pin != 0U))
  {
    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_SET);
  }

  if (AS5047P_ConfigSpi(spi, APP_AS5047_PRIMARY_PHASE) != HAL_OK)
  {
    as5047Diag[index].spi_err_count++;
    return;
  }

#if (APP_AS5047_SEND_BOOT_WORD_ENABLE != 0U)
  {
    uint16_t boot_rx;
    (void)AS5047P_TransferWord(dev, (uint16_t)APP_AS5047_BOOT_WORD, &boot_rx);
  }
#endif
}

uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress)
{
  AS5048 *dev;
  uint16_t rx_dummy;
  uint16_t raw_frame;
  uint16_t cmd_word;
  uint16_t nop_word;
  uint16_t compare_dummy;
  uint16_t compare_frame;
  uint16_t compare_cmd_word;
  uint16_t compare_nop_word;
  uint16_t data_value;
  uint8_t index;
  HAL_StatusTypeDef status;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return 0U;
  }

  index = (uint8_t)(AS5048_ID - 1U);
  rx_dummy = 0U;
  raw_frame = 0U;
  compare_dummy = 0U;
  compare_frame = 0U;
  data_value = (uint16_t)(dev->angle & AS5047P_DATA_MASK);
  cmd_word = AS5047P_BuildFrame(1U, registerAddress);
  nop_word = AS5047P_BuildFrame(APP_AS5047_PRIMARY_NOP_IS_READ, AS5047P_REG_NOP);
  compare_cmd_word = AS5047P_BuildFrame(1U, registerAddress);
  compare_nop_word = AS5047P_BuildFrame(APP_AS5047_COMPARE_NOP_IS_READ, AS5047P_REG_NOP);

  status = AS5047P_ReadPipeline(dev,
                                registerAddress,
                                APP_AS5047_PRIMARY_PHASE,
                                APP_AS5047_PRIMARY_NOP_IS_READ,
                                &rx_dummy,
                                &raw_frame);
  if (status != HAL_OK)
  {
    as5047Diag[index].spi_err_count++;
    return data_value;
  }

#if (APP_AS5047_COMPARE_ENABLE != 0U)
  if (AS5047P_ReadPipeline(dev,
                           registerAddress,
                           APP_AS5047_COMPARE_PHASE,
                           APP_AS5047_COMPARE_NOP_IS_READ,
                           &compare_dummy,
                           &compare_frame) == HAL_OK)
  {
    AS5047P_RecordCompareRead(index,
                              compare_cmd_word,
                              compare_nop_word,
                              compare_dummy,
                              compare_frame);
    (void)AS5047P_ConfigSpi(dev->spi_number, APP_AS5047_PRIMARY_PHASE);
  }
  else
  {
    as5047Diag[index].compare_cmd_word = compare_cmd_word;
    as5047Diag[index].compare_nop_word = compare_nop_word;
    as5047Diag[index].compare_rx_dummy = 0U;
    as5047Diag[index].compare_rx_raw_frame = 0U;
    as5047Diag[index].compare_value_14bit = 0U;
    (void)AS5047P_ConfigSpi(dev->spi_number, APP_AS5047_PRIMARY_PHASE);
  }
#else
  as5047Diag[index].compare_cmd_word = 0U;
  as5047Diag[index].compare_nop_word = 0U;
  as5047Diag[index].compare_rx_dummy = 0U;
  as5047Diag[index].compare_rx_raw_frame = 0U;
  as5047Diag[index].compare_value_14bit = 0U;
#endif

  if (registerAddress == AS5047P_REG_ERRFL)
  {
    AS5047P_RecordErrflRead(index, cmd_word, nop_word, rx_dummy, raw_frame);
  }
  else
  {
    AS5047P_RecordBusinessRead(index, registerAddress, cmd_word, nop_word, rx_dummy, raw_frame);
  }

  if (raw_frame == 0x0000U)
  {
    as5047Diag[index].raw_zero_count++;
  }

  if (raw_frame == 0xFFFFU)
  {
    as5047Diag[index].raw_ffff_count++;
  }

  if (AS5047P_IsEvenParity16(raw_frame) == 0U)
  {
    as5047Diag[index].parity_err_count++;
    as5047Diag[index].spi_err_count++;
    return data_value;
  }

  if ((raw_frame & AS5047P_RSP_ERROR_FLAG) != 0U)
  {
    as5047Diag[index].ef_err_count++;
    as5047Diag[index].spi_err_count++;
    AS5047P_ClearErrflIfNeeded(dev, raw_frame);
    return data_value;
  }

  data_value = (uint16_t)(raw_frame & AS5047P_DATA_MASK);
  as5047Diag[index].spi_ok_count++;
  return data_value;
}

void AS5048_getREGValue(const int AS5048_ID)
{
  AS5048 *dev;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return;
  }

  dev->angle = (int)AS5048_Read(AS5048_ID, AS5047P_REG_ANGLECOM);
}

/*
 * 保持与原工程一致的跨圈累计逻辑。
 */
void AS5048_dataUpdate(const int AS5048_ID)
{
  AS5048 *dev;
  int diff;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return;
  }

  diff = dev->angle - dev->last_angle;

  if (diff > 16000)
  {
    dev->cirle--;
    dev->total_angle = dev->angle + dev->cirle * 16384;
    dev->delta_dis = diff - 16384;
  }
  else if (diff < -16000)
  {
    dev->cirle++;
    dev->total_angle = dev->angle + dev->cirle * 16384;
    dev->delta_dis = diff + 16384;
  }
  else
  {
    dev->total_angle += diff;
    dev->delta_dis = diff;
  }

  dev->last_angle = dev->angle;
}

/*
 * 直接发两帧原始字，用于最基础的人工排查。
 */
void AS5048_Debug_RunSpiPatternTest(int AS5048_ID, uint16_t word0, uint16_t word1)
{
  AS5048 *dev;
  uint16_t rx_word;
  uint8_t index;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return;
  }

  index = (uint8_t)(AS5048_ID - 1U);
  rx_word = 0U;

  as5047Diag[index].last_cmd_word = word0;
  as5047Diag[index].last_nop_word = word1;

  (void)AS5047P_TransferWord(dev, word0, &rx_word);
  as5047Diag[index].last_rx_dummy = rx_word;

  (void)AS5047P_TransferWord(dev, word1, &rx_word);
  as5047Diag[index].last_rx_raw_frame = rx_word;
  as5047Diag[index].last_raw_rx = rx_word;
}

void AS5048_Debug_RunReadOnce(int AS5048_ID, uint16_t reg_addr)
{
  (void)AS5048_Read(AS5048_ID, reg_addr);
}

/*
 * 这一版驱动不再耦合复杂回环测试。
 * 保留空实现，避免外部链接出错。
 */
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
