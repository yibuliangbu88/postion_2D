#include "AS5048.h"

#include "app_build_config.h"
#include "spi.h"

AS5048 AS5048s[AS5048_NUMBER];

/*
 * 每一路编码器都保留一份最近的通信诊断信息。
 * 这样在 Keil Watch 中直接看 `as5047Diag[0]` / `as5047Diag[1]`
 * 就能知道最近一次命令、回包、错误计数和原始帧历史。
 */
volatile as5047_diag_t as5047Diag[AS5048_NUMBER] = {0};

/*
 * SPI1 / SPI2 回环测试摘要。
 * 这里只保留最终最关键的测试结果，避免再堆一堆分散的全局变量。
 */
volatile spi_loopback_summary_t spi1LoopbackSummary = {0};
volatile spi_loopback_summary_t spi2LoopbackSummary = {0};

static uint8_t AS5047P_IsEvenParity16(uint16_t word);
static uint16_t AS5047P_BuildFrame(uint8_t is_read, uint16_t payload);
static HAL_StatusTypeDef AS5047P_ConfigSpi(SPI_HandleTypeDef *hspi);
static HAL_StatusTypeDef AS5047P_ConfigSpiLoopback(SPI_HandleTypeDef *hspi,
                                                   uint32_t data_size,
                                                   uint32_t phase,
                                                   uint32_t first_bit);
static HAL_StatusTypeDef AS5047P_TransferWord(AS5048 *dev, uint16_t tx_word, uint16_t *rx_word);
static HAL_StatusTypeDef AS5047P_ReadRegisterRaw(AS5048 *dev,
                                                 uint16_t reg_addr,
                                                 uint16_t *rx_dummy,
                                                 uint16_t *rx_frame);
static void AS5047P_ClearErrorIfNeeded(AS5048 *dev, uint16_t raw_frame);
static AS5048 *AS5047P_GetDevice(int id);
static void AS5047P_ResetDiag(uint8_t index);
static void AS5047P_PushRxHistory(uint8_t index, uint16_t rx_word);
static void AS5048_Debug_RunGpioLoopback(GPIO_TypeDef *gpio,
                                         uint16_t out_pin,
                                         uint16_t in_pin,
                                         SPI_HandleTypeDef *hspi,
                                         uint32_t alternate,
                                         spi_loopback_summary_t *summary);
static void AS5048_Debug_RunSpiLoopback(SPI_HandleTypeDef *hspi,
                                        GPIO_TypeDef *cs_gpio,
                                        uint16_t cs_pin,
                                        spi_loopback_summary_t *summary);
static void AS5048_Debug_RunSpi1GpioLoopbackCheck(void);
static void AS5048_Debug_RunSpi2GpioLoopbackCheck(void);

static AS5048 *AS5047P_GetDevice(int id)
{
  if ((id <= 0) || (id > (int)AS5048_NUMBER))
  {
    return NULL;
  }

  return &AS5048s[id - 1];
}

static void AS5047P_ResetDiag(uint8_t index)
{
  uint8_t history_index;

  as5047Diag[index].last_request_reg = 0U;
  as5047Diag[index].last_cmd_word = 0U;
  as5047Diag[index].last_nop_word = 0U;
  as5047Diag[index].last_rx_dummy = 0U;
  as5047Diag[index].last_rx_raw_frame = 0U;
  as5047Diag[index].last_raw_rx = 0U;
  as5047Diag[index].sensor_cmd_word = 0U;
  as5047Diag[index].sensor_nop_word = 0U;
  as5047Diag[index].sensor_rx_dummy = 0U;
  as5047Diag[index].sensor_rx_raw_frame = 0U;
  as5047Diag[index].sensor_value_14bit = 0U;
  as5047Diag[index].errfl_cmd_word = 0U;
  as5047Diag[index].errfl_nop_word = 0U;
  as5047Diag[index].errfl_rx_dummy = 0U;
  as5047Diag[index].errfl_rx_raw_frame = 0U;
  as5047Diag[index].rx_history_head = 0U;
  as5047Diag[index].spi_ok_count = 0U;
  as5047Diag[index].spi_err_count = 0U;
  as5047Diag[index].parity_err_count = 0U;
  as5047Diag[index].ef_err_count = 0U;
  as5047Diag[index].raw_zero_count = 0U;
  as5047Diag[index].raw_ffff_count = 0U;
  as5047Diag[index].hal_status_last = 0U;
  as5047Diag[index].hal_error_last = 0U;

  for (history_index = 0U; history_index < (uint8_t)(sizeof(as5047Diag[index].rx_history) / sizeof(as5047Diag[index].rx_history[0])); history_index++)
  {
    as5047Diag[index].rx_history[history_index] = 0U;
  }
}

static void AS5047P_PushRxHistory(uint8_t index, uint16_t rx_word)
{
  uint8_t history_size;
  uint8_t write_index;

  history_size = (uint8_t)(sizeof(as5047Diag[index].rx_history) / sizeof(as5047Diag[index].rx_history[0]));
  write_index = as5047Diag[index].rx_history_head;
  if (write_index >= history_size)
  {
    write_index = 0U;
  }

  as5047Diag[index].rx_history[write_index] = rx_word;
  write_index++;
  if (write_index >= history_size)
  {
    write_index = 0U;
  }
  as5047Diag[index].rx_history_head = write_index;
}

/*
 * AS5047P 使用偶校验。
 * 返回 1 表示整个 16bit 数据中“1”的数量为偶数。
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
 * 组装一帧 AS5047P SPI 命令。
 * bit15: 偶校验位
 * bit14: 读写标志，1 为读，0 为写/NOP
 * bit13~0: 寄存器地址或写入数据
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
 * 正常工作模式下的 SPI 配置。
 * AS5047P 要求模式 1：CPOL=0, CPHA=1，这里对应 HAL 的 2EDGE。
 */
static HAL_StatusTypeDef AS5047P_ConfigSpi(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return HAL_ERROR;
  }

  hspi->Init.Mode = SPI_MODE_MASTER;
  hspi->Init.Direction = SPI_DIRECTION_2LINES;
  hspi->Init.DataSize = SPI_DATASIZE_16BIT;
  hspi->Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi->Init.CLKPhase = SPI_PHASE_2EDGE;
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
 * 回环测试会切换不同的数据宽度、边沿和位序，因此单独抽一个配置函数。
 */
static HAL_StatusTypeDef AS5047P_ConfigSpiLoopback(SPI_HandleTypeDef *hspi,
                                                   uint32_t data_size,
                                                   uint32_t phase,
                                                   uint32_t first_bit)
{
  if (hspi == NULL)
  {
    return HAL_ERROR;
  }

  hspi->Init.Mode = SPI_MODE_MASTER;
  hspi->Init.Direction = SPI_DIRECTION_2LINES;
  hspi->Init.DataSize = data_size;
  hspi->Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi->Init.CLKPhase = phase;
  hspi->Init.NSS = SPI_NSS_SOFT;
  hspi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi->Init.FirstBit = first_bit;
  hspi->Init.TIMode = SPI_TIMODE_DISABLE;
  hspi->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi->Init.CRCPolynomial = 10U;

  (void)HAL_SPI_DeInit(hspi);
  return HAL_SPI_Init(hspi);
}

/*
 * 发送并接收 1 个 16bit 原始字。
 * 这是排查问题最关键的地方，因此每次收发都会记录：
 * 1. HAL 返回值
 * 2. HAL 错误码
 * 3. 本次收到的原始 16bit 数据
 */
static HAL_StatusTypeDef AS5047P_TransferWord(AS5048 *dev, uint16_t tx_word, uint16_t *rx_word)
{
  HAL_StatusTypeDef status;
  uint16_t rx_local;
  uint8_t index;
  volatile uint32_t delay_cnt;

  if ((dev == NULL) || (dev->spi_number == NULL) || (dev->GPIOx == NULL))
  {
    return HAL_ERROR;
  }

  index = (uint8_t)(dev->AS5048_ID - 1U);
  rx_local = 0U;

  HAL_GPIO_WritePin(dev->GPIOx, dev->GPIO_Pin, GPIO_PIN_RESET);
  for (delay_cnt = 0U; delay_cnt < AS5047P_CS_GUARD_NOP_COUNT; delay_cnt++)
  {
    __NOP();
  }

  status = HAL_SPI_TransmitReceive(dev->spi_number,
                                   (uint8_t *)&tx_word,
                                   (uint8_t *)&rx_local,
                                   1U,
                                   AS5047P_SPI_TIMEOUT_MS);

  for (delay_cnt = 0U; delay_cnt < AS5047P_CS_GUARD_NOP_COUNT; delay_cnt++)
  {
    __NOP();
  }
  HAL_GPIO_WritePin(dev->GPIOx, dev->GPIO_Pin, GPIO_PIN_SET);
  for (delay_cnt = 0U; delay_cnt < AS5047P_CS_GUARD_NOP_COUNT; delay_cnt++)
  {
    __NOP();
  }

  as5047Diag[index].hal_status_last = (uint32_t)status;
  as5047Diag[index].hal_error_last = HAL_SPI_GetError(dev->spi_number);
  as5047Diag[index].last_raw_rx = rx_local;
  AS5047P_PushRxHistory(index, rx_local);

  if (rx_word != NULL)
  {
    *rx_word = rx_local;
  }

  return status;
}

/*
 * AS5047P 读寄存器需要两次传输：
 * 1. 发读命令，收到的是上一条命令的返回值，记为 dummy
 * 2. 发 NOP，收到这次目标寄存器真正的数据
 */
static HAL_StatusTypeDef AS5047P_ReadRegisterRaw(AS5048 *dev,
                                                 uint16_t reg_addr,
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
  nop_word = AS5047P_BuildFrame(0U, AS5047P_NOP_FRAME);
  dummy_local = 0U;
  frame_local = 0U;

  as5047Diag[index].last_request_reg = reg_addr;
  as5047Diag[index].last_cmd_word = cmd_word;
  as5047Diag[index].last_nop_word = nop_word;

  status = AS5047P_TransferWord(dev, cmd_word, &dummy_local);
  if (status != HAL_OK)
  {
    return status;
  }

  status = AS5047P_TransferWord(dev, nop_word, &frame_local);
  if (status != HAL_OK)
  {
    return status;
  }

  as5047Diag[index].last_rx_dummy = dummy_local;
  as5047Diag[index].last_rx_raw_frame = frame_local;

  if (reg_addr == AS5047P_REG_ERRFL)
  {
    /*
     * ERRFL 读数单独保存，避免正常传感器读数被清错流程覆盖。
     * 这样可以直接区分：
     * 1. 目标寄存器本身返回了什么
     * 2. 后续清 ERRFL 时又返回了什么
     */
    as5047Diag[index].errfl_cmd_word = cmd_word;
    as5047Diag[index].errfl_nop_word = nop_word;
    as5047Diag[index].errfl_rx_dummy = dummy_local;
    as5047Diag[index].errfl_rx_raw_frame = frame_local;
  }
  else
  {
    /*
     * 非 ERRFL 的业务读数统一记到 sensor_* 字段。
     * 当前主要用于观察角度寄存器读回来的原始帧是否正确。
     */
    as5047Diag[index].sensor_cmd_word = cmd_word;
    as5047Diag[index].sensor_nop_word = nop_word;
    as5047Diag[index].sensor_rx_dummy = dummy_local;
    as5047Diag[index].sensor_rx_raw_frame = frame_local;
    as5047Diag[index].sensor_value_14bit = (uint16_t)(frame_local & AS5047P_DATA_MASK);
  }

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

/*
 * 当 AS5047P 返回 EF 错误标志时，再读一次 ERRFL 寄存器清错。
 */
static void AS5047P_ClearErrorIfNeeded(AS5048 *dev, uint16_t raw_frame)
{
  uint16_t clear_dummy;
  uint16_t clear_frame;

  if ((raw_frame & AS5047P_RSP_EF_BIT) == 0U)
  {
    return;
  }

  clear_dummy = 0U;
  clear_frame = 0U;
  (void)AS5047P_ReadRegisterRaw(dev, AS5047P_REG_ERRFL, &clear_dummy, &clear_frame);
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

  if ((dev->GPIOx != NULL) && (dev->GPIO_Pin != 0U))
  {
    HAL_GPIO_WritePin(dev->GPIOx, dev->GPIO_Pin, GPIO_PIN_SET);
  }

  if (AS5047P_ConfigSpi(dev->spi_number) != HAL_OK)
  {
    as5047Diag[index].spi_err_count++;
    return;
  }

#if (APP_AS5047_SEND_BOOT_WORD_ENABLE != 0U)
  {
    uint16_t boot_rx;

    boot_rx = 0U;
    (void)AS5047P_TransferWord(dev, (uint16_t)APP_AS5047_BOOT_WORD, &boot_rx);
  }
#endif
}

/*
 * 读取指定寄存器，并完成基础有效性检查。
 * 如果本次原始帧异常，则返回上一次已保存的 angle，
 * 这样上层不会因为一次脉冲干扰就立刻跳变。
 */
uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress)
{
  AS5048 *dev;
  uint16_t rx_dummy;
  uint16_t raw_frame;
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
  data_value = 0U;

  status = AS5047P_ReadRegisterRaw(dev, registerAddress, &rx_dummy, &raw_frame);
  if (status != HAL_OK)
  {
    as5047Diag[index].spi_err_count++;
    return (uint16_t)(dev->angle & AS5047P_DATA_MASK);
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
    return (uint16_t)(dev->angle & AS5047P_DATA_MASK);
  }

  if ((raw_frame & AS5047P_RSP_EF_BIT) != 0U)
  {
    as5047Diag[index].ef_err_count++;
    as5047Diag[index].spi_err_count++;
    AS5047P_ClearErrorIfNeeded(dev, raw_frame);
    return (uint16_t)(dev->angle & AS5047P_DATA_MASK);
  }

  data_value = (uint16_t)(raw_frame & AS5047P_DATA_MASK);
  as5047Diag[index].spi_ok_count++;
  return data_value;
}

/*
 * 读出当前单圈角度寄存器。
 */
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
 * 根据当前角度和上一次角度计算跨圈累计量。
 * 这里延续你工程原来的阈值和变量含义，不改上层行为。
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
 * 手动发两帧原始字，用于你在调试时直接比较 SPI 回包。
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
  as5047Diag[index].sensor_cmd_word = word0;
  as5047Diag[index].sensor_nop_word = word1;
  as5047Diag[index].sensor_rx_dummy = as5047Diag[index].last_rx_dummy;
  as5047Diag[index].sensor_rx_raw_frame = rx_word;
  as5047Diag[index].sensor_value_14bit = (uint16_t)(rx_word & AS5047P_DATA_MASK);
}

/*
 * 手动读一次寄存器，方便在 Watch 窗口里直接观察最近的命令和回包。
 */
void AS5048_Debug_RunReadOnce(int AS5048_ID, uint16_t reg_addr)
{
  AS5048 *dev;
  uint16_t rx_dummy;
  uint16_t rx_frame;

  dev = AS5047P_GetDevice(AS5048_ID);
  if (dev == NULL)
  {
    return;
  }

  rx_dummy = 0U;
  rx_frame = 0U;
  (void)AS5047P_ReadRegisterRaw(dev, reg_addr, &rx_dummy, &rx_frame);
}

/*
 * SPI 短接回环测试。
 * summary->pass_mask 的定义：
 * bit0: 16bit + 2EDGE + MSB 测试通过
 * bit1: 16bit + 1EDGE + MSB 测试通过
 * bit2: 8bit  + 2EDGE + MSB 测试通过
 * bit3: 8bit  + 1EDGE + MSB 测试通过
 * bit8: 16bit + 2EDGE + LSB 连续测试通过
 */
static void AS5048_Debug_RunSpiLoopback(SPI_HandleTypeDef *hspi,
                                        GPIO_TypeDef *cs_gpio,
                                        uint16_t cs_pin,
                                        spi_loopback_summary_t *summary)
{
  HAL_StatusTypeDef init_status;
  HAL_StatusTypeDef status0;
  HAL_StatusTypeDef status1;
  uint16_t test_tx[AS5047P_LOOPBACK_CASE_COUNT][2];
  uint16_t rx0;
  uint16_t rx1;
  uint8_t case_index;

  if ((hspi == NULL) || (summary == NULL))
  {
    return;
  }

  summary->tx_word[0] = 0x1234U;
  summary->tx_word[1] = 0xA5A5U;
  summary->rx_word[0] = 0U;
  summary->rx_word[1] = 0U;
  summary->status_word = 0U;
  summary->error_last = 0U;
  summary->pass_mask = 0U;

  for (case_index = 0U; case_index < AS5047P_LOOPBACK_CASE_COUNT; case_index++)
  {
    test_tx[case_index][0] = 0x1234U;
    test_tx[case_index][1] = 0xA5A5U;
  }

  if ((cs_gpio != NULL) && (cs_pin != 0U))
  {
    HAL_GPIO_WritePin(cs_gpio, cs_pin, GPIO_PIN_SET);
  }

  for (case_index = 0U; case_index < AS5047P_LOOPBACK_CASE_COUNT; case_index++)
  {
    uint32_t data_size;
    uint32_t phase;

    data_size = ((case_index & 0x02U) == 0U) ? SPI_DATASIZE_16BIT : SPI_DATASIZE_8BIT;
    phase = ((case_index & 0x01U) == 0U) ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;

    init_status = AS5047P_ConfigSpiLoopback(hspi, data_size, phase, SPI_FIRSTBIT_MSB);
    if (init_status != HAL_OK)
    {
      if (case_index == 0U)
      {
        summary->status_word = ((uint32_t)init_status << 16);
        summary->error_last = HAL_SPI_GetError(hspi);
      }
      continue;
    }

    rx0 = 0U;
    rx1 = 0U;
    if (data_size == SPI_DATASIZE_16BIT)
    {
      status0 = HAL_SPI_TransmitReceive(hspi,
                                        (uint8_t *)&test_tx[case_index][0],
                                        (uint8_t *)&rx0,
                                        1U,
                                        AS5047P_SPI_TIMEOUT_MS);
      status1 = HAL_SPI_TransmitReceive(hspi,
                                        (uint8_t *)&test_tx[case_index][1],
                                        (uint8_t *)&rx1,
                                        1U,
                                        AS5047P_SPI_TIMEOUT_MS);
    }
    else
    {
      uint8_t tx_buf[2];
      uint8_t rx_buf[2];

      tx_buf[0] = (uint8_t)((test_tx[case_index][0] >> 8) & 0xFFU);
      tx_buf[1] = (uint8_t)(test_tx[case_index][0] & 0xFFU);
      rx_buf[0] = 0U;
      rx_buf[1] = 0U;
      status0 = HAL_SPI_TransmitReceive(hspi, tx_buf, rx_buf, 2U, AS5047P_SPI_TIMEOUT_MS);
      rx0 = (uint16_t)(((uint16_t)rx_buf[0] << 8) | (uint16_t)rx_buf[1]);

      tx_buf[0] = (uint8_t)((test_tx[case_index][1] >> 8) & 0xFFU);
      tx_buf[1] = (uint8_t)(test_tx[case_index][1] & 0xFFU);
      rx_buf[0] = 0U;
      rx_buf[1] = 0U;
      status1 = HAL_SPI_TransmitReceive(hspi, tx_buf, rx_buf, 2U, AS5047P_SPI_TIMEOUT_MS);
      rx1 = (uint16_t)(((uint16_t)rx_buf[0] << 8) | (uint16_t)rx_buf[1]);
    }

    if (case_index == 0U)
    {
      summary->rx_word[0] = rx0;
      summary->rx_word[1] = rx1;
      summary->status_word = (((uint32_t)status0 & 0xFFFFU) << 16) | ((uint32_t)status1 & 0xFFFFU);
      summary->error_last = HAL_SPI_GetError(hspi);
    }

    if ((status0 == HAL_OK) && (status1 == HAL_OK) && (rx0 == test_tx[case_index][0]) && (rx1 == test_tx[case_index][1]))
    {
      summary->pass_mask |= (uint32_t)(1UL << case_index);
    }
  }

  /*
   * 再追加一组 LSB 模式连续测试。
   * 如果这一位通过，通常可以较明确排除“位序设错”的问题。
   */
  init_status = AS5047P_ConfigSpiLoopback(hspi, SPI_DATASIZE_16BIT, SPI_PHASE_2EDGE, SPI_FIRSTBIT_LSB);
  if (init_status == HAL_OK)
  {
    uint8_t repeat_ok;
    uint8_t repeat_index;

    repeat_ok = 1U;
    for (repeat_index = 0U; repeat_index < AS5047P_LOOPBACK_REPEAT_COUNT; repeat_index++)
    {
      uint16_t tx_word;
      uint16_t rx_word;

      tx_word = (uint16_t)(0xA500U | repeat_index);
      rx_word = 0U;
      status0 = HAL_SPI_TransmitReceive(hspi,
                                        (uint8_t *)&tx_word,
                                        (uint8_t *)&rx_word,
                                        1U,
                                        AS5047P_SPI_TIMEOUT_MS);
      if ((status0 != HAL_OK) || (rx_word != tx_word))
      {
        repeat_ok = 0U;
      }
    }

    if (repeat_ok != 0U)
    {
      summary->pass_mask |= (1UL << 8);
    }
  }

  (void)AS5047P_ConfigSpi(hspi);
}

/*
 * GPIO 级回环测试：
 * 1. MOSI 作为输出，MISO 作为输入
 * 2. 反过来再测一次
 * 通过这个测试可以区分“SPI 外设问题”和“引脚物理连接问题”。
 */
static void AS5048_Debug_RunGpioLoopback(GPIO_TypeDef *gpio,
                                         uint16_t out_pin,
                                         uint16_t in_pin,
                                         SPI_HandleTypeDef *hspi,
                                         uint32_t alternate,
                                         spi_loopback_summary_t *summary)
{
  GPIO_InitTypeDef gpio_init;
  uint8_t sample_index;
  volatile uint32_t delay_cnt;

  if ((gpio == NULL) || (hspi == NULL) || (summary == NULL))
  {
    return;
  }

  summary->gpio_pass_mask = 0U;
  summary->gpio_rev_pass_mask = 0U;

  for (sample_index = 0U; sample_index < AS5047P_LOOPBACK_REPEAT_COUNT; sample_index++)
  {
    summary->gpio_out_level[sample_index] = 0U;
    summary->gpio_in_level[sample_index] = 0U;
    summary->gpio_rev_out_level[sample_index] = 0U;
    summary->gpio_rev_in_level[sample_index] = 0U;
  }

  HAL_SPI_DeInit(hspi);
  HAL_GPIO_DeInit(gpio, out_pin | in_pin);

  gpio_init.Pin = out_pin;
  gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &gpio_init);

  gpio_init.Pin = in_pin;
  gpio_init.Mode = GPIO_MODE_INPUT;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &gpio_init);

  for (sample_index = 0U; sample_index < AS5047P_LOOPBACK_REPEAT_COUNT; sample_index++)
  {
    GPIO_PinState out_state;
    GPIO_PinState in_state;

    out_state = ((sample_index & 0x01U) == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(gpio, out_pin, out_state);
    for (delay_cnt = 0U; delay_cnt < AS5047P_CS_GUARD_NOP_COUNT; delay_cnt++)
    {
      __NOP();
    }

    in_state = HAL_GPIO_ReadPin(gpio, in_pin);
    summary->gpio_out_level[sample_index] = (uint8_t)out_state;
    summary->gpio_in_level[sample_index] = (uint8_t)in_state;
    if (in_state == out_state)
    {
      summary->gpio_pass_mask |= (uint32_t)(1UL << sample_index);
    }
  }

  HAL_GPIO_DeInit(gpio, out_pin | in_pin);

  gpio_init.Pin = in_pin;
  gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &gpio_init);

  gpio_init.Pin = out_pin;
  gpio_init.Mode = GPIO_MODE_INPUT;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &gpio_init);

  for (sample_index = 0U; sample_index < AS5047P_LOOPBACK_REPEAT_COUNT; sample_index++)
  {
    GPIO_PinState out_state;
    GPIO_PinState in_state;

    out_state = ((sample_index & 0x01U) == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(gpio, in_pin, out_state);
    for (delay_cnt = 0U; delay_cnt < AS5047P_CS_GUARD_NOP_COUNT; delay_cnt++)
    {
      __NOP();
    }

    in_state = HAL_GPIO_ReadPin(gpio, out_pin);
    summary->gpio_rev_out_level[sample_index] = (uint8_t)out_state;
    summary->gpio_rev_in_level[sample_index] = (uint8_t)in_state;
    if (in_state == out_state)
    {
      summary->gpio_rev_pass_mask |= (uint32_t)(1UL << sample_index);
    }
  }

  HAL_GPIO_DeInit(gpio, out_pin | in_pin);

  gpio_init.Pin = out_pin | in_pin;
  gpio_init.Mode = GPIO_MODE_AF_PP;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio_init.Alternate = alternate;
  HAL_GPIO_Init(gpio, &gpio_init);

  (void)AS5047P_ConfigSpiLoopback(hspi, SPI_DATASIZE_16BIT, SPI_PHASE_2EDGE, SPI_FIRSTBIT_MSB);
  (void)AS5047P_ConfigSpi(hspi);
}

static void AS5048_Debug_RunSpi1GpioLoopbackCheck(void)
{
  AS5048_Debug_RunGpioLoopback(GPIOA,
                               GPIO_PIN_7,
                               GPIO_PIN_6,
                               &hspi1,
                               GPIO_AF5_SPI1,
                               (spi_loopback_summary_t *)&spi1LoopbackSummary);
}

static void AS5048_Debug_RunSpi2GpioLoopbackCheck(void)
{
  AS5048_Debug_RunGpioLoopback(GPIOB,
                               GPIO_PIN_15,
                               GPIO_PIN_14,
                               &hspi2,
                               GPIO_AF5_SPI2,
                               (spi_loopback_summary_t *)&spi2LoopbackSummary);
}

void AS5048_Debug_RunSpi1LoopbackCheck(void)
{
  AS5048_Debug_RunSpiLoopback(&hspi1,
                              GPIOA,
                              GPIO_PIN_4,
                              (spi_loopback_summary_t *)&spi1LoopbackSummary);
}

void AS5048_Debug_RunSpi2LoopbackCheck(void)
{
  AS5048_Debug_RunSpiLoopback(&hspi2,
                              GPIOB,
                              GPIO_PIN_12,
                              (spi_loopback_summary_t *)&spi2LoopbackSummary);
}

/*
 * 上电时统一执行一次回环测试。
 * 如果你不想让它影响启动时间，可以后续在 main.c 再加开关控制。
 */
void AS5048_Debug_RunBootSelfTest(void)
{
  AS5048_Debug_RunSpi1LoopbackCheck();
  AS5048_Debug_RunSpi1GpioLoopbackCheck();
  AS5048_Debug_RunSpi2LoopbackCheck();
  AS5048_Debug_RunSpi2GpioLoopbackCheck();
}
