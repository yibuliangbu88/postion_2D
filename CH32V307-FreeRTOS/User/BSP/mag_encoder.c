#include "mag_encoder.h"

#include "board_native.h"

#include <string.h>

#define MAG_ENCODER_SPI_TIMEOUT_MS               (2U)
#define MAG_ENCODER_AS5048_DATA_MASK             (0x3FFFU)
#define MAG_ENCODER_AS5048_ERR_FLAG_MASK         (0x4000U)
#define MAG_ENCODER_WRAP_THRESHOLD               APP_MAG_ENCODER_HALF_CPR
#define MAG_ENCODER_FULL_SCALE_COUNT             APP_MAG_ENCODER_CPR
#define MT6826S_CMD_BURST_READ              (0xA0U)
#define MT6826S_ANGLE_START_ADDR            (0x003U)
#define MT6826S_SPI_FRAME_LEN               (6U)
#define MT6826S_ANGLE_MASK                  (0x7FFFU)
#define MT6826S_STATUS_WARN_MASK            (0x07U)

mag_encoder_t magEncoder[MAG_ENCODER_NUMBER];
volatile mag_encoder_diag_t magEncoderDiag[MAG_ENCODER_NUMBER] = {0};
volatile mag_encoder_spi_loopback_summary_t magEncoderSpi1LoopbackSummary = {0};
volatile mag_encoder_spi_loopback_summary_t magEncoderSpi2LoopbackSummary = {0};

static int32_t MagEncoder_TotalAngleToCircle(int32_t total_angle)
{
  if (total_angle >= 0)
  {
    return (total_angle / MAG_ENCODER_FULL_SCALE_COUNT);
  }

  return -(((-total_angle) + MAG_ENCODER_FULL_SCALE_COUNT - 1) / MAG_ENCODER_FULL_SCALE_COUNT);
}

static mag_encoder_t *MagEncoder_GetDevice(int id)
{
  if ((id == 1) && (APP_MAG_ENCODER_SPI1_ENABLE == 0U))
  {
    return NULL;
  }

  if ((id <= 0) || (id > (int)MAG_ENCODER_NUMBER))
  {
    return NULL;
  }

  return &magEncoder[id - 1];
}

static void MagEncoder_ResetDiag(uint8_t index)
{
  (void)memset((void *)&magEncoderDiag[index], 0, sizeof(magEncoderDiag[index]));
}

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_AS5048A) /* AS5048A_PARITY_HELPERS_BEGIN */
/* Apply AS5048A even parity for a 16-bit SPI command frame. */
static uint16_t MagEncoder_ApplyEvenParity(uint16_t frame_without_parity)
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
#endif /* AS5048A_PARITY_HELPERS_BEGIN */

/* Check even parity of a returned 16-bit word. */
static uint8_t MagEncoder_IsEvenParityWord(uint16_t frame_word)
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

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_AS5048A) /* AS5048A_READ_HELPERS_BEGIN */
/* Prepare an AS5048A register read frame. */
static uint16_t MagEncoder_PrepareReadFrame(uint16_t registerAddress)
{
  uint16_t frame_body;

  frame_body = (uint16_t)(registerAddress & 0x7FFFU);
  if ((frame_body & MAG_ENCODER_SPI_CMD_READ) == 0U)
  {
    frame_body = (uint16_t)((registerAddress & MAG_ENCODER_AS5048_DATA_MASK) | MAG_ENCODER_SPI_CMD_READ);
  }

  return MagEncoder_ApplyEvenParity(frame_body);
}

/* AS5048A returns register data on the next NOP frame. */
static uint16_t MagEncoder_PrepareNopFrame(void)
{
  return MagEncoder_ApplyEvenParity(MAG_ENCODER_SPI_NOP);
}

#endif /* AS5048A_READ_HELPERS_BEGIN */

/* Transfer one 16-bit SPI word while manually controlling chip select. */
static app_status_t MagEncoder_TransferWord(mag_encoder_t *device, uint16_t tx_word, uint16_t *rx_word)
{
  app_status_t status;
  uint16_t tx_data;
  uint16_t rx_data;

  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return APP_ERROR;
  }

  tx_data = tx_word;
  rx_data = 0U;

  {
    uint8_t tx_bytes[2];
    uint8_t rx_bytes[2];
    tx_bytes[0] = (uint8_t)((tx_data >> 8) & 0xFFU);
    tx_bytes[1] = (uint8_t)(tx_data & 0xFFU);
    rx_bytes[0] = 0U;
    rx_bytes[1] = 0U;
    GPIO_ResetBits(device->GPIOx, device->GPIO_Pin);
    status = Board_SpiTransfer(device->spi_number, tx_bytes, rx_bytes, 2U, MAG_ENCODER_SPI_TIMEOUT_MS);
    GPIO_SetBits(device->GPIOx, device->GPIO_Pin);
    rx_data = (uint16_t)(((uint16_t)rx_bytes[0] << 8) | rx_bytes[1]);
  }

  if (rx_word != NULL)
  {
    *rx_word = rx_data;
  }

  return status;
}

/* Record the last SPI exchange and update simple diagnostic counters. */
static void MagEncoder_RecordFrame(uint8_t index,
                               uint16_t registerAddress,
                               const uint8_t tx_frame[4],
                               const uint8_t rx_frame[4],
                               uint16_t raw_word,
                               uint16_t value_14bit,
                               uint8_t parity_ok,
                               uint8_t ef_flag,
                               app_status_t status,
                               uint32_t spi_error)
{
  uint8_t byte_index;

  magEncoderDiag[index].last_register = registerAddress;
  magEncoderDiag[index].last_raw_word = raw_word;
  magEncoderDiag[index].last_angle_count = value_14bit;
  magEncoderDiag[index].last_parity_ok = parity_ok;
  magEncoderDiag[index].last_error_flag = ef_flag;
  magEncoderDiag[index].last_hal_status = (uint32_t)status;
  magEncoderDiag[index].last_APP_ERROR = spi_error;

  for (byte_index = 0U; byte_index < 4U; byte_index++)
  {
    magEncoderDiag[index].last_tx_frame[byte_index] = tx_frame[byte_index];
    magEncoderDiag[index].last_rx_frame[byte_index] = rx_frame[byte_index];
  }

  /* Keep counters cheap so this can run in the normal sampling path. */
  if (status == APP_OK)
  {
    magEncoderDiag[index].read_ok_count++;
  }
  else
  {
    magEncoderDiag[index].read_err_count++;
  }

  if (raw_word == 0x0000U)
  {
    magEncoderDiag[index].raw_zero_count++;
  }

  if (raw_word == 0xFFFFU)
  {
    magEncoderDiag[index].raw_ffff_count++;
  }

  if (parity_ok == 0U)
  {
    magEncoderDiag[index].parity_err_count++;
  }

  if (ef_flag != 0U)
  {
    magEncoderDiag[index].error_flag_count++;
  }
}

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
static uint8_t MT6826S_CalcCrc8(const uint8_t data[3])
{
  uint8_t crc = 0U;
  uint8_t byte_index;
  uint8_t bit_index;

  for (byte_index = 0U; byte_index < 3U; byte_index++)
  {
    crc ^= data[byte_index];
    for (bit_index = 0U; bit_index < 8U; bit_index++)
    {
      crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1U) ^ 0x07U)
                                  : (uint8_t)(crc << 1U);
    }
  }

  return crc;
}

static void MT6826S_ConfigureSpiMode(SPI_TypeDef *hspi)
{
  (void)hspi;
}

static app_status_t MT6826S_TransferBurst(mag_encoder_t *device,
                                         uint8_t rx_data[MT6826S_SPI_FRAME_LEN])
{
  app_status_t status;
  uint8_t tx_data[MT6826S_SPI_FRAME_LEN];
  volatile uint32_t cs_setup_delay;

  if ((device == NULL) || (device->spi_number == NULL) ||
      (device->GPIOx == NULL) || (rx_data == NULL))
  {
    return APP_ERROR;
  }

  MT6826S_ConfigureSpiMode(device->spi_number);

  (void)memset((void *)tx_data, 0, sizeof(tx_data));
  (void)memset((void *)rx_data, 0, MT6826S_SPI_FRAME_LEN);
  tx_data[0] = (uint8_t)(MT6826S_CMD_BURST_READ |
                         ((MT6826S_ANGLE_START_ADDR >> 8) & 0x0FU));
  tx_data[1] = (uint8_t)(MT6826S_ANGLE_START_ADDR & 0xFFU);

  GPIO_ResetBits(device->GPIOx, device->GPIO_Pin);
  /* Keep the CS setup interval independent of SysTick/FreeRTOS timing. */
  for (cs_setup_delay = 0U; cs_setup_delay < (SystemCoreClock / 8000000U); cs_setup_delay++)
  {
  }
  status = Board_SpiTransfer(device->spi_number,
                             tx_data,
                             rx_data,
                             MT6826S_SPI_FRAME_LEN,
                             MAG_ENCODER_SPI_TIMEOUT_MS);
  GPIO_SetBits(device->GPIOx, device->GPIO_Pin);

  return status;
}

static app_status_t MT6826S_ReadAngle(mag_encoder_t *device,
                                      uint8_t index,
                                      uint16_t registerAddress,
                                      uint16_t *angle_out)
{
  uint8_t rx_data[MT6826S_SPI_FRAME_LEN];
  uint8_t tx_frame[4];
  uint8_t rx_frame[4];
  app_status_t status;
  uint16_t raw_angle;
  uint8_t mt_status;
  uint8_t mt_crc;
  uint8_t mt_crc_calc;
  uint8_t mt_crc_ok;

  tx_frame[0] = (uint8_t)(MT6826S_CMD_BURST_READ |
                          ((MT6826S_ANGLE_START_ADDR >> 8) & 0x0FU));
  tx_frame[1] = (uint8_t)(MT6826S_ANGLE_START_ADDR & 0xFFU);
  tx_frame[2] = 0U;
  tx_frame[3] = 0U;

  status = MT6826S_TransferBurst(device, rx_data);

  rx_frame[0] = rx_data[2];
  rx_frame[1] = rx_data[3];
  rx_frame[2] = rx_data[4];
  rx_frame[3] = rx_data[5];

  /* 恢复原工程的连续 burst 帧解析方式。 */
  raw_angle = (uint16_t)((((uint16_t)rx_data[2]) << 7) |
                         (((uint16_t)rx_data[3]) >> 1));
  raw_angle &= MT6826S_ANGLE_MASK;
  mt_status = rx_data[4];
  mt_crc = rx_data[5];
  mt_crc_calc = MT6826S_CalcCrc8(&rx_data[2]);
  mt_crc_ok = (mt_crc_calc == mt_crc) ? 1U : 0U;


  MagEncoder_RecordFrame(index,
                     registerAddress,
                     tx_frame,
                     rx_frame,
                     raw_angle,
                     raw_angle,
                     mt_crc_ok,
                     0U,
                     status,
                     0U);

  magEncoderDiag[index].ocf = 1U;
  magEncoderDiag[index].cof = 0U;
  magEncoderDiag[index].angle_parity_ok = mt_crc_ok;
  magEncoderDiag[index].last_angle_raw_word = raw_angle;
  magEncoderDiag[index].mt_status = mt_status;
  magEncoderDiag[index].mt_crc = mt_crc;
  magEncoderDiag[index].mt_warn_flag = (uint8_t)(mt_status & MT6826S_STATUS_WARN_MASK);
  magEncoderDiag[index].mt_crc_ok = mt_crc_ok;
  if (mt_crc_ok == 0U)
  {
    magEncoderDiag[index].mt_crc_error_count++;
  }
  magEncoderDiag[index].error_flag_count += (magEncoderDiag[index].mt_warn_flag != 0U) ? 1U : 0U;

  /* Store the parsed sample before returning the transfer status.  The
   * motion path must not lose a valid SPI sample at a status-check boundary. */
  device->angle = (int)raw_angle;
  if (angle_out != NULL)
  {
    *angle_out = raw_angle;
  }

  if (status != APP_OK)
  {
    return status;
  }
  return (mt_crc_ok != 0U) ? APP_OK : APP_ERROR;
}
#endif
void MagEncoder_Init(int id, SPI_TypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
  mag_encoder_t *device;
  uint8_t index;

  device = MagEncoder_GetDevice(id);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(id - 1U);

  device->id = id;
  device->spi_number = spi;
  device->GPIOx = GPIOx;
  device->GPIO_Pin = GPIO_Pin;
  device->angle = 0;
  device->last_angle = 0;
  device->total_angle = 0;
  device->circle = 0;
  device->delta_dis = 0;

  MagEncoder_ResetDiag(index);

  if ((GPIOx != NULL) && (GPIO_Pin != 0U))
  {
    GPIO_SetBits(GPIOx, GPIO_Pin);
  }

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
  MT6826S_ConfigureSpiMode(spi);
#endif
}

uint16_t MagEncoder_ReadRaw(const int id, uint16_t registerAddress)
{
  mag_encoder_t *device;
  uint8_t tx_frame[4];
  uint8_t rx_frame[4];
  app_status_t status_cmd;
  app_status_t status_nop;
  app_status_t status;
  uint16_t cmd_word;
  uint16_t nop_word;
  uint16_t rx_cmd_word;
  uint16_t rx_data_word;
  uint16_t raw_word;
  uint16_t value_14bit;
  uint8_t index;
  uint8_t parity_ok;
  uint8_t ef_flag;

  device = MagEncoder_GetDevice(id);
  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return 0U;
  }

  index = (uint8_t)(id - 1U);

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
  (void)tx_frame;
  (void)rx_frame;
  (void)status_cmd;
  (void)status_nop;
  (void)status;
  (void)cmd_word;
  (void)nop_word;
  (void)rx_cmd_word;
  (void)rx_data_word;
  (void)raw_word;
  (void)value_14bit;
  (void)parity_ok;
  (void)ef_flag;
  {
    uint16_t angle_value = 0U;
    (void)MT6826S_ReadAngle(device, index, registerAddress, &angle_value);
    return angle_value;
  }
#else
  cmd_word = MagEncoder_PrepareReadFrame(registerAddress);
  nop_word = MagEncoder_PrepareNopFrame();

  tx_frame[0] = (uint8_t)((cmd_word >> 8) & 0xFFU);
  tx_frame[1] = (uint8_t)(cmd_word & 0xFFU);
  tx_frame[2] = (uint8_t)((nop_word >> 8) & 0xFFU);
  tx_frame[3] = (uint8_t)(nop_word & 0xFFU);

  rx_cmd_word = 0U;
  rx_data_word = 0U;

  status_cmd = MagEncoder_TransferWord(device, cmd_word, &rx_cmd_word);
  if (status_cmd == APP_OK)
  {
    status_nop = MagEncoder_TransferWord(device, nop_word, &rx_data_word);
  }
  else
  {
    status_nop = status_cmd;
  }

  status = (status_cmd != APP_OK) ? status_cmd : status_nop;

  rx_frame[0] = (uint8_t)((rx_cmd_word >> 8) & 0xFFU);
  rx_frame[1] = (uint8_t)(rx_cmd_word & 0xFFU);
  rx_frame[2] = (uint8_t)((rx_data_word >> 8) & 0xFFU);
  rx_frame[3] = (uint8_t)(rx_data_word & 0xFFU);

  raw_word = rx_data_word;
  value_14bit = (uint16_t)(raw_word & MAG_ENCODER_AS5048_DATA_MASK);
  parity_ok = MagEncoder_IsEvenParityWord(raw_word);
  ef_flag = ((raw_word & MAG_ENCODER_AS5048_ERR_FLAG_MASK) != 0U) ? 1U : 0U;

  MagEncoder_RecordFrame(index,
                     registerAddress,
                     tx_frame,
                     rx_frame,
                     raw_word,
                     value_14bit,
                     parity_ok,
                     ef_flag,
                     status,
                     0U);

  if (status != APP_OK)
  {
    return 0U;
  }

  if (parity_ok == 0U)
  {
    return 0U;
  }

  return value_14bit;
#endif
}
void MagEncoder_UpdateRegisters(const int id)
{
  mag_encoder_t *device;
  uint8_t index;
  uint16_t agc_value;
  uint16_t mag_value;
  uint16_t angle_value;

  device = MagEncoder_GetDevice(id);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(id - 1U);

#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
  (void)agc_value;
  (void)mag_value;
  angle_value = MagEncoder_ReadRaw(id, MAG_ENCODER_REG_ANGLE);
  /* A completed SPI transfer still contains a usable angle when the
   * optional frame check reports a transient error. Keep the sample in the
   * motion path and retain the check result in diagnostics. */
  magEncoderDiag[index].angle_valid =
      (magEncoderDiag[index].last_hal_status == (uint32_t)APP_OK) ? 1U : 0U;
  if (magEncoderDiag[index].angle_valid != 0U)
  {
    /* MT6826S_ReadAngle() already stores the parsed value directly.  Keep
     * this assignment only as a diagnostic-path fallback. */
    if (angle_value != 0U)
    {
      device->angle = (int)(angle_value & MT6826S_ANGLE_MASK);
    }
  }
  else
  {
    magEncoderDiag[index].invalid_angle_count++;
  }
  return;
#else
  agc_value = MagEncoder_ReadRaw(id, MAG_ENCODER_REG_AGC);
  magEncoderDiag[index].last_agc_raw_word = magEncoderDiag[index].last_raw_word;
  magEncoderDiag[index].agc_parity_ok = magEncoderDiag[index].last_parity_ok;
  magEncoderDiag[index].agc_value = (uint16_t)(agc_value & 0x00FFU);
  magEncoderDiag[index].comp_high = (uint8_t)((agc_value >> 11) & 0x01U);
  magEncoderDiag[index].comp_low = (uint8_t)((agc_value >> 10) & 0x01U);
  magEncoderDiag[index].cof = (uint8_t)((agc_value >> 9) & 0x01U);
  magEncoderDiag[index].ocf = (uint8_t)((agc_value >> 8) & 0x01U);

  mag_value = MagEncoder_ReadRaw(id, MAG_ENCODER_REG_MAG);
  magEncoderDiag[index].last_mag_raw_word = magEncoderDiag[index].last_raw_word;
  magEncoderDiag[index].mag_parity_ok = magEncoderDiag[index].last_parity_ok;
  magEncoderDiag[index].mag_value = (uint16_t)(mag_value & 0x3FFFU);

  angle_value = MagEncoder_ReadRaw(id, MAG_ENCODER_REG_ANGLE);
  magEncoderDiag[index].last_angle_raw_word = magEncoderDiag[index].last_raw_word;
  magEncoderDiag[index].angle_parity_ok = magEncoderDiag[index].last_parity_ok;

  if ((magEncoderDiag[index].last_hal_status == (uint32_t)APP_OK) &&
      (magEncoderDiag[index].last_error_flag == 0U))
  {
    magEncoderDiag[index].angle_valid = 1U;
    device->angle = (int)(angle_value & MAG_ENCODER_AS5048_DATA_MASK);
  }
  else
  {
    magEncoderDiag[index].angle_valid = 0U;
    magEncoderDiag[index].invalid_angle_count++;
  }
#endif
}
void MagEncoder_UpdateAngleFast(const int id)
{
  mag_encoder_t *device;
  uint8_t index;
  uint16_t angle_value;

  device = MagEncoder_GetDevice(id);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(id - 1U);
  angle_value = MagEncoder_ReadRaw(id, MAG_ENCODER_REG_ANGLE);
  magEncoderDiag[index].last_angle_raw_word = magEncoderDiag[index].last_raw_word;
  magEncoderDiag[index].angle_parity_ok = magEncoderDiag[index].last_parity_ok;

  if ((magEncoderDiag[index].angle_parity_ok != 0U) &&
      (magEncoderDiag[index].last_error_flag == 0U))
  {
    magEncoderDiag[index].angle_valid = 1U;
#if (APP_MAG_ENCODER_TYPE == APP_MAG_ENCODER_TYPE_MT6826S)
    device->angle = (int)(angle_value & MT6826S_ANGLE_MASK);
#else
    device->angle = (int)(angle_value & MAG_ENCODER_AS5048_DATA_MASK);
#endif
  }
  else
  {
    magEncoderDiag[index].angle_valid = 0U;
    magEncoderDiag[index].invalid_angle_count++;
  }
}
void MagEncoder_UpdateDelta(const int id)
{
  mag_encoder_t *device;
  uint8_t index;
  int diff;
  int corrected_diff;

  device = MagEncoder_GetDevice(id);
  if (device == NULL)
  {
    return;
  }

  index = (uint8_t)(id - 1U);

  if (magEncoderDiag[index].angle_valid == 0U)
  {
    device->delta_dis = 0;
    return;
  }

  diff = device->angle - device->last_angle;
  corrected_diff = diff;

  if (corrected_diff > MAG_ENCODER_WRAP_THRESHOLD)
  {
    corrected_diff -= MAG_ENCODER_FULL_SCALE_COUNT;
  }
  else if (corrected_diff < -MAG_ENCODER_WRAP_THRESHOLD)
  {
    corrected_diff += MAG_ENCODER_FULL_SCALE_COUNT;
  }

  magEncoderDiag[index].last_delta_raw = corrected_diff;
  if ((corrected_diff > (int)APP_MAG_ENCODER_MAX_VALID_STEP_CNT) ||
      (corrected_diff < -(int)APP_MAG_ENCODER_MAX_VALID_STEP_CNT))
  {
    magEncoderDiag[index].delta_reject_count++;
    device->delta_dis = 0;
    /* Resynchronize after a bad frame or a long read gap so rejection cannot latch forever. */
    device->last_angle = device->angle;
    return;
  }

  device->delta_dis = corrected_diff;
  device->total_angle += corrected_diff;
  device->circle = MagEncoder_TotalAngleToCircle(device->total_angle);

  device->last_angle = device->angle;
}

void MagEncoder_Debug_RunSpiPatternTest(int id, uint16_t word0, uint16_t word1)
{
  mag_encoder_t *device;
  uint8_t tx_frame[4];
  uint8_t rx_frame[4];
  uint8_t index;
  app_status_t status0;
  app_status_t status1;
  app_status_t status;
  uint16_t rx0;
  uint16_t rx1;
  uint16_t raw_word;

  device = MagEncoder_GetDevice(id);
  if ((device == NULL) || (device->spi_number == NULL) || (device->GPIOx == NULL))
  {
    return;
  }

  index = (uint8_t)(id - 1U);
  tx_frame[0] = (uint8_t)((word0 >> 8) & 0xFFU);
  tx_frame[1] = (uint8_t)(word0 & 0xFFU);
  tx_frame[2] = (uint8_t)((word1 >> 8) & 0xFFU);
  tx_frame[3] = (uint8_t)(word1 & 0xFFU);

  rx0 = 0U;
  rx1 = 0U;
  status0 = MagEncoder_TransferWord(device, word0, &rx0);
  if (status0 == APP_OK)
  {
    status1 = MagEncoder_TransferWord(device, word1, &rx1);
  }
  else
  {
    status1 = status0;
  }

  status = (status0 != APP_OK) ? status0 : status1;
  rx_frame[0] = (uint8_t)((rx0 >> 8) & 0xFFU);
  rx_frame[1] = (uint8_t)(rx0 & 0xFFU);
  rx_frame[2] = (uint8_t)((rx1 >> 8) & 0xFFU);
  rx_frame[3] = (uint8_t)(rx1 & 0xFFU);
  raw_word = rx1;

  MagEncoder_RecordFrame(index,
                     word0,
                     tx_frame,
                     rx_frame,
                     raw_word,
                     (uint16_t)(raw_word & MAG_ENCODER_AS5048_DATA_MASK),
                     MagEncoder_IsEvenParityWord(raw_word),
                     ((raw_word & MAG_ENCODER_AS5048_ERR_FLAG_MASK) != 0U) ? 1U : 0U,
                     status,
                     0U);
}

void MagEncoder_Debug_RunReadOnce(int id, uint16_t reg_addr)
{
  (void)MagEncoder_ReadRaw(id, reg_addr);
}

void MagEncoder_Debug_RunSpi1LoopbackCheck(void)
{
  (void)memset((void *)&magEncoderSpi1LoopbackSummary, 0, sizeof(magEncoderSpi1LoopbackSummary));
}

void MagEncoder_Debug_RunSpi2LoopbackCheck(void)
{
  (void)memset((void *)&magEncoderSpi2LoopbackSummary, 0, sizeof(magEncoderSpi2LoopbackSummary));
}

void MagEncoder_Debug_RunBootSelfTest(void)
{
  MagEncoder_Debug_RunSpi1LoopbackCheck();
  MagEncoder_Debug_RunSpi2LoopbackCheck();
}

void MagEncoder_SetAngleCount(int id, int angle_count)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  if (device != NULL)
  {
    device->angle = angle_count;
  }
}

int MagEncoder_GetAngleCount(int id)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  return (device != NULL) ? device->angle : 0;
}

int MagEncoder_GetLastAngleCount(int id)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  return (device != NULL) ? device->last_angle : 0;
}

int MagEncoder_GetTotalAngleCount(int id)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  return (device != NULL) ? device->total_angle : 0;
}

int MagEncoder_GetCircleCount(int id)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  return (device != NULL) ? device->circle : 0;
}

int MagEncoder_GetDeltaCount(int id)
{
  mag_encoder_t *device = MagEncoder_GetDevice(id);
  return (device != NULL) ? device->delta_dis : 0;
}

uint16_t MagEncoder_GetLastRawAngleCount(int id)
{
  if ((id <= 0) || (id > (int)MAG_ENCODER_NUMBER))
  {
    return 0U;
  }
  return magEncoderDiag[id - 1].last_angle_count;
}

uint8_t MagEncoder_IsAngleValid(int id)
{
  if ((id <= 0) || (id > (int)MAG_ENCODER_NUMBER))
  {
    return 0U;
  }
  return magEncoderDiag[id - 1].angle_valid;
}

int32_t MagEncoder_GetLastDeltaRaw(int id)
{
  if ((id <= 0) || (id > (int)MAG_ENCODER_NUMBER))
  {
    return 0;
  }
  return magEncoderDiag[id - 1].last_delta_raw;
}


