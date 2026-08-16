#ifndef __MAG_ENCODER_H
#define __MAG_ENCODER_H

#include "app_platform.h"
#include "app_build_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAG_ENCODER_NUMBER                    (2U)

#define MAG_ENCODER_REG_AGC                   (0x3FFDU)
#define MAG_ENCODER_REG_MAG                   (0x3FFEU)
#define MAG_ENCODER_REG_ANGLE                 (0x3FFFU)
#define MAG_ENCODER_REG_CLRERR                (0x0001U)
#define MAG_ENCODER_SPI_CMD_READ              (0x4000U)
#define MAG_ENCODER_SPI_CMD_WRITE             (0x8000U)
#define MAG_ENCODER_SPI_NOP                   (0x0000U)
#define MAG_ENCODER_CMD_ANGLE                 MAG_ENCODER_REG_ANGLE
#define MAG_ENCODER_CMD_AGC                   MAG_ENCODER_REG_AGC
#define MAG_ENCODER_CMD_MAG                   MAG_ENCODER_REG_MAG
#define MAG_ENCODER_CMD_CLEAR                 MAG_ENCODER_REG_CLRERR

typedef struct
{
  int id;
  SPI_TypeDef *spi_number;
  GPIO_TypeDef *GPIOx;
  uint16_t GPIO_Pin;
  int angle;
  int last_angle;
  int total_angle;
  int circle;
  int delta_dis;
} mag_encoder_t;

typedef struct
{
  uint16_t last_register;
  uint8_t last_tx_frame[4];
  uint8_t last_rx_frame[4];
  uint16_t last_raw_word;
  uint16_t last_angle_count;
  uint16_t last_agc_raw_word;
  uint16_t last_mag_raw_word;
  uint16_t last_angle_raw_word;
  uint16_t agc_value;
  uint16_t mag_value;
  int32_t last_delta_raw;
  uint8_t last_parity_ok;
  uint8_t last_error_flag;
  uint8_t agc_parity_ok;
  uint8_t mag_parity_ok;
  uint8_t angle_parity_ok;
  uint8_t ocf;
  uint8_t cof;
  uint8_t comp_low;
  uint8_t comp_high;
  uint8_t angle_valid;
  uint8_t mt_status;
  uint8_t mt_crc;
  uint8_t mt_warn_flag;
  uint8_t mt_crc_ok;
  uint32_t mt_crc_error_count;
  uint32_t read_ok_count;
  uint32_t read_err_count;
  uint32_t raw_zero_count;
  uint32_t raw_ffff_count;
  uint32_t delta_reject_count;
  uint32_t parity_err_count;
  uint32_t error_flag_count;
  uint32_t invalid_angle_count;
  uint32_t last_hal_status;
  uint32_t last_APP_ERROR;
} mag_encoder_diag_t;

typedef struct
{
  uint16_t tx_word[2];
  uint16_t rx_word[2];
  uint32_t status_word;
  uint32_t error_last;
} mag_encoder_spi_loopback_summary_t;

void MagEncoder_Init(int id, SPI_TypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint16_t MagEncoder_ReadRaw(int id, uint16_t registerAddress);
void MagEncoder_UpdateRegisters(int id);
void MagEncoder_UpdateAngleFast(int id);
void MagEncoder_UpdateDelta(int id);
void MagEncoder_SetAngleCount(int id, int angle_count);
int MagEncoder_GetAngleCount(int id);
int MagEncoder_GetLastAngleCount(int id);
int MagEncoder_GetTotalAngleCount(int id);
int MagEncoder_GetCircleCount(int id);
int MagEncoder_GetDeltaCount(int id);
uint16_t MagEncoder_GetLastRawAngleCount(int id);
uint8_t MagEncoder_IsAngleValid(int id);
int32_t MagEncoder_GetLastDeltaRaw(int id);
void MagEncoder_Debug_RunSpiPatternTest(int id, uint16_t word0, uint16_t word1);
void MagEncoder_Debug_RunReadOnce(int id, uint16_t reg_addr);
void MagEncoder_Debug_RunSpi1LoopbackCheck(void);
void MagEncoder_Debug_RunSpi2LoopbackCheck(void);
void MagEncoder_Debug_RunBootSelfTest(void);

extern mag_encoder_t magEncoder[MAG_ENCODER_NUMBER];
extern volatile mag_encoder_diag_t magEncoderDiag[MAG_ENCODER_NUMBER];
extern volatile mag_encoder_spi_loopback_summary_t magEncoderSpi1LoopbackSummary;
extern volatile mag_encoder_spi_loopback_summary_t magEncoderSpi2LoopbackSummary;

#ifdef __cplusplus
}
#endif
#endif

