#ifndef __AS5048_H
#define __AS5048_H
#include "main.h"
#include "app_build_config.h"
#ifdef __cplusplus
extern "C" {
#endif
#define AS5048_NUMBER                        (2U)
#define SPI_CMD_READ                         (0x4000U)
#define SPI_CMD_WRITE                        (0x8000U)
#define SPI_NOP                              (0x0000U)
#define SPI_REG_AGC                          (0x3FFDU)
#define SPI_REG_MAG                          (0x3FFEU)
#define SPI_REG_DATA                         (0x3FFFU)
#define SPI_REG_CLRERR                       (0x0001U)
#define SPI_REG_ZEROPOS_HI                   (0x0016U)
#define SPI_REG_ZEROPOS_LO                   (0x0017U)
#define CMD_ANGLE                            SPI_REG_DATA
#define CMD_AGC                              SPI_REG_AGC
#define CMD_MAG                              SPI_REG_MAG
#define CMD_CLAER                            SPI_REG_CLRERR
#define CMD_NOP                              (SPI_NOP)
typedef struct
{
  int AS5048_ID;
  SPI_HandleTypeDef *spi_number;
  GPIO_TypeDef *GPIOx;
  uint16_t GPIO_Pin;
  int angle;
  int last_angle;
  int total_angle;
  int cirle;
  int delta_dis;
} AS5048;
typedef struct
{
  uint16_t last_register;
  uint8_t last_tx_frame[4];
  uint8_t last_rx_frame[4];
  uint16_t last_raw_word;
  uint16_t last_value_14bit;
  uint16_t last_agc_raw_word;
  uint16_t last_mag_raw_word;
  uint16_t last_angle_raw_word;
  uint16_t agc_value;
  uint16_t mag_value;
  int32_t last_delta_raw;
  uint8_t last_parity_ok;
  uint8_t last_ef_flag;
  uint8_t agc_parity_ok;
  uint8_t mag_parity_ok;
  uint8_t angle_parity_ok;
  uint8_t ocf;
  uint8_t cof;
  uint8_t comp_low;
  uint8_t comp_high;
  uint8_t angle_valid;
  uint32_t read_ok_count;
  uint32_t read_err_count;
  uint32_t raw_zero_count;
  uint32_t raw_ffff_count;
  uint32_t delta_reject_count;
  uint32_t parity_err_count;
  uint32_t ef_err_count;
  uint32_t invalid_angle_count;
  uint32_t last_hal_status;
  uint32_t last_hal_error;
} as5048_diag_t;
typedef struct
{
  uint16_t tx_word[2];
  uint16_t rx_word[2];
  uint32_t status_word;
  uint32_t error_last;
} spi_loopback_summary_t;
void AS5048_init(int AS5048_ID, SPI_HandleTypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress);
void AS5048_getREGValue(const int AS5048_ID);
void AS5048_UpdateAngleFast(const int AS5048_ID);
void AS5048_dataUpdate(const int AS5048_ID);
void AS5048_Debug_RunSpiPatternTest(int AS5048_ID, uint16_t word0, uint16_t word1);
void AS5048_Debug_RunReadOnce(int AS5048_ID, uint16_t reg_addr);
void AS5048_Debug_RunSpi1LoopbackCheck(void);
void AS5048_Debug_RunSpi2LoopbackCheck(void);
void AS5048_Debug_RunBootSelfTest(void);
extern AS5048 AS5048s[AS5048_NUMBER];
extern volatile as5048_diag_t as5048Diag[AS5048_NUMBER];
extern volatile spi_loopback_summary_t spi1LoopbackSummary;
extern volatile spi_loopback_summary_t spi2LoopbackSummary;
#ifdef __cplusplus
}
#endif
#endif

