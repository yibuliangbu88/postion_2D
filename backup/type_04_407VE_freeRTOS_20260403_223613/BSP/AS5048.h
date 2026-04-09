#ifndef __AS5048_H
#define __AS5048_H

#include "main.h"
#include "app_build_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 当前文件名仍然保持为 AS5048，方便和现有工程接口兼容。
 * 本版驱动现在明确面向 AS5048A 实际芯片，读数流程按芯片 SPI 时序实现：
 * 1. 使用 16bit SPI 帧；
 * 2. 一次读寄存器需要两次传输：
 *    第一次发送 READ 命令，第二次发送 NOP，第二次返回值才是目标寄存器数据；
 * 3. 保留 angle / last_angle / total_angle / delta_dis 这些上层已经在用的字段；
 * 4. 保留 as5048Diag 调试信息，方便你在 Watch 里直接看原始收发字。
 */

#define AS5048_NUMBER                        (2U)

/* AS5048A 寄存器地址定义。 */
#define SPI_CMD_READ                         (0x4000U)
#define SPI_CMD_WRITE                        (0x8000U)
#define SPI_NOP                              (0x0000U)
#define SPI_REG_AGC                          (0x3FFDU)
#define SPI_REG_MAG                          (0x3FFEU)
#define SPI_REG_DATA                         (0x3FFFU)
#define SPI_REG_CLRERR                       (0x0001U)
#define SPI_REG_ZEROPOS_HI                   (0x0016U)
#define SPI_REG_ZEROPOS_LO                   (0x0017U)

/*
 * 兼容旧工程里可能直接引用的命令别名。
 * 这里统一改成“原始寄存器地址”语义，由驱动内部负责补 READ 位和奇偶校验位。
 */
#define CMD_ANGLE                            SPI_REG_DATA
#define CMD_AGC                              SPI_REG_AGC
#define CMD_MAG                              SPI_REG_MAG
#define CMD_CLAER                            SPI_REG_CLRERR
#define CMD_NOP                              (SPI_NOP)

/* 单路编码器对象。 */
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

/*
 * 轻量化调试信息。
 * 重点是给你看“这次两帧到底发了什么、回了什么、最终解析成了什么”。
 */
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

/*
 * 保留调试接口对应的摘要结构，避免旧代码或观察窗口失效。
 * 这版驱动不再做复杂回环测试，所以这里只保留最基本字段。
 */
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

/* 为兼容现有工程保留的调试接口。 */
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
