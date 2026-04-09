#ifndef __AS5048_H
#define __AS5048_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 保留历史文件名与 API，减少上层 APP 改动。
 * 当前实现面向 AS5047P SPI 磁编码器。
 */

#define AS5048_NUMBER                    (2U)

/* AS5047P 常用寄存器地址。 */
#define AS5047P_REG_ERRFL                (0x0001U)
#define AS5047P_REG_PROG                 (0x0003U)
#define AS5047P_REG_DIAAGC               (0x3FFCU)
#define AS5047P_REG_MAG                  (0x3FFDU)
#define AS5047P_REG_ANGLEUNC             (0x3FFEU)
#define AS5047P_REG_ANGLECOM             (0x3FFFU)
#define AS5047P_REG_ZPOSM                (0x0016U)
#define AS5047P_REG_ZPOSL                (0x0017U)

/* 兼容旧 APP 代码的寄存器别名。 */
#define SPI_REG_ERRFL                    AS5047P_REG_ERRFL
#define SPI_REG_PROG                     AS5047P_REG_PROG
#define SPI_REG_DIAAGC                   AS5047P_REG_DIAAGC
#define SPI_REG_MAG                      AS5047P_REG_MAG
#define SPI_REG_ANGLEUNC                 AS5047P_REG_ANGLEUNC
#define SPI_REG_ANGLECOM                 AS5047P_REG_ANGLECOM
#define SPI_REG_DATA                     AS5047P_REG_ANGLECOM
#define SPI_REG_CLRERR                   AS5047P_REG_ERRFL
#define SPI_REG_ZEROPOS_HI               AS5047P_REG_ZPOSM
#define SPI_REG_ZEROPOS_LO               AS5047P_REG_ZPOSL

/* AS5047P SPI 协议位定义。 */
#define AS5047P_CMD_READ_BIT             (0x4000U)
#define AS5047P_CMD_PARITY_BIT           (0x8000U)
#define AS5047P_RSP_EF_BIT               (0x4000U)
#define AS5047P_DATA_MASK                (0x3FFFU)
#define AS5047P_NOP_FRAME                (0x0000U)

/* 驱动内部时序参数。 */
#define AS5047P_SPI_TIMEOUT_MS           (5U)
#define AS5047P_SPI_PRESCALER            SPI_BAUDRATEPRESCALER_64
#define AS5047P_CS_GUARD_NOP_COUNT       (32U)
#define AS5047P_LOOPBACK_CASE_COUNT      (4U)
#define AS5047P_LOOPBACK_REPEAT_MODE_COUNT (2U)
#define AS5047P_LOOPBACK_REPEAT_COUNT    (16U)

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
 * 单路编码器最近一次读数调试快照。
 * 重点保留最近一次命令字、原始返回帧和错误统计，
 * 便于直接在 Watch 窗口里定位问题。
 */
typedef struct
{
  uint16_t last_request_reg;
  uint16_t last_cmd_word;
  uint16_t last_nop_word;
  uint16_t last_rx_dummy;
  uint16_t last_rx_raw_frame;
  uint16_t last_raw_rx;
  uint16_t sensor_cmd_word;
  uint16_t sensor_nop_word;
  uint16_t sensor_rx_dummy;
  uint16_t sensor_rx_raw_frame;
  uint16_t sensor_value_14bit;
  uint16_t errfl_cmd_word;
  uint16_t errfl_nop_word;
  uint16_t errfl_rx_dummy;
  uint16_t errfl_rx_raw_frame;
  uint16_t rx_history[8];
  uint8_t rx_history_head;
  uint32_t spi_ok_count;
  uint32_t spi_err_count;
  uint32_t parity_err_count;
  uint32_t ef_err_count;
  uint32_t raw_zero_count;
  uint32_t raw_ffff_count;
  uint32_t hal_status_last;
  uint32_t hal_error_last;
} as5047_diag_t;

/*
 * SPI 回环自检摘要。
 * 保留最终常用结论量，不再暴露大量零散临时变量。
 */
typedef struct
{
  uint16_t tx_word[2];
  uint16_t rx_word[2];
  uint32_t status_word;
  uint32_t error_last;
  uint32_t pass_mask;
  uint8_t gpio_out_level[AS5047P_LOOPBACK_REPEAT_COUNT];
  uint8_t gpio_in_level[AS5047P_LOOPBACK_REPEAT_COUNT];
  uint32_t gpio_pass_mask;
  uint8_t gpio_rev_out_level[AS5047P_LOOPBACK_REPEAT_COUNT];
  uint8_t gpio_rev_in_level[AS5047P_LOOPBACK_REPEAT_COUNT];
  uint32_t gpio_rev_pass_mask;
} spi_loopback_summary_t;

void AS5048_init(int AS5048_ID, SPI_HandleTypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress);
void AS5048_getREGValue(const int AS5048_ID);
void AS5048_dataUpdate(const int AS5048_ID);

/* 兼容已有代码的调试 API。 */
void AS5048_Debug_RunSpiPatternTest(int AS5048_ID, uint16_t word0, uint16_t word1);
void AS5048_Debug_RunReadOnce(int AS5048_ID, uint16_t reg_addr);
void AS5048_Debug_RunSpi1LoopbackCheck(void);
void AS5048_Debug_RunSpi2LoopbackCheck(void);
void AS5048_Debug_RunBootSelfTest(void);

extern AS5048 AS5048s[AS5048_NUMBER];
extern volatile as5047_diag_t as5047Diag[AS5048_NUMBER];
extern volatile spi_loopback_summary_t spi1LoopbackSummary;
extern volatile spi_loopback_summary_t spi2LoopbackSummary;

#ifdef __cplusplus
}
#endif

#endif
