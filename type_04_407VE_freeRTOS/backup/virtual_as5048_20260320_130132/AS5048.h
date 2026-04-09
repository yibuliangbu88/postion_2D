#ifndef __AS5048_H
#define __AS5048_H

#include "main.h"
#include "app_build_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 说明：
 * 1. 文件名继续保留为 AS5048，避免上层 APP 大范围改动。
 * 2. 当前驱动实际面向 AS5047P SPI 磁编码器。
 * 3. 对外接口保持不变，便于继续兼容现有工程。
 */

#define AS5048_NUMBER                        (2U)

/* AS5047P 常用寄存器地址。 */
#define AS5047P_REG_NOP                      (0x0000U)
#define AS5047P_REG_ERRFL                    (0x0001U)
#define AS5047P_REG_PROG                     (0x0003U)
#define AS5047P_REG_ZPOSM                    (0x0016U)
#define AS5047P_REG_ZPOSL                    (0x0017U)
#define AS5047P_REG_DIAAGC                   (0x3FFCU)
#define AS5047P_REG_MAG                      (0x3FFDU)
#define AS5047P_REG_ANGLEUNC                 (0x3FFEU)
#define AS5047P_REG_ANGLECOM                 (0x3FFFU)

/* 保留旧工程里已经使用的寄存器别名。 */
#define SPI_REG_ERRFL                        AS5047P_REG_ERRFL
#define SPI_REG_PROG                         AS5047P_REG_PROG
#define SPI_REG_DIAAGC                       AS5047P_REG_DIAAGC
#define SPI_REG_MAG                          AS5047P_REG_MAG
#define SPI_REG_ANGLEUNC                     AS5047P_REG_ANGLEUNC
#define SPI_REG_ANGLECOM                     AS5047P_REG_ANGLECOM
#define SPI_REG_DATA                         AS5047P_REG_ANGLECOM
#define SPI_REG_CLRERR                       AS5047P_REG_ERRFL
#define SPI_REG_ZEROPOS_HI                   AS5047P_REG_ZPOSM
#define SPI_REG_ZEROPOS_LO                   AS5047P_REG_ZPOSL

/* AS5047P 协议位定义。 */
#define AS5047P_CMD_READ_BIT                 (0x4000U)
#define AS5047P_CMD_PARITY_BIT               (0x8000U)
#define AS5047P_RSP_ERROR_FLAG               (0x4000U)
#define AS5047P_DATA_MASK                    (0x3FFFU)

/* 驱动内部参数。 */
#define AS5047P_SPI_TIMEOUT_MS               (5U)
#define AS5047P_SPI_PRESCALER                APP_AS5047_SPI_PRESCALER
#define AS5047P_CS_GUARD_NOP_COUNT           APP_AS5047_CS_GUARD_NOP_COUNT
#define AS5047P_INTERFRAME_NOP_COUNT         APP_AS5047_INTERFRAME_NOP_COUNT
#define AS5047P_RX_HISTORY_SIZE              (8U)

/*
 * 单路编码器运行状态。
 * 上层编码器 APP 依赖这里的 angle / last_angle / total_angle / delta_dis。
 */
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
 * 单路 AS5047P 诊断快照。
 * 重点目标：
 * 1. 记录最近一次真正发出的命令字。
 * 2. 记录最近一次收到的原始 16bit 数据。
 * 3. 把业务读数和 ERRFL 读数分开保存，避免现场互相覆盖。
 *
 * 注意：
 * - softspi_* 字段保留给旧调试习惯使用，这一版驱动不走软件 SPI，
 *   会明确写 0，避免误判。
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

  uint16_t softspi_cmd_word;
  uint16_t softspi_nop_word;
  uint16_t softspi_rx_dummy;
  uint16_t softspi_rx_raw_frame;
  uint16_t softspi_value_14bit;

  uint16_t compare_cmd_word;
  uint16_t compare_nop_word;
  uint16_t compare_rx_dummy;
  uint16_t compare_rx_raw_frame;
  uint16_t compare_value_14bit;

  uint16_t rx_history[AS5047P_RX_HISTORY_SIZE];
  uint8_t rx_history_head;
  uint8_t softspi_active;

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
 * 回环测试摘要结构体保留，但这一版驱动不再主动做复杂自检。
 * 如果后续需要，可以再单独扩展，不和正式读传感器路径耦合。
 */
typedef struct
{
  uint16_t tx_word[2];
  uint16_t rx_word[2];
  uint32_t status_word;
  uint32_t error_last;
  uint32_t pass_mask;
  uint8_t gpio_out_level[16];
  uint8_t gpio_in_level[16];
  uint32_t gpio_pass_mask;
  uint8_t gpio_rev_out_level[16];
  uint8_t gpio_rev_in_level[16];
  uint32_t gpio_rev_pass_mask;
} spi_loopback_summary_t;

void AS5048_init(int AS5048_ID, SPI_HandleTypeDef *spi, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint16_t AS5048_Read(const int AS5048_ID, uint16_t registerAddress);
void AS5048_getREGValue(const int AS5048_ID);
void AS5048_dataUpdate(const int AS5048_ID);

/* 兼容已有调试接口。 */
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
