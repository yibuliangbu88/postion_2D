#ifndef BSP_PORT_H
#define BSP_PORT_H

#include "ch32v00x.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Current CH32V003F4P6 pin plan:
 * USART1_TX  PD5
 * USART1_RX  PD6
 * SPI1_SCK   PC5
 * SPI1_MOSI  PC6
 * SPI1_MISO  PC7
 * PMW3901_CS PC4
 * I2C1_SDA   PC1
 * I2C1_SCL   PC2
 * WS2812_DIN PC3
 *
 * Keep PD1/SWIO and PD7/NRST for download/debug.
 */

#define BSP_UART_BAUDRATE        115200u
#define BSP_I2C_VL53L1X_ADDR_7B  0x29u

void Bsp_Init(void);

void Bsp_DelayUs(uint32_t us);
void Bsp_DelayMs(uint32_t ms);

uint8_t Bsp_SPI1_Transfer(uint8_t data);
void Bsp_PMW3901_CS_Low(void);
void Bsp_PMW3901_CS_High(void);

/* The callback names are retained for portability; this VL53L0X bus uses 8-bit registers. */
int Bsp_I2C_WriteReg16(uint8_t dev_addr_7b, uint16_t reg, const uint8_t *data, uint16_t len);
int Bsp_I2C_ReadReg16(uint8_t dev_addr_7b, uint16_t reg, uint8_t *data, uint16_t len);

void Bsp_UART1_SendByte(uint8_t data);
void Bsp_UART1_SendBytes(const uint8_t *data, uint16_t len);
void Bsp_UART1_SendString(const char *str);
void Bsp_UART1_TxIRQHandler(void);

void Bsp_WS2812_SetHigh(void);
void Bsp_WS2812_SetLow(void);
void Bsp_EnterCritical(void);
void Bsp_ExitCritical(void);

#ifdef __cplusplus
}
#endif

#endif
