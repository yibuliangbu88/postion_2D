#ifndef BOARD_NATIVE_H
#define BOARD_NATIVE_H

#include "app_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

void Board_GpioInit(void);
void Board_Spi1Init(void);
void Board_Spi2Init(void);
void Board_Usart1Init(void);
void Board_Usart2Init(void);
void Error_Handler(void);

uint32_t Board_GetTickMs(void);
void Board_DelayMs(uint32_t delay_ms);
app_status_t Board_UartWrite(USART_TypeDef *uart, const uint8_t *data, uint16_t len, uint32_t timeout_ms);
app_status_t Board_SpiTransfer(SPI_TypeDef *spi, const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms);
void Board_ClearUsartErrors(USART_TypeDef *uart);
void Hardware_Uart1RawWrite(const char *text);
int Hardware_Uart1ReadLine(uint8_t *data, uint16_t *len, uint16_t max_len);
uint16_t Board_Usart2ReadBytes(uint8_t *data, uint16_t max_len);
void Uart1_RxStart(void);
int Rcv_DealData(void);
uint32_t App_RtosGetRunTimeCounterValue(void);

extern volatile uint32_t g_usart2_init_count;
extern volatile uint32_t g_usart2_irq_count;
extern volatile uint32_t g_usart2_rx_byte_count;
extern volatile uint32_t g_usart2_rx_drop_count;
extern volatile uint32_t g_usart2_pe_count;
extern volatile uint32_t g_usart2_fe_count;
extern volatile uint32_t g_usart2_ne_count;
extern volatile uint32_t g_usart2_ore_count;
extern volatile uint16_t g_usart2_last_status;
extern volatile uint8_t g_usart2_last_byte;
extern volatile uint32_t g_usart1_irq_count;
extern volatile uint32_t g_usart1_rx_byte_count;
extern volatile uint32_t g_usart1_rx_line_count;
extern volatile uint32_t g_usart1_rx_overflow_count;
extern volatile uint32_t g_usart1_last_rx_tick;
extern volatile uint8_t g_usart1_last_byte;
extern volatile uint32_t g_usart1_tx_call_count;
extern volatile uint32_t g_usart1_tx_byte_count;
extern volatile uint16_t g_usart1_last_statr;
extern volatile uint16_t g_usart1_last_brr;
extern volatile uint32_t g_afio_pcfr1_after_usart1_cfg;
extern volatile uint32_t g_afio_pcfr2_after_usart1_cfg;
extern volatile uint32_t g_spi1_irq_count;
extern volatile uint32_t g_spi2_irq_count;
extern volatile uint32_t g_spi1_xfer_ok_count;
extern volatile uint32_t g_spi2_xfer_ok_count;
extern volatile uint32_t g_spi1_xfer_timeout_count;
extern volatile uint32_t g_spi2_xfer_timeout_count;
extern volatile uint32_t g_uart1_tx_irq_done_count;
extern volatile uint32_t g_uart2_tx_irq_done_count;
extern volatile uint32_t g_uart1_tx_timeout_count;
extern volatile uint32_t g_uart2_tx_timeout_count;

#ifdef __cplusplus
}
#endif

#endif
