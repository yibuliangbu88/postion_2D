#ifndef BSP_UART_H
#define BSP_UART_H

#include "stm32f4xx.h"

/* 初始化 USART1，接收使用 DMA 空闲中断，发送使用 DMA 完成中断。 */
void uart1_init(uint32_t baud);
void DMA_USART1_Send(uint8_t *data, uint16_t size);
void USART1_IRQHandler(void);
void DMA2_Stream7_IRQHandler(void);

#endif
