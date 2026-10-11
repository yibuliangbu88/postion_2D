#include "bsp_uart.h"
#include "bsp_odom.h"
#include <stddef.h>
#include <string.h>

#define USART1_DMA_BUFFER_SIZE (400U)
#define USART1_TX_QUEUE_DEPTH (4U)

static uint8_t g_usart1_rx_buffer[USART1_DMA_BUFFER_SIZE];
static uint8_t g_usart1_tx_buffer[USART1_DMA_BUFFER_SIZE];
static volatile uint16_t g_usart1_tx_queue_length[USART1_TX_QUEUE_DEPTH];
static uint8_t g_usart1_tx_queue[USART1_TX_QUEUE_DEPTH][USART1_DMA_BUFFER_SIZE];
static volatile uint8_t g_usart1_tx_queue_head;
static volatile uint8_t g_usart1_tx_queue_count;
static volatile uint8_t g_usart1_tx_busy;

static void usart1_start_queued_dma(void)
{
    (void)memcpy(g_usart1_tx_buffer,
                 g_usart1_tx_queue[g_usart1_tx_queue_head],
                 g_usart1_tx_queue_length[g_usart1_tx_queue_head]);
    DMA_SetCurrDataCounter(DMA2_Stream7,
                           g_usart1_tx_queue_length[g_usart1_tx_queue_head]);
    DMA_Cmd(DMA2_Stream7, ENABLE);
}

void uart1_init(uint32_t baud)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    DMA_InitTypeDef dma;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_DMA2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    USART_DeInit(USART1);
    USART_StructInit(&usart);
    usart.USART_BaudRate = baud;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    DMA_DeInit(DMA2_Stream5);
    while (DMA_GetCmdStatus(DMA2_Stream5) != DISABLE) {}
    DMA_StructInit(&dma);
    dma.DMA_Channel = DMA_Channel_4;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_Memory0BaseAddr = (uint32_t)g_usart1_rx_buffer;
    dma.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize = USART1_DMA_BUFFER_SIZE;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_VeryHigh;
    dma.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold = DMA_FIFOThreshold_1QuarterFull;
    dma.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(DMA2_Stream5, &dma);

    DMA_DeInit(DMA2_Stream7);
    while (DMA_GetCmdStatus(DMA2_Stream7) != DISABLE) {}
    dma.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    dma.DMA_Memory0BaseAddr = (uint32_t)g_usart1_tx_buffer;
    dma.DMA_BufferSize = USART1_DMA_BUFFER_SIZE;
    dma.DMA_Priority = DMA_Priority_Medium;
    DMA_Init(DMA2_Stream7, &dma);

    DMA_ClearFlag(DMA2_Stream5, DMA_FLAG_TCIF5 | DMA_FLAG_HTIF5 | DMA_FLAG_TEIF5);
    DMA_ClearFlag(DMA2_Stream7, DMA_FLAG_TCIF7 | DMA_FLAG_HTIF7 | DMA_FLAG_TEIF7);
    DMA_ITConfig(DMA2_Stream7, DMA_IT_TC, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Rx | USART_DMAReq_Tx, ENABLE);
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = DMA2_Stream7_IRQn;
    nvic.NVIC_IRQChannelSubPriority = 1U;
    NVIC_Init(&nvic);

    DMA_SetCurrDataCounter(DMA2_Stream5, USART1_DMA_BUFFER_SIZE);
    DMA_Cmd(DMA2_Stream5, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    uint16_t length;

    if (USART_GetITStatus(USART1, USART_IT_IDLE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
        DMA_Cmd(DMA2_Stream5, DISABLE);
        length = (uint16_t)(USART1_DMA_BUFFER_SIZE - DMA_GetCurrDataCounter(DMA2_Stream5));
        if (length > 0U)
        {
            (void)BSP_Odom_Receive(g_usart1_rx_buffer, length);
        }
        DMA_ClearFlag(DMA2_Stream5, DMA_FLAG_TCIF5 | DMA_FLAG_HTIF5 | DMA_FLAG_TEIF5);
        DMA_SetCurrDataCounter(DMA2_Stream5, USART1_DMA_BUFFER_SIZE);
        DMA_Cmd(DMA2_Stream5, ENABLE);
    }

    if (USART_GetITStatus(USART1, USART_IT_TC) != RESET)
    {
        USART_ITConfig(USART1, USART_IT_TC, DISABLE);
        USART_ClearITPendingBit(USART1, USART_IT_TC);
        DMA_Cmd(DMA2_Stream7, DISABLE);
        if (g_usart1_tx_queue_count > 0U)
        {
            g_usart1_tx_queue_head = (uint8_t)((g_usart1_tx_queue_head + 1U) %
                                                USART1_TX_QUEUE_DEPTH);
            g_usart1_tx_queue_count--;
        }
        if (g_usart1_tx_queue_count > 0U)
        {
            g_usart1_tx_busy = 1U;
            usart1_start_queued_dma();
        }
        else
        {
            g_usart1_tx_busy = 0U;
        }
    }
}

void DMA2_Stream7_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA2_Stream7, DMA_IT_TCIF7) != RESET)
    {
        DMA_ClearITPendingBit(DMA2_Stream7, DMA_IT_TCIF7);
        DMA_Cmd(DMA2_Stream7, DISABLE);
        USART_ITConfig(USART1, USART_IT_TC, ENABLE);
    }
}

void DMA_USART1_Send(uint8_t *data, uint16_t size)
{
    uint8_t tail;

    if ((data == NULL) || (size == 0U) || (size > USART1_DMA_BUFFER_SIZE))
    {
        return;
    }

    __disable_irq();
    if (g_usart1_tx_queue_count >= USART1_TX_QUEUE_DEPTH)
    {
        __enable_irq();
        return;
    }

    tail = (uint8_t)((g_usart1_tx_queue_head + g_usart1_tx_queue_count) %
                     USART1_TX_QUEUE_DEPTH);
    (void)memcpy(g_usart1_tx_queue[tail], data, size);
    g_usart1_tx_queue_length[tail] = size;
    g_usart1_tx_queue_count++;
    if (g_usart1_tx_busy == 0U)
    {
        g_usart1_tx_busy = 1U;
        usart1_start_queued_dma();
    }
    __enable_irq();
}
