#include "bsp_port.h"
#include "debug.h"

#define SOFT_I2C_DELAY_US  3u
#define SOFT_I2C_SDA_PIN   GPIO_Pin_1
#define SOFT_I2C_SCL_PIN   GPIO_Pin_2
#define UART1_TX_BUF_SIZE  64u

static volatile uint8_t uart1_tx_buf[UART1_TX_BUF_SIZE];
static volatile uint8_t uart1_tx_head = 0;
static volatile uint8_t uart1_tx_tail = 0;

static void soft_i2c_delay(void)
{
    Delay_Us(SOFT_I2C_DELAY_US);
}

static void soft_i2c_sda_high(void)
{
    GPIO_SetBits(GPIOC, SOFT_I2C_SDA_PIN);
}

static void soft_i2c_sda_low(void)
{
    GPIO_ResetBits(GPIOC, SOFT_I2C_SDA_PIN);
}

static void soft_i2c_scl_high(void)
{
    GPIO_SetBits(GPIOC, SOFT_I2C_SCL_PIN);
}

static void soft_i2c_scl_low(void)
{
    GPIO_ResetBits(GPIOC, SOFT_I2C_SCL_PIN);
}

static uint8_t soft_i2c_sda_read(void)
{
    return GPIO_ReadInputDataBit(GPIOC, SOFT_I2C_SDA_PIN);
}

static void soft_i2c_start(void)
{
    soft_i2c_sda_high();
    soft_i2c_scl_high();
    soft_i2c_delay();
    soft_i2c_sda_low();
    soft_i2c_delay();
    soft_i2c_scl_low();
    soft_i2c_delay();
}

static void soft_i2c_stop(void)
{
    soft_i2c_sda_low();
    soft_i2c_delay();
    soft_i2c_scl_high();
    soft_i2c_delay();
    soft_i2c_sda_high();
    soft_i2c_delay();
}

static int soft_i2c_write_byte(uint8_t data)
{
    uint8_t i;
    uint8_t ack;

    for(i = 0; i < 8u; i++)
    {
        if((data & 0x80u) != 0u)
        {
            soft_i2c_sda_high();
        }
        else
        {
            soft_i2c_sda_low();
        }

        soft_i2c_delay();
        soft_i2c_scl_high();
        soft_i2c_delay();
        soft_i2c_scl_low();
        data <<= 1;
    }

    soft_i2c_sda_high();
    soft_i2c_delay();
    soft_i2c_scl_high();
    soft_i2c_delay();
    ack = soft_i2c_sda_read();
    soft_i2c_scl_low();
    soft_i2c_delay();

    return (ack == 0u) ? 0 : -1;
}

static uint8_t soft_i2c_read_byte(uint8_t ack)
{
    uint8_t i;
    uint8_t data = 0;

    soft_i2c_sda_high();

    for(i = 0; i < 8u; i++)
    {
        data <<= 1;
        soft_i2c_scl_high();
        soft_i2c_delay();
        if(soft_i2c_sda_read() != 0u)
        {
            data |= 0x01u;
        }
        soft_i2c_scl_low();
        soft_i2c_delay();
    }

    if(ack)
    {
        soft_i2c_sda_low();
    }
    else
    {
        soft_i2c_sda_high();
    }

    soft_i2c_delay();
    soft_i2c_scl_high();
    soft_i2c_delay();
    soft_i2c_scl_low();
    soft_i2c_sda_high();
    soft_i2c_delay();

    return data;
}

static void uart1_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef usart = {0};
    NVIC_InitTypeDef nvic = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_5;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOD, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOD, &gpio);

    usart.USART_BaudRate = BSP_UART_BAUDRATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;

    USART_Init(USART1, &usart);

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
    USART_Cmd(USART1, ENABLE);
}

static void spi1_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    SPI_InitTypeDef spi = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO | RCC_APB2Periph_SPI1, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SPI1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOC, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &gpio);
    Bsp_PMW3901_CS_High();

    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_High;
    spi.SPI_CPHA = SPI_CPHA_2Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial = 7;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

static void i2c1_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(GPIOC, &gpio);

    soft_i2c_sda_high();
    soft_i2c_scl_high();
}

static void ws2812_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &gpio);
    Bsp_WS2812_SetLow();
}

void Bsp_Init(void)
{
    uart1_init();
    spi1_init();
    i2c1_init();
    ws2812_gpio_init();
}

void Bsp_DelayUs(uint32_t us)
{
    Delay_Us(us);
}

void Bsp_DelayMs(uint32_t ms)
{
    Delay_Ms(ms);
}

uint8_t Bsp_SPI1_Transfer(uint8_t data)
{
    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
    {
    }
    SPI_I2S_SendData(SPI1, data);
    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
    {
    }
    return (uint8_t)SPI_I2S_ReceiveData(SPI1);
}

void Bsp_PMW3901_CS_Low(void)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_4);
}

void Bsp_PMW3901_CS_High(void)
{
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
}

int Bsp_I2C_WriteReg16(uint8_t dev_addr_7b, uint16_t reg, const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if((data == 0) && (len != 0u))
    {
        return -1;
    }

    soft_i2c_start();
    if(soft_i2c_write_byte((uint8_t)(dev_addr_7b << 1)) != 0) goto nack;
    /* VL53L0X uses an 8-bit register index. */
    if(soft_i2c_write_byte((uint8_t)reg) != 0) goto nack;

    for(i = 0; i < len; i++)
    {
        if(soft_i2c_write_byte(data[i]) != 0) goto nack;
    }

    soft_i2c_stop();
    return 0;

nack:
    soft_i2c_stop();
    return -2;
}

int Bsp_I2C_ReadReg16(uint8_t dev_addr_7b, uint16_t reg, uint8_t *data, uint16_t len)
{
    uint16_t i;

    if((data == 0) || (len == 0u))
    {
        return -1;
    }

    soft_i2c_start();
    if(soft_i2c_write_byte((uint8_t)(dev_addr_7b << 1)) != 0) goto nack;
    /* VL53L0X uses an 8-bit register index. */
    if(soft_i2c_write_byte((uint8_t)reg) != 0) goto nack;
    soft_i2c_start();
    if(soft_i2c_write_byte((uint8_t)((dev_addr_7b << 1) | 0x01u)) != 0) goto nack;

    for(i = 0; i < len; i++)
    {
        data[i] = soft_i2c_read_byte((i < (uint16_t)(len - 1u)) ? 1u : 0u);
    }

    soft_i2c_stop();
    return 0;

nack:
    soft_i2c_stop();
    return -2;
}

void Bsp_UART1_SendByte(uint8_t data)
{
    uint8_t next;

    next = (uint8_t)((uart1_tx_head + 1u) % UART1_TX_BUF_SIZE);
    while(next == uart1_tx_tail)
    {
    }

    uart1_tx_buf[uart1_tx_head] = data;
    uart1_tx_head = next;
    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
}

void Bsp_UART1_SendBytes(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    for(i = 0; i < len; i++)
    {
        Bsp_UART1_SendByte(data[i]);
    }
}

void Bsp_UART1_SendString(const char *str)
{
    while(*str != '\0')
    {
        Bsp_UART1_SendByte((uint8_t)*str++);
    }
}

void Bsp_UART1_TxIRQHandler(void)
{
    if(USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        if(uart1_tx_tail != uart1_tx_head)
        {
            USART_SendData(USART1, uart1_tx_buf[uart1_tx_tail]);
            uart1_tx_tail = (uint8_t)((uart1_tx_tail + 1u) % UART1_TX_BUF_SIZE);
        }
        else
        {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }
}

void Bsp_WS2812_SetHigh(void)
{
    GPIO_SetBits(GPIOC, GPIO_Pin_3);
}

void Bsp_WS2812_SetLow(void)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_3);
}

void Bsp_EnterCritical(void)
{
    __disable_irq();
}

void Bsp_ExitCritical(void)
{
    __enable_irq();
}
