#include "board_native.h"
#include "app_build_config.h"
#include "yb_imu.h"
#include "debug.h"
#include <string.h>

#ifndef APP_IMU_UART_RX_RING_SIZE
#define APP_IMU_UART_RX_RING_SIZE (1024U)
#endif

volatile uint32_t g_usart2_init_count = 0U;
volatile uint32_t g_usart2_irq_count = 0U;
volatile uint32_t g_usart2_rx_byte_count = 0U;
volatile uint32_t g_usart2_rx_drop_count = 0U;
volatile uint32_t g_usart2_pe_count = 0U;
volatile uint32_t g_usart2_fe_count = 0U;
volatile uint32_t g_usart2_ne_count = 0U;
volatile uint32_t g_usart2_ore_count = 0U;
volatile uint16_t g_usart2_last_status = 0U;
volatile uint8_t g_usart2_last_byte = 0U;
volatile uint32_t g_usart1_irq_count = 0U;
volatile uint32_t g_usart1_rx_byte_count = 0U;
volatile uint32_t g_usart1_rx_line_count = 0U;
volatile uint32_t g_usart1_rx_overflow_count = 0U;
volatile uint32_t g_usart1_last_rx_tick = 0U;
volatile uint8_t g_usart1_last_byte = 0U;
volatile uint32_t g_usart1_tx_call_count = 0U;
volatile uint32_t g_usart1_tx_byte_count = 0U;
volatile uint16_t g_usart1_last_statr = 0U;
volatile uint16_t g_usart1_last_brr = 0U;
volatile uint32_t g_afio_pcfr1_after_usart1_cfg = 0U;
volatile uint32_t g_afio_pcfr2_after_usart1_cfg = 0U;
volatile uint32_t g_spi1_irq_count = 0U;
volatile uint32_t g_spi2_irq_count = 0U;
volatile uint32_t g_spi1_xfer_ok_count = 0U;
volatile uint32_t g_spi2_xfer_ok_count = 0U;
volatile uint32_t g_spi1_xfer_timeout_count = 0U;
volatile uint32_t g_spi2_xfer_timeout_count = 0U;
volatile uint32_t g_uart1_tx_irq_done_count = 0U;
volatile uint32_t g_uart2_tx_irq_done_count = 0U;
volatile uint32_t g_uart1_tx_timeout_count = 0U;
volatile uint32_t g_uart2_tx_timeout_count = 0U;

static uint8_t g_usart1_rx_line[128];
static uint16_t g_usart1_rx_line_len = 0U;
static uint8_t g_usart1_ready_line[128];
static volatile uint16_t g_usart1_ready_line_len = 0U;

static volatile uint16_t g_usart2_rx_ring_head = 0U;
static volatile uint16_t g_usart2_rx_ring_tail = 0U;
static uint8_t g_usart2_rx_ring[APP_IMU_UART_RX_RING_SIZE];

typedef struct
{
  SPI_TypeDef *spi;
  const uint8_t *tx;
  uint8_t *rx;
  volatile uint16_t len;
  volatile uint16_t tx_index;
  volatile uint16_t rx_index;
  volatile uint8_t busy;
  volatile app_status_t status;
  TaskHandle_t waiter;
} board_spi_xfer_t;

typedef struct
{
  USART_TypeDef *uart;
  const uint8_t *tx;
  volatile uint16_t len;
  volatile uint16_t tx_index;
  volatile uint8_t busy;
  volatile app_status_t status;
  TaskHandle_t waiter;
} board_uart_tx_t;

static board_spi_xfer_t g_spi1_xfer = {0};
static board_spi_xfer_t g_spi2_xfer = {0};
static board_uart_tx_t g_uart1_tx = {0};
static board_uart_tx_t g_uart2_tx = {0};

static uint32_t Board_MakePollBudget(uint32_t timeout_ms)
{
  uint32_t budget;

  if (timeout_ms == APP_MAX_DELAY)
  {
    timeout_ms = 50U;
  }
  else if (timeout_ms == 0U)
  {
    timeout_ms = 1U;
  }

  budget = ((SystemCoreClock / 1000U) / 8U) * timeout_ms;
  if (budget < 1000U)
  {
    budget = 1000U;
  }
  return budget;
}

static int Board_PollBudgetExpired(uint32_t *budget)
{
  if ((budget == NULL) || (*budget == 0U))
  {
    return 1;
  }
  (*budget)--;
  return 0;
}

static void Board_Usart2RxRingPushFromIsr(uint8_t byte)
{
  uint16_t next_head;

  next_head = (uint16_t)(g_usart2_rx_ring_head + 1U);
  if (next_head >= APP_IMU_UART_RX_RING_SIZE)
  {
    next_head = 0U;
  }

  if (next_head == g_usart2_rx_ring_tail)
  {
    g_usart2_rx_drop_count++;
    return;
  }

  g_usart2_rx_ring[g_usart2_rx_ring_head] = byte;
  g_usart2_rx_ring_head = next_head;
}

uint32_t Board_GetTickMs(void)
{
  return (uint32_t)xTaskGetTickCount();
}

void Board_DelayMs(uint32_t delay_ms)
{
  Delay_Ms(delay_ms);
}

void Board_ClearUsartErrors(USART_TypeDef *uart)
{
  volatile uint32_t status;
  volatile uint16_t data;

  if (uart == NULL)
  {
    return;
  }

  status = uart->STATR;
  data = uart->DATAR;
  (void)status;
  (void)data;
}

static uint16_t Board_MapSpiPrescaler(uint32_t prescaler)
{
  switch (prescaler)
  {
    case SPI_BAUDRATEPRESCALER_2: return SPI_BaudRatePrescaler_2;
    case SPI_BAUDRATEPRESCALER_4: return SPI_BaudRatePrescaler_4;
    case SPI_BAUDRATEPRESCALER_8: return SPI_BaudRatePrescaler_8;
    case SPI_BAUDRATEPRESCALER_16: return SPI_BaudRatePrescaler_16;
    case SPI_BAUDRATEPRESCALER_32: return SPI_BaudRatePrescaler_32;
    case SPI_BAUDRATEPRESCALER_64: return SPI_BaudRatePrescaler_64;
    case SPI_BAUDRATEPRESCALER_128: return SPI_BaudRatePrescaler_128;
    case SPI_BAUDRATEPRESCALER_256:
    default: return SPI_BaudRatePrescaler_256;
  }
}

static void Board_SpiInit(SPI_TypeDef *spi)
{
  SPI_InitTypeDef init;

  SPI_I2S_DeInit(spi);
  SPI_StructInit(&init);
  init.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  init.SPI_Mode = SPI_Mode_Master;
  init.SPI_DataSize = (APP_MAG_ENCODER_SPI_DATASIZE == SPI_DATASIZE_16BIT) ? SPI_DataSize_16b : SPI_DataSize_8b;
  init.SPI_CPOL = (APP_MAG_ENCODER_SPI_POLARITY == SPI_POLARITY_HIGH) ? SPI_CPOL_High : SPI_CPOL_Low;
  init.SPI_CPHA = (APP_MAG_ENCODER_SPI_PHASE == SPI_PHASE_2EDGE) ? SPI_CPHA_2Edge : SPI_CPHA_1Edge;
  init.SPI_NSS = SPI_NSS_Soft;
  init.SPI_BaudRatePrescaler = Board_MapSpiPrescaler(APP_MAG_ENCODER_SPI_PRESCALER);
  init.SPI_FirstBit = SPI_FirstBit_MSB;
  init.SPI_CRCPolynomial = 7U;
  SPI_Init(spi, &init);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_TXE, DISABLE);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_RXNE, DISABLE);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_ERR, DISABLE);
  SPI_Cmd(spi, ENABLE);
}

static void Hardware_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                         RCC_APB2Periph_GPIOB |
                         RCC_APB2Periph_GPIOC |
                         RCC_APB2Periph_AFIO |
                         RCC_APB2Periph_SPI1 |
                         RCC_APB2Periph_USART1, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2 |
                         RCC_APB1Periph_USART2, ENABLE);

  AFIO->PCFR1 &= (uint32_t)~0x00000004U;
  AFIO->PCFR2 &= (uint32_t)~0x04000000U;
  g_afio_pcfr1_after_usart1_cfg = AFIO->PCFR1;
  g_afio_pcfr2_after_usart1_cfg = AFIO->PCFR2;

  gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
  gpio.GPIO_Mode = GPIO_Mode_AF_PP;
  gpio.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_6;
  gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15;
  gpio.GPIO_Mode = GPIO_Mode_AF_PP;
  GPIO_Init(GPIOB, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_14;
  gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOB, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_4;
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOA, &gpio);
  GPIO_SetBits(GPIOA, GPIO_Pin_4);

  gpio.GPIO_Pin = GPIO_Pin_12;
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  gpio.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(GPIOB, &gpio);
  GPIO_SetBits(GPIOB, GPIO_Pin_12);

  gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_2;
  gpio.GPIO_Mode = GPIO_Mode_AF_PP;
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_3;
  gpio.GPIO_Mode = GPIO_Mode_IPU;
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_9;
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOB, &gpio);
  GPIO_ResetBits(GPIOB, GPIO_Pin_9);
  Delay_Ms(5U);
  GPIO_SetBits(GPIOB, GPIO_Pin_9);

  gpio.GPIO_Pin = GPIO_Pin_13;
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOC, &gpio);
  GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

void Board_GpioInit(void)
{
  Hardware_GPIO_Init();

  /* PB11: 状态指示灯，高电平点亮；该引脚不再作为 I2C2_SDA 使用。 */
  GPIO_InitTypeDef led_gpio;
  led_gpio.GPIO_Pin = GPIO_Pin_11;
  led_gpio.GPIO_Speed = GPIO_Speed_50MHz;
  led_gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOB, &led_gpio);
  GPIO_ResetBits(GPIOB, GPIO_Pin_11);
}

void Board_Spi1Init(void)
{
  Board_SpiInit(SPI1);
  /* MT6826S currently uses polling transfers. Keep SPI IRQs disabled so
   * stale TXE/RXNE events cannot enter an unused interrupt state machine. */
  NVIC_DisableIRQ(SPI1_IRQn);
}

void Board_Spi2Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* Re-assert the native SPI2 pin mux here.  PB12 is software CS and must
   * never be left under the SPI alternate-function/NSS control. */
  gpio.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15;
  gpio.GPIO_Speed = GPIO_Speed_50MHz;
  gpio.GPIO_Mode = GPIO_Mode_AF_PP;
  GPIO_Init(GPIOB, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_14;
  gpio.GPIO_Mode = GPIO_Mode_IPU;
  GPIO_Init(GPIOB, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_12;
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOB, &gpio);
  GPIO_SetBits(GPIOB, GPIO_Pin_12);

  Board_SpiInit(SPI2);
  NVIC_DisableIRQ(SPI2_IRQn);
}

static void Board_UsartInit(USART_TypeDef *uart, uint32_t baudrate)
{
  USART_InitTypeDef init;

  USART_ITConfig(uart, USART_IT_RXNE, DISABLE);
  USART_DeInit(uart);
  USART_StructInit(&init);
  init.USART_BaudRate = baudrate;
  init.USART_WordLength = USART_WordLength_8b;
  init.USART_StopBits = USART_StopBits_1;
  init.USART_Parity = USART_Parity_No;
  init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  init.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(uart, &init);
  USART_ITConfig(uart, USART_IT_TXE, DISABLE);
  USART_ITConfig(uart, USART_IT_TC, DISABLE);
  USART_Cmd(uart, ENABLE);
  Board_ClearUsartErrors(uart);
}

void Board_Usart1Init(void)
{
  Board_UsartInit(USART1, APP_MESSAGE_UART1_BAUDRATE);
  NVIC_SetPriority(USART1_IRQn, 0xE0);
  NVIC_EnableIRQ(USART1_IRQn);
}

void Board_Usart2Init(void)
{
  Board_UsartInit(USART2, APP_IMU_UART_BAUDRATE);
  g_usart2_rx_ring_head = 0U;
  g_usart2_rx_ring_tail = 0U;
  USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
  g_usart2_init_count++;
  NVIC_SetPriority(USART2_IRQn, 0xE0);
  NVIC_EnableIRQ(USART2_IRQn);
}

app_status_t Board_UartWrite(USART_TypeDef *uart, const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
  uint16_t i;
  uint32_t budget;

  if ((uart == NULL) || (data == NULL) || (len == 0U))
  {
    return APP_ERROR;
  }

  budget = Board_MakePollBudget(timeout_ms);
  USART_ITConfig(uart, USART_IT_TXE, DISABLE);
  USART_ITConfig(uart, USART_IT_TC, DISABLE);
  for (i = 0U; i < len; i++)
  {
    while (USART_GetFlagStatus(uart, USART_FLAG_TXE) == RESET)
    {
      if (Board_PollBudgetExpired(&budget) != 0)
      {
        if (uart == USART1) { g_uart1_tx_timeout_count++; }
        if (uart == USART2) { g_uart2_tx_timeout_count++; }
        return APP_TIMEOUT;
      }
    }
    USART_SendData(uart, data[i]);
    if (uart == USART1)
    {
      g_usart1_tx_byte_count++;
      g_usart1_last_statr = USART1->STATR;
    }
  }

  while (USART_GetFlagStatus(uart, USART_FLAG_TC) == RESET)
  {
    if (Board_PollBudgetExpired(&budget) != 0)
    {
      if (uart == USART1) { g_uart1_tx_timeout_count++; }
      if (uart == USART2) { g_uart2_tx_timeout_count++; }
      return APP_TIMEOUT;
    }
  }

  if (uart == USART1) { g_uart1_tx_irq_done_count++; }
  if (uart == USART2) { g_uart2_tx_irq_done_count++; }
  return APP_OK;
}

void Hardware_Uart1RawWrite(const char *text)
{
  if (text == NULL)
  {
    return;
  }

  g_usart1_tx_call_count++;
  g_usart1_last_brr = USART1->BRR;
  while (*text != '\0')
  {
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint8_t)*text);
    g_usart1_tx_byte_count++;
    g_usart1_last_statr = USART1->STATR;
    text++;
  }

  while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
  {
  }
  g_usart1_last_statr = USART1->STATR;
}

app_status_t Board_SpiTransfer(SPI_TypeDef *spi, const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms)
{
  uint16_t i;
  uint32_t budget;
  volatile uint16_t spi_status;

  if ((spi == NULL) || (tx == NULL) || (rx == NULL) || (len == 0U))
  {
    return APP_ERROR;
  }

  budget = Board_MakePollBudget(timeout_ms);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_TXE, DISABLE);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_RXNE, DISABLE);
  SPI_I2S_ITConfig(spi, SPI_I2S_IT_ERR, DISABLE);
  /* SPI2 can be left disabled or with OVR/RXNE latched after an interrupt
   * path.  Restore the master before starting the next chip-select frame. */
  SPI_Cmd(spi, DISABLE);
  SPI_Cmd(spi, ENABLE);
  (void)SPI_I2S_ReceiveData(spi);
  spi_status = spi->STATR;
  (void)spi_status;

  for (i = 0U; i < len; i++)
  {
    while (SPI_I2S_GetFlagStatus(spi, SPI_I2S_FLAG_TXE) == RESET)
    {
      if (Board_PollBudgetExpired(&budget) != 0)
      {
        if (spi == SPI1) { g_spi1_xfer_timeout_count++; }
        if (spi == SPI2) { g_spi2_xfer_timeout_count++; }
        return APP_TIMEOUT;
      }
    }

    SPI_I2S_SendData(spi, tx[i]);

    while (SPI_I2S_GetFlagStatus(spi, SPI_I2S_FLAG_RXNE) == RESET)
    {
      if (Board_PollBudgetExpired(&budget) != 0)
      {
        if (spi == SPI1) { g_spi1_xfer_timeout_count++; }
        if (spi == SPI2) { g_spi2_xfer_timeout_count++; }
        return APP_TIMEOUT;
      }
    }

    rx[i] = (uint8_t)SPI_I2S_ReceiveData(spi);
  }

  while (SPI_I2S_GetFlagStatus(spi, SPI_I2S_FLAG_BSY) != RESET)
  {
    if (Board_PollBudgetExpired(&budget) != 0)
    {
      return APP_TIMEOUT;
    }
  }

  if (spi == SPI1) { g_spi1_xfer_ok_count++; }
  if (spi == SPI2) { g_spi2_xfer_ok_count++; }
  return APP_OK;
}

static void Board_SpiIrqHandler(board_spi_xfer_t *ctx)
{
  BaseType_t higher_priority_woken = pdFALSE;
  SPI_TypeDef *spi;

  if ((ctx == NULL) || (ctx->busy == 0U) || (ctx->spi == NULL))
  {
    return;
  }

  spi = ctx->spi;
  if (spi == SPI1) { g_spi1_irq_count++; }
  if (spi == SPI2) { g_spi2_irq_count++; }

  if (SPI_I2S_GetITStatus(spi, SPI_I2S_IT_ERR) != RESET)
  {
    volatile uint16_t dummy;
    dummy = SPI_I2S_ReceiveData(spi);
    (void)dummy;
    SPI_I2S_ClearITPendingBit(spi, SPI_I2S_IT_ERR);
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_TXE, DISABLE);
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_RXNE, DISABLE);
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_ERR, DISABLE);
    ctx->status = APP_ERROR;
    ctx->busy = 0U;
    if (ctx->waiter != NULL)
    {
      vTaskNotifyGiveFromISR(ctx->waiter, &higher_priority_woken);
      portYIELD_FROM_ISR(higher_priority_woken);
    }
    return;
  }

  while ((ctx->rx_index < ctx->len) &&
         (SPI_I2S_GetITStatus(spi, SPI_I2S_IT_RXNE) != RESET))
  {
    ctx->rx[ctx->rx_index++] = (uint8_t)SPI_I2S_ReceiveData(spi);
  }

  if (ctx->rx_index >= ctx->len)
  {
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_TXE, DISABLE);
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_RXNE, DISABLE);
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_ERR, DISABLE);
    ctx->status = APP_OK;
    ctx->busy = 0U;
    if (spi == SPI1) { g_spi1_xfer_ok_count++; }
    if (spi == SPI2) { g_spi2_xfer_ok_count++; }
    if (ctx->waiter != NULL)
    {
      vTaskNotifyGiveFromISR(ctx->waiter, &higher_priority_woken);
      portYIELD_FROM_ISR(higher_priority_woken);
    }
    return;
  }

  if ((ctx->tx_index < ctx->len) &&
      (SPI_I2S_GetITStatus(spi, SPI_I2S_IT_TXE) != RESET))
  {
    SPI_I2S_SendData(spi, ctx->tx[ctx->tx_index++]);
  }

  if (ctx->tx_index >= ctx->len)
  {
    SPI_I2S_ITConfig(spi, SPI_I2S_IT_TXE, DISABLE);
  }
}

void SPI1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void SPI1_IRQHandler(void)
{
  GET_INT_SP();
  Board_SpiIrqHandler(&g_spi1_xfer);
  FREE_INT_SP();
}

void SPI2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void SPI2_IRQHandler(void)
{
  GET_INT_SP();
  Board_SpiIrqHandler(&g_spi2_xfer);
  FREE_INT_SP();
}

static void Board_UartTxIrqHandler(board_uart_tx_t *ctx)
{
  BaseType_t higher_priority_woken = pdFALSE;
  USART_TypeDef *uart;

  if ((ctx == NULL) || (ctx->busy == 0U) || (ctx->uart == NULL))
  {
    return;
  }

  uart = ctx->uart;

  if ((ctx->tx_index < ctx->len) &&
      (USART_GetITStatus(uart, USART_IT_TXE) != RESET))
  {
    USART_SendData(uart, ctx->tx[ctx->tx_index++]);
    if (uart == USART1)
    {
      g_usart1_tx_byte_count++;
      g_usart1_last_statr = USART1->STATR;
    }
  }

  if (ctx->tx_index >= ctx->len)
  {
    USART_ITConfig(uart, USART_IT_TXE, DISABLE);
    USART_ITConfig(uart, USART_IT_TC, ENABLE);
  }

  if ((ctx->tx_index >= ctx->len) &&
      (USART_GetITStatus(uart, USART_IT_TC) != RESET))
  {
    USART_ITConfig(uart, USART_IT_TC, DISABLE);
    USART_ClearITPendingBit(uart, USART_IT_TC);
    ctx->status = APP_OK;
    ctx->busy = 0U;
    if (uart == USART1) { g_uart1_tx_irq_done_count++; }
    if (uart == USART2) { g_uart2_tx_irq_done_count++; }
    if (ctx->waiter != NULL)
    {
      vTaskNotifyGiveFromISR(ctx->waiter, &higher_priority_woken);
      portYIELD_FROM_ISR(higher_priority_woken);
    }
  }
}

void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART1_IRQHandler(void)
{
  uint16_t status;

  GET_INT_SP();
  g_usart1_irq_count++;

  Board_UartTxIrqHandler(&g_uart1_tx);

  status = (uint16_t)USART1->STATR;
  g_usart1_last_statr = status;
  if ((status & (USART_FLAG_PE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_ORE)) != 0U)
  {
    volatile uint16_t dummy;
    dummy = USART_ReceiveData(USART1);
    (void)dummy;
    g_usart1_rx_overflow_count++;
    FREE_INT_SP();
    return;
  }

  while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
  {
    uint8_t byte = (uint8_t)USART_ReceiveData(USART1);
    g_usart1_last_byte = byte;
    g_usart1_rx_byte_count++;
    g_usart1_last_rx_tick = (uint32_t)xTaskGetTickCountFromISR();

    /* V2 binary frames start with AA 55 and use Byte 4 as payload length. */
    if (((g_usart1_rx_line_len == 0U) && (byte == 0xAAU)) ||
        ((g_usart1_rx_line_len > 0U) && (g_usart1_rx_line[0] == 0xAAU)))
    {
      uint16_t expected_len = 0U;

      if (g_usart1_rx_line_len < (uint16_t)sizeof(g_usart1_rx_line))
      {
        g_usart1_rx_line[g_usart1_rx_line_len++] = byte;
      }
      else
      {
        g_usart1_rx_line_len = 0U;
        g_usart1_rx_overflow_count++;
      }

      if ((g_usart1_rx_line_len >= 2U) && (g_usart1_rx_line[1] != 0x55U))
      {
        /* A false 0xAA start must not hold the receiver in binary mode. */
        g_usart1_rx_line_len = 0U;
        g_usart1_rx_overflow_count++;
      }
      else if (g_usart1_rx_line_len >= 5U)
      {
        expected_len = (uint16_t)g_usart1_rx_line[4] + 8U;
        if ((expected_len < 8U) || (expected_len > (uint16_t)sizeof(g_usart1_rx_line)))
        {
          g_usart1_rx_line_len = 0U;
          g_usart1_rx_overflow_count++;
        }
        else if (g_usart1_rx_line_len == expected_len)
        {
          if (g_usart1_ready_line_len == 0U)
          {
            memcpy(g_usart1_ready_line, g_usart1_rx_line, expected_len);
            g_usart1_ready_line_len = expected_len;
            g_usart1_rx_line_count++;
          }
          else
          {
            g_usart1_rx_overflow_count++;
          }
          g_usart1_rx_line_len = 0U;
        }
        else if (g_usart1_rx_line_len > expected_len)
        {
          g_usart1_rx_line_len = 0U;
          g_usart1_rx_overflow_count++;
        }
      }
    }
    else if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n'))
    {
      if (g_usart1_rx_line_len > 0U)
      {
        if (g_usart1_ready_line_len == 0U)
        {
          memcpy(g_usart1_ready_line, g_usart1_rx_line, g_usart1_rx_line_len);
          g_usart1_ready_line_len = g_usart1_rx_line_len;
          g_usart1_rx_line_count++;
        }
        else
        {
          g_usart1_rx_overflow_count++;
        }
        g_usart1_rx_line_len = 0U;
      }
    }
    else if (g_usart1_rx_line_len < (uint16_t)sizeof(g_usart1_rx_line))
    {
      g_usart1_rx_line[g_usart1_rx_line_len++] = byte;
    }
    else
    {
      g_usart1_rx_line_len = 0U;
      g_usart1_rx_overflow_count++;
    }

    USART_ClearITPendingBit(USART1, USART_IT_RXNE);
  }

  Board_UartTxIrqHandler(&g_uart1_tx);
  FREE_INT_SP();
}

int Hardware_Uart1ReadLine(uint8_t *data, uint16_t *len, uint16_t max_len)
{
  uint16_t copy_len;
  uint32_t now_tick;

  if ((data == NULL) || (len == NULL) || (max_len == 0U))
  {
    return 0;
  }

  now_tick = (uint32_t)xTaskGetTickCount();
  __disable_irq();
  if ((g_usart1_ready_line_len == 0U) &&
      (g_usart1_rx_line_len > 0U) &&
      ((now_tick - g_usart1_last_rx_tick) >= 10U))
  {
    memcpy(g_usart1_ready_line, g_usart1_rx_line, g_usart1_rx_line_len);
    g_usart1_ready_line_len = g_usart1_rx_line_len;
    g_usart1_rx_line_len = 0U;
    g_usart1_rx_line_count++;
  }

  if (g_usart1_ready_line_len == 0U)
  {
    __enable_irq();
    return 0;
  }

  copy_len = g_usart1_ready_line_len;
  if (copy_len > max_len)
  {
    copy_len = max_len;
  }
  memcpy(data, g_usart1_ready_line, copy_len);
  g_usart1_ready_line_len = 0U;
  __enable_irq();

  *len = copy_len;
  return 1;
}

uint16_t Board_Usart2ReadBytes(uint8_t *data, uint16_t max_len)
{
  uint16_t count = 0U;

  if ((data == NULL) || (max_len == 0U))
  {
    return 0U;
  }

  while (count < max_len)
  {
    __disable_irq();
    if (g_usart2_rx_ring_tail == g_usart2_rx_ring_head)
    {
      __enable_irq();
      break;
    }

    data[count] = g_usart2_rx_ring[g_usart2_rx_ring_tail];
    g_usart2_rx_ring_tail = (uint16_t)(g_usart2_rx_ring_tail + 1U);
    if (g_usart2_rx_ring_tail >= APP_IMU_UART_RX_RING_SIZE)
    {
      g_usart2_rx_ring_tail = 0U;
    }
    __enable_irq();

    count++;
  }

  return count;
}

void USART2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART2_IRQHandler(void)
{
  uint16_t status;

  GET_INT_SP();
  g_usart2_irq_count++;
  Board_UartTxIrqHandler(&g_uart2_tx);

  status = (uint16_t)USART2->STATR;
  g_usart2_last_status = status;

  if ((status & USART_FLAG_PE) != 0U) { g_usart2_pe_count++; }
  if ((status & USART_FLAG_FE) != 0U) { g_usart2_fe_count++; }
  if ((status & USART_FLAG_NE) != 0U) { g_usart2_ne_count++; }
  if ((status & USART_FLAG_ORE) != 0U) { g_usart2_ore_count++; }

  while (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET)
  {
    uint8_t byte = (uint8_t)USART_ReceiveData(USART2);
    g_usart2_last_byte = byte;
    g_usart2_rx_byte_count++;
    Board_Usart2RxRingPushFromIsr(byte);
    USART_ClearITPendingBit(USART2, USART_IT_RXNE);
  }

  if ((status & (USART_FLAG_PE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_ORE)) != 0U)
  {
    Board_ClearUsartErrors(USART2);
  }

  Board_UartTxIrqHandler(&g_uart2_tx);
  FREE_INT_SP();
}

void Uart1_RxStart(void)
{
  Board_ClearUsartErrors(USART1);
  USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
  NVIC_EnableIRQ(USART1_IRQn);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    GPIO_ResetBits(GPIOC, GPIO_Pin_13);
  }
}
