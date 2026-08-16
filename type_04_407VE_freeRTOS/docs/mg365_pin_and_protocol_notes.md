# M-G365 public pin notes and MG3XX protocol driver notes

## Public pin mapping found online

Public Epson briefs confirm the M-G365 signal set:

- SIN / SOUT
- SDI / SDO / SCLK / /CS
- VCC / GND / /RST
- DRDY (GPIO1)
- GPIO2 (EXT)

For exact public pin numbers, the most useful openly accessible document found was the Epson relay-board manual:

- `M-G32EV051 relay board`
- document: `m-g32ev051_e_rev20230324.pdf`

It exposes the 9-pin UART-side connector numbering used with the G3xx family:

1. SOUT
2. SIN
3. GND
4. VCC
5. GPIO2 / EXT
6. GPIO1 / DRDY
7. /CS
8. /RST
9. NC

Important caveat:

- this is a public relay-board / breakout-side numbering reference
- a full public M-G365 package pin table was not found during this pass
- before committing a PCB, cross-check the exact M-G365 variant suffix and official detailed datasheet from Epson

## Driver files added

- `BSP/mg3xx_protocol.h`
- `BSP/mg3xx_protocol.c`

The driver is protocol-only and does not perform HAL UART or HAL SPI transfers.

It provides:

- UART command builders
- SPI command-word builders
- burst format decoding from `BURST_CTRL1/2`
- expected UART frame length calculation
- expected SPI burst word count calculation
- UART checksum verification and parsing
- SPI checksum verification and parsing

## Typical usage

1. Build the burst format once from the register values you configured:

```c
mg3xx_burst_format_t fmt;
mg3xx_burst_format_from_ctrl(0xF007U, 0x7000U, &fmt);
```

2. Ask the driver for the expected frame length:

```c
size_t rx_len = mg3xx_uart_expected_frame_length(&fmt);
```

3. Receive exactly that many bytes with your own DMA / ISR layer.

4. Parse:

```c
mg3xx_burst_data_t data;
mg3xx_status_t st;

st = mg3xx_parse_uart_frame(rx_buf, rx_len, &fmt, &data);
```

5. For SPI burst mode, receive the words after the burst command and parse:

```c
mg3xx_burst_data_t data;
mg3xx_status_t st;

st = mg3xx_parse_spi_burst_words(rx_words, rx_word_count, &fmt, &data);
```

## Command examples

Set window 1 over UART:

```c
uint8_t cmd[3];
mg3xx_uart_build_set_window(MG3XX_WINDOW1, cmd);
```

Read register `0x02` over UART:

```c
uint8_t cmd[3];
mg3xx_uart_build_read_reg(0x02U, cmd);
```

Enter sampling mode over UART:

```c
uint8_t cmd[3];
mg3xx_uart_build_mode_cmd(MG3XX_MODE_CMD_SAMPLING, cmd);
```

Build SPI burst command word:

```c
uint16_t burst = mg3xx_spi_make_burst_word();
```
