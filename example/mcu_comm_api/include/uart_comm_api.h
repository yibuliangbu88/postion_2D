#ifndef UART_COMM_API_H
#define UART_COMM_API_H

#include <stdint.h>
#include "comm_api_common.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t (*uart_comm_write_fn)(const uint8_t *data,
                                      uint16_t len,
                                      uint32_t timeout_ms,
                                      void *user_ctx);

typedef int32_t (*uart_comm_read_fn)(uint8_t *data,
                                     uint16_t max_len,
                                     uint32_t timeout_ms,
                                     void *user_ctx);

typedef struct
{
  uart_comm_write_fn write;
  uart_comm_read_fn read;
  void *user_ctx;
} uart_comm_port_t;

int32_t uart_comm_init(uart_comm_port_t *port,
                       uart_comm_write_fn write_cb,
                       uart_comm_read_fn read_cb,
                       void *user_ctx);

int32_t uart_comm_send(uart_comm_port_t *port,
                       const uint8_t *data,
                       uint16_t len,
                       uint32_t timeout_ms);

int32_t uart_comm_recv(uart_comm_port_t *port,
                       uint8_t *data,
                       uint16_t max_len,
                       uint16_t *rx_len,
                       uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  /* UART_COMM_API_H */
