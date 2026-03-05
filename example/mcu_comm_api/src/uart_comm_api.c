#include "uart_comm_api.h"

int32_t uart_comm_init(uart_comm_port_t *port,
                       uart_comm_write_fn write_cb,
                       uart_comm_read_fn read_cb,
                       void *user_ctx)
{
  if ((port == 0) || (write_cb == 0) || (read_cb == 0))
  {
    return COMM_API_ERR_ARG;
  }

  port->write = write_cb;
  port->read = read_cb;
  port->user_ctx = user_ctx;
  return COMM_API_OK;
}

int32_t uart_comm_send(uart_comm_port_t *port,
                       const uint8_t *data,
                       uint16_t len,
                       uint32_t timeout_ms)
{
  int32_t ret;

  if ((port == 0) || (port->write == 0) || (data == 0) || (len == 0))
  {
    return COMM_API_ERR_ARG;
  }

  ret = port->write(data, len, timeout_ms, port->user_ctx);
  if (ret < 0)
  {
    return COMM_API_ERR_IO;
  }

  if ((uint16_t)ret != len)
  {
    return COMM_API_ERR_TIMEOUT;
  }

  return COMM_API_OK;
}

int32_t uart_comm_recv(uart_comm_port_t *port,
                       uint8_t *data,
                       uint16_t max_len,
                       uint16_t *rx_len,
                       uint32_t timeout_ms)
{
  int32_t ret;

  if ((port == 0) || (port->read == 0) || (data == 0) || (rx_len == 0) || (max_len == 0))
  {
    return COMM_API_ERR_ARG;
  }

  ret = port->read(data, max_len, timeout_ms, port->user_ctx);
  if (ret < 0)
  {
    *rx_len = 0;
    return COMM_API_ERR_IO;
  }

  *rx_len = (uint16_t)ret;
  return COMM_API_OK;
}
