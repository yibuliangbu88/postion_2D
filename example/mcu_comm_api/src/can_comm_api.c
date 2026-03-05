#include "can_comm_api.h"

int32_t can_comm_init(can_comm_port_t *port,
                      can_comm_tx_fn tx_cb,
                      can_comm_rx_fn rx_cb,
                      void *user_ctx)
{
  if ((port == 0) || (tx_cb == 0) || (rx_cb == 0))
  {
    return COMM_API_ERR_ARG;
  }

  port->tx = tx_cb;
  port->rx = rx_cb;
  port->user_ctx = user_ctx;
  return COMM_API_OK;
}

int32_t can_comm_send(can_comm_port_t *port,
                      uint32_t std_id,
                      const uint8_t *data,
                      uint8_t dlc,
                      uint32_t timeout_ms)
{
  int32_t ret;

  if ((port == 0) || (port->tx == 0) || (data == 0) || (dlc == 0) || (dlc > 8))
  {
    return COMM_API_ERR_ARG;
  }

  ret = port->tx(std_id, data, dlc, timeout_ms, port->user_ctx);
  if (ret < 0)
  {
    return COMM_API_ERR_IO;
  }

  if ((uint8_t)ret != dlc)
  {
    return COMM_API_ERR_TIMEOUT;
  }

  return COMM_API_OK;
}

int32_t can_comm_recv(can_comm_port_t *port,
                      uint32_t expected_std_id,
                      uint8_t *data,
                      uint8_t *dlc,
                      uint32_t timeout_ms,
                      uint32_t *actual_std_id)
{
  int32_t ret;
  uint32_t rx_id = 0;
  uint8_t rx_dlc = 0;

  if ((port == 0) || (port->rx == 0) || (data == 0) || (dlc == 0))
  {
    return COMM_API_ERR_ARG;
  }

  ret = port->rx(&rx_id, data, &rx_dlc, timeout_ms, port->user_ctx);
  if (ret < 0)
  {
    *dlc = 0;
    return COMM_API_ERR_IO;
  }

  if ((rx_dlc == 0) || (rx_dlc > 8))
  {
    *dlc = 0;
    return COMM_API_ERR_IO;
  }

  if ((expected_std_id <= 0x7FFU) && (rx_id != expected_std_id))
  {
    *dlc = 0;
    return COMM_API_ERR_FILTER;
  }

  *dlc = rx_dlc;
  if (actual_std_id != 0)
  {
    *actual_std_id = rx_id;
  }

  return COMM_API_OK;
}
