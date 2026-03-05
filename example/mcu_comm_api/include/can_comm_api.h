#ifndef CAN_COMM_API_H
#define CAN_COMM_API_H

#include <stdint.h>
#include "comm_api_common.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t (*can_comm_tx_fn)(uint32_t std_id,
                                  const uint8_t *data,
                                  uint8_t dlc,
                                  uint32_t timeout_ms,
                                  void *user_ctx);

typedef int32_t (*can_comm_rx_fn)(uint32_t *std_id,
                                  uint8_t *data,
                                  uint8_t *dlc,
                                  uint32_t timeout_ms,
                                  void *user_ctx);

typedef struct
{
  can_comm_tx_fn tx;
  can_comm_rx_fn rx;
  void *user_ctx;
} can_comm_port_t;

int32_t can_comm_init(can_comm_port_t *port,
                      can_comm_tx_fn tx_cb,
                      can_comm_rx_fn rx_cb,
                      void *user_ctx);

int32_t can_comm_send(can_comm_port_t *port,
                      uint32_t std_id,
                      const uint8_t *data,
                      uint8_t dlc,
                      uint32_t timeout_ms);

int32_t can_comm_recv(can_comm_port_t *port,
                      uint32_t expected_std_id,
                      uint8_t *data,
                      uint8_t *dlc,
                      uint32_t timeout_ms,
                      uint32_t *actual_std_id);

#ifdef __cplusplus
}
#endif

#endif  /* CAN_COMM_API_H */
