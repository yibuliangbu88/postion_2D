#ifndef USB_COMM_API_H
#define USB_COMM_API_H

#include <stdint.h>
#include "comm_api_common.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t (*usb_comm_write_fn)(const uint8_t *data,
                                     uint16_t len,
                                     uint32_t timeout_ms,
                                     void *user_ctx);

typedef int32_t (*usb_comm_read_fn)(uint8_t *data,
                                    uint16_t max_len,
                                    uint32_t timeout_ms,
                                    void *user_ctx);

typedef struct
{
  usb_comm_write_fn write;
  usb_comm_read_fn read;
  void *user_ctx;
} usb_comm_port_t;

int32_t usb_comm_init(usb_comm_port_t *port,
                      usb_comm_write_fn write_cb,
                      usb_comm_read_fn read_cb,
                      void *user_ctx);

int32_t usb_comm_send(usb_comm_port_t *port,
                      const uint8_t *data,
                      uint16_t len,
                      uint32_t timeout_ms);

int32_t usb_comm_recv(usb_comm_port_t *port,
                      uint8_t *data,
                      uint16_t max_len,
                      uint16_t *rx_len,
                      uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  /* USB_COMM_API_H */
