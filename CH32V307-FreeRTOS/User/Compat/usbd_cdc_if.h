#ifndef USBD_CDC_IF_H
#define USBD_CDC_IF_H
#include <stdint.h>
static inline uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t len)
{
  (void)data;
  (void)len;
  return 0U;
}
#endif
