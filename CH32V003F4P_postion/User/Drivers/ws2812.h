#ifndef WS2812_H
#define WS2812_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    void (*set_high)(void);
    void (*set_low)(void);
    void (*delay_us)(uint32_t us);
    void (*enter_critical)(void);
    void (*exit_critical)(void);
} WS2812_Port;

typedef struct
{
    WS2812_Port port;
} WS2812_Handle;

void WS2812_Init(WS2812_Handle *dev, const WS2812_Port *port);
void WS2812_WriteRgb(WS2812_Handle *dev, uint8_t red, uint8_t green, uint8_t blue);

#ifdef __cplusplus
}
#endif

#endif
