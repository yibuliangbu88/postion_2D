#include "ws2812.h"

#ifndef WS2812_NOP
#define WS2812_NOP()  __asm volatile("nop")
#endif

#ifndef WS2812_T0H_NOP
#define WS2812_T0H_NOP  5u
#endif

#ifndef WS2812_T0L_NOP
#define WS2812_T0L_NOP  18u
#endif

#ifndef WS2812_T1H_NOP
#define WS2812_T1H_NOP  16u
#endif

#ifndef WS2812_T1L_NOP
#define WS2812_T1L_NOP  7u
#endif

static void nop_delay(uint8_t count)
{
    while(count--)
    {
        WS2812_NOP();
    }
}

static void write_bit(WS2812_Handle *dev, uint8_t bit)
{
    if(bit)
    {
        dev->port.set_high();
        nop_delay(WS2812_T1H_NOP);
        dev->port.set_low();
        nop_delay(WS2812_T1L_NOP);
    }
    else
    {
        dev->port.set_high();
        nop_delay(WS2812_T0H_NOP);
        dev->port.set_low();
        nop_delay(WS2812_T0L_NOP);
    }
}

static void write_byte(WS2812_Handle *dev, uint8_t data)
{
    uint8_t mask;

    for(mask = 0x80u; mask != 0u; mask >>= 1)
    {
        write_bit(dev, (data & mask) ? 1u : 0u);
    }
}

void WS2812_Init(WS2812_Handle *dev, const WS2812_Port *port)
{
    if((dev == 0) || (port == 0))
    {
        return;
    }

    dev->port = *port;
    dev->port.set_low();
    dev->port.delay_us(80);
}

void WS2812_WriteRgb(WS2812_Handle *dev, uint8_t red, uint8_t green, uint8_t blue)
{
    if(dev == 0)
    {
        return;
    }

    dev->port.enter_critical();
    write_byte(dev, green);
    write_byte(dev, red);
    write_byte(dev, blue);
    dev->port.exit_critical();

    dev->port.set_low();
    dev->port.delay_us(80);
}
