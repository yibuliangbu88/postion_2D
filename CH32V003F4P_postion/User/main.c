/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : PMW3901 + VL53L1X displacement output in JustFloat format.
 *******************************************************************************/

#include "debug.h"
#include "Bsp/bsp_port.h"
#include "Drivers/pmw3901.h"
#include "Drivers/vl53l1x.h"
#include "Drivers/ws2812.h"

PMW3901_Handle g_pmw3901;
VL53L1X_Handle g_vl53l1x;
WS2812_Handle g_ws2812;
PMW3901_Motion g_pmw_motion;

#define APP_LOOP_PERIOD_US          1000u
#define APP_PMW_SAMPLE_DIV          1u
#define APP_TOF_POLL_DIV            2u
#define APP_UART_REPORT_DIV         10u

#define APP_TOF_LPF_ALPHA           0.15f
#define APP_TOF_MIN_MM              30u
#define APP_TOF_MAX_MM              2000u

/*
 * PMW3901 optical-flow scale.
 * Approx model: displacement_m = pixel_delta * height_m * rad_per_pixel.
 * 0.006136 ~= 42 degree FOV / 120 pixels. Calibrate this value on the real
 * installation for best accuracy.
 */
#define APP_FLOW_RAD_PER_PIXEL      0.006136f
#define APP_FLOW_DEADBAND_PIXEL     1
#define APP_FLOW_SPIKE_LIMIT_PIXEL  200

#define APP_PMW_REG_DUMP_ENABLE     0u

typedef union
{
    float f;
    uint8_t b[4];
} FloatBytes;

typedef struct
{
    uint16_t tick_1khz;
    uint8_t pmw_ok;
    uint8_t tof_ok;
    uint8_t tof_ready;
    uint16_t distance_mm;
    float filtered_tof_mm;
    float position_x_m;
    float position_y_m;
    int16_t last_dx_pixel;
    int16_t last_dy_pixel;
    uint32_t loop_count;
    uint32_t pmw_sample_count;
    uint32_t pmw_motion_count;
    uint32_t tof_poll_count;
    uint32_t tof_ready_count;
    uint32_t tof_distance_count;
    uint32_t uart_report_count;
    int last_pmw_ret;
    int last_tof_ready_ret;
    int last_tof_distance_ret;
} AppRuntime;

AppRuntime g_app;

static int16_t abs_i16(int16_t value)
{
    return (value < 0) ? (int16_t)(-value) : value;
}

static int16_t filter_flow_delta(int16_t delta)
{
    if(abs_i16(delta) <= APP_FLOW_DEADBAND_PIXEL)
    {
        return 0;
    }

    if(delta > APP_FLOW_SPIKE_LIMIT_PIXEL)
    {
        return APP_FLOW_SPIKE_LIMIT_PIXEL;
    }

    if(delta < -APP_FLOW_SPIKE_LIMIT_PIXEL)
    {
        return -APP_FLOW_SPIKE_LIMIT_PIXEL;
    }

    return delta;
}

static void send_justfloat_xy(float x_m, float y_m)
{
    uint8_t frame[12];
    FloatBytes x;
    FloatBytes y;

    x.f = x_m;
    y.f = y_m;

    frame[0] = x.b[0];
    frame[1] = x.b[1];
    frame[2] = x.b[2];
    frame[3] = x.b[3];
    frame[4] = y.b[0];
    frame[5] = y.b[1];
    frame[6] = y.b[2];
    frame[7] = y.b[3];
    frame[8] = 0x00;
    frame[9] = 0x00;
    frame[10] = 0x80;
    frame[11] = 0x7F;

    Bsp_UART1_SendBytes(frame, sizeof(frame));
}

#if APP_PMW_REG_DUMP_ENABLE
static void uart_send_hex4(uint8_t value)
{
    value &= 0x0Fu;
    Bsp_UART1_SendByte((uint8_t)((value < 10u) ? ('0' + value) : ('A' + value - 10u)));
}

static void uart_send_hex8(uint8_t value)
{
    uart_send_hex4((uint8_t)(value >> 4));
    uart_send_hex4(value);
}

static void uart_send_crlf(void)
{
    Bsp_UART1_SendByte('\r');
    Bsp_UART1_SendByte('\n');
}
#endif

static void pmw3901_dump_registers(void)
{
#if APP_PMW_REG_DUMP_ENABLE
    Bsp_UART1_SendString("\r\nPMW3901_REG_DUMP_BEGIN\r\n");
    PMW3901_SelectBank(&g_pmw3901, 0x00u);
    Bsp_UART1_SendString("00 Product_ID           "); uart_send_hex8(g_pmw_motion.reg.product_id); uart_send_crlf();
    Bsp_UART1_SendString("01 Revision_ID          "); uart_send_hex8(g_pmw_motion.reg.revision_id); uart_send_crlf();
    Bsp_UART1_SendString("02 Motion               "); uart_send_hex8(g_pmw_motion.reg.motion); uart_send_crlf();
    Bsp_UART1_SendString("03 Delta_X_L            "); uart_send_hex8(g_pmw_motion.reg.delta_x_l); uart_send_crlf();
    Bsp_UART1_SendString("04 Delta_X_H            "); uart_send_hex8(g_pmw_motion.reg.delta_x_h); uart_send_crlf();
    Bsp_UART1_SendString("05 Delta_Y_L            "); uart_send_hex8(g_pmw_motion.reg.delta_y_l); uart_send_crlf();
    Bsp_UART1_SendString("06 Delta_Y_H            "); uart_send_hex8(g_pmw_motion.reg.delta_y_h); uart_send_crlf();
    Bsp_UART1_SendString("07 Squal                "); uart_send_hex8(g_pmw_motion.reg.squal); uart_send_crlf();
    Bsp_UART1_SendString("08 RawData_Sum          "); uart_send_hex8(g_pmw_motion.reg.raw_data_sum); uart_send_crlf();
    Bsp_UART1_SendString("09 Maximum_RawData      "); uart_send_hex8(g_pmw_motion.reg.maximum_raw_data); uart_send_crlf();
    Bsp_UART1_SendString("0A Minimum_RawData      "); uart_send_hex8(g_pmw_motion.reg.minimum_raw_data); uart_send_crlf();
    Bsp_UART1_SendString("0B Shutter_Lower        "); uart_send_hex8(g_pmw_motion.reg.shutter_lower); uart_send_crlf();
    Bsp_UART1_SendString("0C Shutter_Upper        "); uart_send_hex8(g_pmw_motion.reg.shutter_upper); uart_send_crlf();
    Bsp_UART1_SendString("15 Observation          "); uart_send_hex8(g_pmw_motion.reg.observation); uart_send_crlf();
    Bsp_UART1_SendString("58 RawData_Grab         "); uart_send_hex8(g_pmw_motion.reg.raw_data_grab); uart_send_crlf();
    Bsp_UART1_SendString("59 RawData_Grab_Status  "); uart_send_hex8(g_pmw_motion.reg.raw_data_grab_status); uart_send_crlf();
    Bsp_UART1_SendString("5F Inverse_Product_ID   "); uart_send_hex8(g_pmw_motion.reg.inverse_product_id); uart_send_crlf();
    Bsp_UART1_SendString("PMW3901_REG_DUMP_END\r\n");
#endif
}

static void drivers_bind(void)
{
    PMW3901_Port pmw_port;
    VL53L1X_Port tof_port;
    WS2812_Port led_port;

    pmw_port.spi_transfer = Bsp_SPI1_Transfer;
    pmw_port.cs_low = Bsp_PMW3901_CS_Low;
    pmw_port.cs_high = Bsp_PMW3901_CS_High;
    pmw_port.delay_us = Bsp_DelayUs;
    pmw_port.delay_ms = Bsp_DelayMs;
    PMW3901_InitHandle(&g_pmw3901, &pmw_port);

    tof_port.write_reg16 = Bsp_I2C_WriteReg16;
    tof_port.read_reg16 = Bsp_I2C_ReadReg16;
    tof_port.delay_ms = Bsp_DelayMs;
    VL53L1X_InitHandle(&g_vl53l1x, &tof_port, VL53L1X_DEFAULT_ADDR_7B);

    led_port.set_high = Bsp_WS2812_SetHigh;
    led_port.set_low = Bsp_WS2812_SetLow;
    led_port.delay_us = Bsp_DelayUs;
    led_port.enter_critical = Bsp_EnterCritical;
    led_port.exit_critical = Bsp_ExitCritical;
    WS2812_Init(&g_ws2812, &led_port);
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();

    Bsp_Init();
    drivers_bind();

    WS2812_WriteRgb(&g_ws2812, 0, 0, 16);

    g_app.pmw_ok = (PMW3901_Init(&g_pmw3901) == 0) ? 1u : 0u;
    pmw3901_dump_registers();

    g_app.tof_ok = (VL53L1X_Init(&g_vl53l1x) == 0) ? 1u : 0u;
    g_vl53l1x.debug.ok = g_app.tof_ok;
    if(g_app.tof_ok)
    {
        (void)VL53L1X_StartRanging(&g_vl53l1x);
    }

    if(g_app.pmw_ok && g_app.tof_ok)
    {
        WS2812_WriteRgb(&g_ws2812, 0, 16, 0);
    }
    else
    {
        WS2812_WriteRgb(&g_ws2812, 16, 0, 0);
    }

    while(1)
    {
        g_app.loop_count++;

        if((g_app.tick_1khz % APP_TOF_POLL_DIV) == 0u)
        {
            if(g_app.tof_ok)
            {
                g_app.tof_poll_count++;
                g_app.last_tof_ready_ret = VL53L1X_DataReady(&g_vl53l1x, &g_app.tof_ready);
                if((g_app.last_tof_ready_ret == 0) && g_app.tof_ready)
                {
                    g_app.tof_ready_count++;
                    g_app.last_tof_distance_ret = VL53L1X_GetDistanceMm(&g_vl53l1x, &g_app.distance_mm);
                    if(g_app.last_tof_distance_ret == 0)
                    {
                        if((g_app.distance_mm >= APP_TOF_MIN_MM) && (g_app.distance_mm <= APP_TOF_MAX_MM))
                        {
                            if(g_app.filtered_tof_mm <= 1.0f)
                            {
                                g_app.filtered_tof_mm = (float)g_app.distance_mm;
                            }
                            else
                            {
                                g_app.filtered_tof_mm += APP_TOF_LPF_ALPHA * ((float)g_app.distance_mm - g_app.filtered_tof_mm);
                            }
                            g_app.tof_distance_count++;
                            g_vl53l1x.debug.filtered_distance_mm = g_app.filtered_tof_mm;
                        }
                    }
                    (void)VL53L1X_ClearInterrupt(&g_vl53l1x);
                }
            }
        }

        if((g_app.tick_1khz % APP_PMW_SAMPLE_DIV) == 0u)
        {
            if(g_app.pmw_ok)
            {
                g_app.pmw_sample_count++;
                g_app.last_pmw_ret = PMW3901_ReadMotion(&g_pmw3901, &g_pmw_motion);
                if(g_app.last_pmw_ret == 0)
                {
                    if((g_pmw_motion.motion & 0x80u) != 0u)
                    {
                        int16_t dx_pixel = filter_flow_delta(g_pmw_motion.delta_x);
                        int16_t dy_pixel = filter_flow_delta(g_pmw_motion.delta_y);
                        float height_m = g_app.filtered_tof_mm * 0.001f;

                        g_app.last_dx_pixel = dx_pixel;
                        g_app.last_dy_pixel = dy_pixel;
                        g_app.position_x_m += (float)dx_pixel * height_m * APP_FLOW_RAD_PER_PIXEL;
                        g_app.position_y_m += (float)dy_pixel * height_m * APP_FLOW_RAD_PER_PIXEL;
                        g_app.pmw_motion_count++;
                    }
                }
                else
                {
                    g_app.pmw_ok = 0u;
                }
            }
        }

        if((g_app.tick_1khz % APP_UART_REPORT_DIV) == 0u)
        {
            send_justfloat_xy(g_app.position_x_m, g_app.position_y_m);
            g_app.uart_report_count++;
        }

        g_app.tick_1khz++;
        Bsp_DelayUs(APP_LOOP_PERIOD_US);
    }
}
