#include "board.h"
#include "bsp_uart.h"
#include "bsp_odom.h"

int main(void)
{
    const bsp_odom_data_t *odom;

    board_init();
    uart1_init(921600U);
    delay_ms(1500U);

    odom = BSP_Odom_GetData();
    (void)BSP_Odom_Config(BSP_ODOM_CMD_COMM_ENABLE, 1U);
    delay_ms(50U);
    (void)BSP_Odom_Config(BSP_ODOM_CMD_SEND_TIME, 10U);
    delay_ms(50U);
    (void)BSP_Odom_Config(BSP_ODOM_CMD_GET_STATUS, 0U);

    while (1)
    {
        /* 串口空闲中断会自动更新 odom 指向的结构体。 */
        if (odom->valid_frame_count != 0U)
        {
            volatile float x_mm = odom->global_x_mm;
            volatile float y_mm = odom->global_y_mm;
            volatile float yaw_deg = odom->yaw_deg;
            (void)x_mm;
            (void)y_mm;
            (void)yaw_deg;
        }
    }
}







