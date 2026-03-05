#ifndef BSP_CAN_H
#define BSP_CAN_H

/* Initialize CAN1 filter + start + RX0 notification.
 * 初始化 CAN1 滤波器并启动，开启 RX0 中断通知。 */
void can_filter_init(void);

/* Initialize CAN2 filter + start + RX0 notification.
 * 初始化 CAN2 滤波器并启动，开启 RX0 中断通知。 */
void can2_filter_init(void);

#endif
