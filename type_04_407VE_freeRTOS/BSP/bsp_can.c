#include "bsp_can.h"
#include "can.h"

void can_filter_init(void)
{
	CAN_FilterTypeDef can_filter;
	
	can_filter.FilterBank = 0;                           // 滤波器组0
	can_filter.FilterMode = CAN_FILTERMODE_IDMASK;       // 掩码模式
	can_filter.FilterScale = CAN_FILTERSCALE_32BIT;      // 32位滤波器
	can_filter.FilterIdHigh = 0x0000;                    // 标准ID左移5位后高16位
	can_filter.FilterIdLow = 0x0000;                     // 标准ID低16位
	can_filter.FilterMaskIdHigh = 0x0000;                // 掩码高16位，全0表示接收所有
	can_filter.FilterMaskIdLow = 0x0000;                 // 掩码低16位，全0表示接收所有
	can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;  // 关联到FIFO0
	can_filter.FilterActivation = ENABLE;                // 使能滤波器
	can_filter.SlaveStartFilterBank = 14;                // 从CAN的滤波器起始组（单CAN时无意义）
	
	HAL_CAN_ConfigFilter(&hcan1, &can_filter);
	HAL_CAN_Start(&hcan1);
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}
