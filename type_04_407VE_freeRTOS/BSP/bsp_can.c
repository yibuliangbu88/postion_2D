#include "bsp_can.h"
#include "can.h"

static void can_filter_init_common(CAN_HandleTypeDef *hcan, uint32_t filter_bank)
{
  CAN_FilterTypeDef can_filter = {0};

  can_filter.FilterBank = filter_bank;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = 0x0000;
  can_filter.FilterIdLow = 0x0000;
  can_filter.FilterMaskIdHigh = 0x0000;
  can_filter.FilterMaskIdLow = 0x0000;
  can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_filter.FilterActivation = ENABLE;
  can_filter.SlaveStartFilterBank = 14;

  (void)HAL_CAN_ConfigFilter(hcan, &can_filter);
  (void)HAL_CAN_Start(hcan);
  (void)HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void can_filter_init(void)
{
  /* CAN1 uses lower filter banks (0~13) when split bank is 14. */
  can_filter_init_common(&hcan1, 0U);
}

void can2_filter_init(void)
{
  /* CAN2 uses upper filter banks (14~27) when split bank is 14. */
  can_filter_init_common(&hcan2, 14U);
}

