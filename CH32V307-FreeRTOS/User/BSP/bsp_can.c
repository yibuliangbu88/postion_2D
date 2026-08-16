#include "bsp_can.h"

void BSP_CAN_Init(void) {}
void BSP_CAN_OnIrq(void *hcan) { (void)hcan; }
void BSP_CAN_OnRxCallback(void *hcan) { (void)hcan; }
void BSP_CAN_OnRxFrame(void *hcan, const app_can_rx_header_t *header)
{
  (void)hcan;
  (void)header;
}
void BSP_CAN_Service(void *hcan) { (void)hcan; }
