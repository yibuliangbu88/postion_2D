#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "app_platform.h"

typedef struct
{
  uint32_t rx_count;
  uint32_t tx_count;
  uint32_t err_count;
} bsp_can_diag_t;

void BSP_CAN_Init(void);
void BSP_CAN_OnIrq(void *hcan);
void BSP_CAN_OnRxCallback(void *hcan);
void BSP_CAN_OnRxFrame(void *hcan, const app_can_rx_header_t *header);
void BSP_CAN_Service(void *hcan);

#endif
