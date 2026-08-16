#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "fdcan.h"
/* CAN BSP ??? */
void can_filter_init(void);
void can2_filter_init(void);
typedef struct
{
  volatile uint32_t irq_count;
  volatile uint32_t fifo0_callback_count;
  volatile uint32_t rx_msg_count;
  volatile uint32_t start_count;
  volatile uint32_t notify_count;
  volatile uint32_t recover_count;
  volatile uint32_t last_error;
  volatile uint32_t last_state;
  volatile uint32_t last_esr;
  volatile uint32_t last_msr;
  volatile uint32_t last_tsr;
  volatile uint32_t last_std_id;
  volatile uint32_t last_dlc;
  volatile uint32_t last_rx_tick;
  volatile uint32_t last_recover_tick;
} bsp_can_diag_t;
extern volatile bsp_can_diag_t can1Diag;
extern volatile bsp_can_diag_t can2Diag;
void BSP_CAN_OnIrq(FDCAN_HandleTypeDef *hcan);
void BSP_CAN_OnRxCallback(FDCAN_HandleTypeDef *hcan);
void BSP_CAN_OnRxFrame(FDCAN_HandleTypeDef *hcan, const FDCAN_RxHeaderTypeDef *header);
void BSP_CAN_Service(FDCAN_HandleTypeDef *hcan);
#endif /* BSP_CAN_H */

