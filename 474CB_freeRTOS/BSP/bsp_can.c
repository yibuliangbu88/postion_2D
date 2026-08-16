#include "bsp_can.h"
#include "can.h"

volatile bsp_can_diag_t can1Diag = {0};
volatile bsp_can_diag_t can2Diag = {0};

static volatile bsp_can_diag_t *BSP_CAN_GetDiag(CAN_HandleTypeDef *hcan)
{
  if (hcan == NULL)
  {
    return NULL;
  }

  if (hcan->Instance == CAN2)
  {
    return &can2Diag;
  }

  return &can1Diag;
}

static uint32_t BSP_CAN_GetFilterBank(CAN_HandleTypeDef *hcan)
{
  if ((hcan != NULL) && (hcan->Instance == CAN2))
  {
    return 14U;
  }

  return 0U;
}

static void BSP_CAN_Snapshot(CAN_HandleTypeDef *hcan)
{
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);
  FDCAN_ProtocolStatusTypeDef protocol_status;

  if ((diag == NULL) || (hcan == NULL))
  {
    return;
  }

  diag->last_state = (uint32_t)HAL_CAN_GetState(hcan);
  diag->last_error = HAL_CAN_GetError(hcan);
  if (HAL_FDCAN_GetProtocolStatus(hcan, &protocol_status) == HAL_OK)
  {
    diag->last_esr = protocol_status.LastErrorCode;
    diag->last_msr = protocol_status.Activity;
    diag->last_tsr = protocol_status.BusOff;
  }
  else
  {
    diag->last_esr = 0U;
    diag->last_msr = 0U;
    diag->last_tsr = 0U;
  }
}

static void can_filter_init_common(CAN_HandleTypeDef *hcan, uint32_t filter_bank)
{
  CAN_FilterTypeDef can_filter = {0};
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);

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
  if (diag != NULL)
  {
    diag->start_count++;
  }
  (void)HAL_CAN_ActivateNotification(hcan,
                                     CAN_IT_RX_FIFO0_MSG_PENDING |
                                     CAN_IT_ERROR_WARNING |
                                     CAN_IT_ERROR_PASSIVE |
                                     CAN_IT_BUSOFF |
                                     CAN_IT_LAST_ERROR_CODE |
                                     CAN_IT_ERROR);
  if (diag != NULL)
  {
    diag->notify_count++;
  }
  BSP_CAN_Snapshot(hcan);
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

void BSP_CAN_OnIrq(CAN_HandleTypeDef *hcan)
{
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);

  if (diag == NULL)
  {
    return;
  }

  diag->irq_count++;
  BSP_CAN_Snapshot(hcan);
}

void BSP_CAN_OnRxCallback(CAN_HandleTypeDef *hcan)
{
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);

  if (diag == NULL)
  {
    return;
  }

  diag->fifo0_callback_count++;
  BSP_CAN_Snapshot(hcan);
}

void BSP_CAN_OnRxFrame(CAN_HandleTypeDef *hcan, const CAN_RxHeaderTypeDef *header)
{
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);

  if ((diag == NULL) || (header == NULL))
  {
    return;
  }

  diag->rx_msg_count++;
  diag->last_std_id = header->Identifier;
  diag->last_dlc = header->DataLength;
  diag->last_rx_tick = HAL_GetTick();
  BSP_CAN_Snapshot(hcan);
}

void BSP_CAN_Service(CAN_HandleTypeDef *hcan)
{
  uint32_t error_code;
  uint32_t state_code;
  uint32_t esr_value;
  volatile bsp_can_diag_t *diag = BSP_CAN_GetDiag(hcan);

  if ((hcan == NULL) || (diag == NULL))
  {
    return;
  }

  BSP_CAN_Snapshot(hcan);
  error_code = diag->last_error;
  state_code = diag->last_state;
  esr_value = diag->last_esr;

  if ((state_code == (uint32_t)HAL_CAN_STATE_LISTENING) &&
      ((error_code & HAL_CAN_ERROR_BOF) == 0U) &&
      ((esr_value & CAN_ESR_BOFF) == 0U))
  {
    return;
  }

  (void)HAL_CAN_Stop(hcan);
  hcan->ErrorCode = HAL_CAN_ERROR_NONE;
  can_filter_init_common(hcan, BSP_CAN_GetFilterBank(hcan));

  diag->recover_count++;
  diag->last_recover_tick = HAL_GetTick();
  BSP_CAN_Snapshot(hcan);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
  BSP_CAN_Service(hcan);
}
