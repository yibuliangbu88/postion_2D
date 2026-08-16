#ifndef CAN_COMPAT_H
#define CAN_COMPAT_H

#include "fdcan.h"
#include "stm32g4xx_hal.h"

typedef FDCAN_HandleTypeDef CAN_HandleTypeDef;
typedef FDCAN_RxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef FDCAN_TxHeaderTypeDef CAN_TxHeaderTypeDef;

/* Small compatibility aliases for the legacy bxCAN call sites that are still
 * compiled during the migration. These cover the read-only header fields used
 * by the current upper-layer code path.
 */
#define StdId      Identifier
#define IDE        IdType
#define DLC        DataLength

/* Original F407 code uses two logical CAN handles.
 * The G474 migration currently exposes one physical FDCAN interface, so both
 * logical ports temporarily point to the same handle to keep the full stack
 * buildable until the final board-level split is ready.
 */
#define hcan1 hfdcan2
#define hcan2 hfdcan2

#define CAN1 FDCAN1
#define CAN2 FDCAN2

#define CAN_ID_STD FDCAN_STANDARD_ID
#define CAN_ID_EXT FDCAN_EXTENDED_ID

#define CAN_RTR_DATA   FDCAN_DATA_FRAME
#define CAN_RTR_REMOTE FDCAN_REMOTE_FRAME

#define CAN_RX_FIFO0 FDCAN_RX_FIFO0

#define CAN_IT_RX_FIFO0_MSG_PENDING FDCAN_IT_RX_FIFO0_NEW_MESSAGE
#define CAN_IT_ERROR_WARNING        0U
#define CAN_IT_ERROR_PASSIVE        0U
#define CAN_IT_BUSOFF               0U
#define CAN_IT_LAST_ERROR_CODE      0U
#define CAN_IT_ERROR                0U

#define HAL_CAN_STATE_LISTENING HAL_FDCAN_STATE_BUSY
#define HAL_CAN_ERROR_NONE      HAL_FDCAN_ERROR_NONE
#define HAL_CAN_ERROR_BOF       FDCAN_FLAG_BUS_OFF

typedef struct
{
  uint32_t FilterBank;
  uint32_t FilterMode;
  uint32_t FilterScale;
  uint32_t FilterIdHigh;
  uint32_t FilterIdLow;
  uint32_t FilterMaskIdHigh;
  uint32_t FilterMaskIdLow;
  uint32_t FilterFIFOAssignment;
  uint32_t FilterActivation;
  uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 0U
#define CAN_FILTER_FIFO0      0U
#define CAN_FILTER_ENABLE     1U
#define CAN_FILTER_DISABLE    0U

static inline uint32_t CAN_Compat_DlcToFdcan(uint32_t dlc)
{
  switch (dlc)
  {
    case 0U: return FDCAN_DLC_BYTES_0;
    case 1U: return FDCAN_DLC_BYTES_1;
    case 2U: return FDCAN_DLC_BYTES_2;
    case 3U: return FDCAN_DLC_BYTES_3;
    case 4U: return FDCAN_DLC_BYTES_4;
    case 5U: return FDCAN_DLC_BYTES_5;
    case 6U: return FDCAN_DLC_BYTES_6;
    case 7U: return FDCAN_DLC_BYTES_7;
    default: return FDCAN_DLC_BYTES_8;
  }
}

static inline uint32_t CAN_Compat_FdcanToDlc(uint32_t fdcan_dlc)
{
  switch (fdcan_dlc)
  {
    case FDCAN_DLC_BYTES_0: return 0U;
    case FDCAN_DLC_BYTES_1: return 1U;
    case FDCAN_DLC_BYTES_2: return 2U;
    case FDCAN_DLC_BYTES_3: return 3U;
    case FDCAN_DLC_BYTES_4: return 4U;
    case FDCAN_DLC_BYTES_5: return 5U;
    case FDCAN_DLC_BYTES_6: return 6U;
    case FDCAN_DLC_BYTES_7: return 7U;
    case FDCAN_DLC_BYTES_8: return 8U;
    default: return 8U;
  }
}

static inline HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *filter)
{
  FDCAN_FilterTypeDef fd_filter;

  if ((hcan == NULL) || (filter == NULL))
  {
    return HAL_ERROR;
  }

  fd_filter.IdType = FDCAN_STANDARD_ID;
  fd_filter.FilterIndex = 0U;
  fd_filter.FilterType = FDCAN_FILTER_MASK;
  fd_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  fd_filter.FilterID1 = 0x000U;
  fd_filter.FilterID2 = 0x7FFU;

  if (HAL_FDCAN_ConfigFilter(hcan, &fd_filter) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_FDCAN_ConfigGlobalFilter(hcan,
                                      FDCAN_ACCEPT_IN_RX_FIFO0,
                                      FDCAN_ACCEPT_IN_RX_FIFO0,
                                      FDCAN_REJECT_REMOTE,
                                      FDCAN_REJECT_REMOTE);
}

static inline HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan)
{
  return HAL_FDCAN_Start(hcan);
}

static inline HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan)
{
  return HAL_FDCAN_Stop(hcan);
}

static inline HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t active_it)
{
  return HAL_FDCAN_ActivateNotification(hcan, active_it, 0U);
}

static inline HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *hcan, uint32_t active_it)
{
  return HAL_FDCAN_DeactivateNotification(hcan, active_it);
}

static inline uint32_t HAL_CAN_GetState(CAN_HandleTypeDef *hcan)
{
  return (uint32_t)HAL_FDCAN_GetState(hcan);
}

static inline uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *hcan)
{
  return HAL_FDCAN_GetError(hcan);
}

static inline uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *hcan)
{
  return HAL_FDCAN_GetTxFifoFreeLevel(hcan);
}

static inline HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                                     CAN_TxHeaderTypeDef *header,
                                                     uint8_t *data,
                                                     uint32_t *mailbox)
{
  CAN_TxHeaderTypeDef tx_header;

  if ((hcan == NULL) || (header == NULL) || (data == NULL))
  {
    return HAL_ERROR;
  }

  tx_header.Identifier = header->Identifier;
  tx_header.IdType = header->IdType;
  tx_header.TxFrameType = header->TxFrameType;
  tx_header.DataLength = CAN_Compat_DlcToFdcan(header->DataLength);
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  (void)mailbox;
  return HAL_FDCAN_AddMessageToTxFifoQ(hcan, &tx_header, data);
}

static inline uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *hcan, uint32_t fifo)
{
  return HAL_FDCAN_GetRxFifoFillLevel(hcan, fifo);
}

static inline HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan,
                                                     uint32_t fifo,
                                                     CAN_RxHeaderTypeDef *header,
                                                     uint8_t *data)
{
  HAL_StatusTypeDef status;

  status = HAL_FDCAN_GetRxMessage(hcan, fifo, header, data);
  if (status == HAL_OK)
  {
    header->DataLength = CAN_Compat_FdcanToDlc(header->DataLength);
  }

  return status;
}

#ifndef CAN_ESR_BOFF
#define CAN_ESR_BOFF (1UL << 2)
#endif

#endif
