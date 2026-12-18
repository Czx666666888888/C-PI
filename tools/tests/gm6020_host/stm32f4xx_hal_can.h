#pragma once
#include <stdint.h>
#define CAN1 ((void *)1)
#define CAN_TSR_TME0 (1U<<26)
#define CAN_TSR_RQCP0 1U
#define CAN_TSR_TXOK0 2U
#define CAN_TSR_ALST0 4U
#define CAN_TSR_TERR0 8U
#ifdef HOST_CAN_TX
uint32_t host_tx_status(void);
#define READ_CAN_TX_STATUS(h) ((void)(h),host_tx_status())
int host_abort(uint32_t box);
#define HAL_CAN_AbortTxRequest(h,b) host_abort(b)
#else
#define READ_CAN_TX_STATUS(h) ((void)(h),(7U<<26)|0x030303U)
#define HAL_CAN_AbortTxRequest(h,b) ((void)0)
#endif
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_RX_FIFO0 0U
#define CAN_RX_FIFO1 1U
#define CAN_FILTERMODE_IDLIST 1U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_16BIT 0U
#define CAN_FILTERSCALE_32BIT 1U
#define ENABLE 1U
#define HAL_OK 0
typedef struct { void *Instance; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {
 uint32_t FilterActivation,FilterMode,FilterScale,FilterIdHigh,FilterIdLow;
 uint32_t FilterMaskIdHigh,FilterMaskIdLow,FilterBank,FilterFIFOAssignment,SlaveStartFilterBank;
} CAN_FilterTypeDef;
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, CAN_FilterTypeDef *);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *, uint32_t);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *,uint32_t,CAN_RxHeaderTypeDef *,uint8_t *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *,CAN_TxHeaderTypeDef *,uint8_t *,uint32_t *);
