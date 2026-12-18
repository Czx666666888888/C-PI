/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define GM6020_CAN_TX_TIMEOUT_MS (2U) /* 6020发送邮箱等待上限，ms */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "bsp_can.h"
#include "stm32f4xx_hal_can.h"


volatile moto_info_t motor_yaw_info;
volatile uint16_t can_cnt;
volatile uint16_t g_6020_tx_drop_count = 0;  /* set_GM6020_motor_voltage 超时丢弃计数(诊断: 0x1FF 命令是否因 mailbox 满被丢) */
static volatile uint32_t feedback_tick, feedback_epoch;
static volatile uint8_t feedback_seen;
#ifndef READ_CAN_TX_STATUS
#define READ_CAN_TX_STATUS(h) ((h)->Instance->TSR)
#endif
volatile gm_tx_stats_t g_gm_tx;
static uint32_t gm_pending;

/* Sample completed nonzero GM requests before ANY sender reuses a mailbox.
 * TX interrupts are disabled. RX callbacks never consume these TSR flags. */
int can1_try_send(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header,
                  uint8_t data[8], uint32_t *mailbox)
{
  uint32_t mask=__get_PRIMASK(), i;
  int accepted;
  __disable_irq();
  if (gm_pending) {
    uint32_t tsr=READ_CAN_TX_STATUS(hcan);
    for (i=0;i<3U;i++) {
      uint32_t bit=1U<<i, status=tsr>>(8U*i);
      if (!(gm_pending&bit) || !(tsr&(CAN_TSR_TME0<<i))) continue;
      gm_pending &= ~bit;
      if (!(status&CAN_TSR_RQCP0)) ++g_gm_tx.unknown;
      else if (status&CAN_TSR_TXOK0) ++g_gm_tx.ok;
      else if (status&CAN_TSR_ALST0) ++g_gm_tx.arbitration;
      else if (status&CAN_TSR_TERR0) ++g_gm_tx.error;
      else ++g_gm_tx.unknown;
    }
  }
  if (header->IDE==CAN_ID_STD && header->StdId==0x1FFU && !gm6020_get_feedback(0,0))
    data[6]=data[7]=0;
  accepted=HAL_CAN_AddTxMessage(hcan,header,data,mailbox)==HAL_OK;
  if (accepted) {
    /* Completion between snapshot and HAL mailbox selection is ambiguous. */
    if (gm_pending & *mailbox) ++g_gm_tx.unknown;
    gm_pending &= ~*mailbox;
    if (header->IDE==CAN_ID_STD && header->StdId==0x1FFU && (data[6] || data[7]))
      gm_pending |= *mailbox;
  }
  __set_PRIMASK(mask);
  return accepted;
}

void gm6020_accept_feedback(CAN_HandleTypeDef *hcan, const CAN_RxHeaderTypeDef *header,
                            const uint8_t data[8])
{
  uint16_t angle;
  uint32_t now;
  if (hcan->Instance != CAN1 || header->IDE != CAN_ID_STD ||
      header->RTR != CAN_RTR_DATA || header->StdId != 0x208U || header->DLC != 8U) return;
  angle = (uint16_t)((data[0] << 8) | data[1]);
  if (angle > 8191U) return;
  now = HAL_GetTick();
  if (!feedback_seen || (uint32_t)(now-feedback_tick) >= GM6020_FEEDBACK_TIMEOUT_MS) ++feedback_epoch;
  motor_yaw_info.rotor_angle = angle;
  motor_yaw_info.rotor_speed = (int16_t)((data[2] << 8) | data[3]);
  motor_yaw_info.torque_current = (int16_t)((data[4] << 8) | data[5]);
  motor_yaw_info.temp = data[6];
  feedback_tick = now;
  feedback_seen = 1U;
}

uint8_t gm6020_get_feedback(moto_info_t *info, uint32_t *epoch)
{
  uint32_t mask = __get_PRIMASK();
  uint8_t valid;
  __disable_irq();
  if (info) *info = motor_yaw_info;
  if (epoch) *epoch = feedback_epoch;
  valid = (uint8_t)(feedback_seen && (uint32_t)(HAL_GetTick()-feedback_tick) < GM6020_FEEDBACK_TIMEOUT_MS);
  __set_PRIMASK(mask);
  return valid;
}
 
void can_filter_init(void)//筛选器配置
{
    CAN_FilterTypeDef can_filter_st = {0};
  uint16_t can_208 = (uint16_t)(0x208 << 5);
  can_filter_st.FilterActivation = ENABLE;
  can_filter_st.FilterMode = CAN_FILTERMODE_IDLIST;
  can_filter_st.FilterScale = CAN_FILTERSCALE_16BIT;
  can_filter_st.FilterIdHigh = can_208;
  can_filter_st.FilterIdLow = can_208;
  can_filter_st.FilterMaskIdHigh = can_208;
  can_filter_st.FilterMaskIdLow = can_208;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t             rx_data[8];

  if (hcan->Instance != CAN1) return;

  /* 排空 FIFO0，避免消息堆积 */
  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
      break;

    can_cnt++;
    gm6020_accept_feedback(hcan, &rx_header, rx_data);
  }
}

void set_GM6020_motor_voltage(CAN_HandleTypeDef* hcan,int16_t v1)
{
  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t             tx_data[8] = {0};
  uint32_t            tx_mailbox = 0;
  uint32_t            start_tick = HAL_GetTick();

  if (!gm6020_get_feedback(0, 0)) v1 = 0;
  if (v1 > GM6020_VOLTAGE_LIMIT) v1 = GM6020_VOLTAGE_LIMIT;
  if (v1 < -GM6020_VOLTAGE_LIMIT) v1 = -GM6020_VOLTAGE_LIMIT;
    
  tx_header.StdId = 0x1FF;
  tx_header.IDE   = CAN_ID_STD;
  tx_header.RTR   = CAN_RTR_DATA;
  tx_header.DLC   = 8;//数据长度为8字节
 
  tx_data[6] = (v1>>8)&0xFF;//高八位
  tx_data[7] =    (v1)&0xFF;//低八位

  while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
  {
    if ((HAL_GetTick() - start_tick) >= GM6020_CAN_TX_TIMEOUT_MS)
    {
      g_6020_tx_drop_count++;
      return;
    }
  }

  for (;;)
  {
    /* Recheck after mailbox waiting and before every retry. */
    if (!gm6020_get_feedback(0, 0)) v1 = 0;
    tx_data[6] = (uint8_t)((uint16_t)v1 >> 8);
    tx_data[7] = (uint8_t)v1;
    if (can1_try_send(hcan, &tx_header, tx_data, &tx_mailbox)) break;
    if ((HAL_GetTick() - start_tick) >= GM6020_CAN_TX_TIMEOUT_MS)
    {
      g_6020_tx_drop_count++;
      return;
    }
  }
}
