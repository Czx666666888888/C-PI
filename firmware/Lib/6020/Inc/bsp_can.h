/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef __BSP_CAN_H_
#define __BSP_CAN_H_
 
#include "main.h"
#include "can.h"
#include "stm32f4xx.h"
 
typedef struct
{
    uint16_t can_id;//电机ID
    int16_t  set_voltage;//设定的电压值
    uint16_t rotor_angle;//机械角度
    int16_t  rotor_speed;//转速
    int16_t  torque_current;//扭矩电流
    uint8_t  temp;//温度
}moto_info_t;

extern volatile moto_info_t motor_yaw_info;
extern volatile uint16_t can_cnt;
extern volatile uint16_t g_6020_tx_drop_count;  /* 0x1FF 命令超时丢弃计数(诊断) */
typedef struct { uint32_t ok, arbitration, error, unknown; } gm_tx_stats_t;
extern volatile gm_tx_stats_t g_gm_tx;
/* Shared CAN1 mailbox submission. No waiting inside the critical section. */
int can1_try_send(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header,
                  uint8_t data[8], uint32_t *mailbox);

#define GM6020_VOLTAGE_LIMIT 25000
#define GM6020_FEEDBACK_TIMEOUT_MS 100U
/* Both CAN FIFOs use this validator. Only CAN1 standard DATA 0x208/DLC8,
 * encoder 0..8191, refreshes the feedback deadline. ISR context only. */
void gm6020_accept_feedback(CAN_HandleTypeDef *hcan, const CAN_RxHeaderTypeDef *header,
                            const uint8_t data[8]);
/* Atomic snapshot, optional outputs. False before first feedback or at >=100ms.
 * epoch changes after a gap even if fresh feedback returns before task polling. */
uint8_t gm6020_get_feedback(moto_info_t *info, uint32_t *epoch);
 
void can_filter_init(void);
void set_GM6020_motor_voltage(CAN_HandleTypeDef* hcan,int16_t v1);
 
#endif // __BSP_CAN_H_
