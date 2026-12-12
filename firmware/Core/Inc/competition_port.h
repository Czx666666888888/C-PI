#ifndef COMPETITION_PORT_H
#define COMPETITION_PORT_H
#include "competition.h"
#include "stm32f4xx_hal.h"
/* Only FIFO1 ISR publishes feedback; only Task06 executes arm commands. */
void competition_can_feedback(CAN_HandleTypeDef *can,const CAN_RxHeaderTypeDef *h,const uint8_t d[8]);
extern volatile uint32_t g_competition_stop;
typedef struct {
    uint32_t latched,tick,request_id,raw_error;
    uint32_t ops_state,ops_frame_errors,ops_rx_errors,pi_frame_errors,pi_rx_errors;
    uint32_t pi_generation,axis5_errors,axis6_errors;
    uint16_t pi_request_seq;
    uint8_t phase,batch,item,action,arm_stage,pi_state,pi_ack_status;
} competition_fault_t;
extern volatile competition_fault_t g_competition_fault;
#endif
