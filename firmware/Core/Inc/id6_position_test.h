#ifndef ID6_POSITION_TEST_H
#define ID6_POSITION_TEST_H
#include <stdint.h>
#include "robot_control_config.h"
typedef enum { ID6_WAIT, ID6_ENABLE, ID6_MOVE, ID6_HOLD, ID6_FAULT, ID5_GRIP, ID5_RETURN } id6_state_t;
typedef struct {
    id6_state_t state;
    float target_deg,position_deg,rpm,zero_deg,grip_rel_deg;
    uint32_t error,frames,commands,elapsed_ms;
    id6_state_t fault_stage;
    uint8_t fresh,pos_seen,vel_seen,tx_drop,zero_valid;
    uint8_t gm_ready,close_sent; /* PWM request only; SG90 has no position feedback. */
    uint8_t pos_payload[5],vel_payload[3];
} id6_debug_t;
/* Both KEY tests share a nonblocking FSM. Keep distinct debug symbols. */
#if CPI_ID5_POSITION_TEST
extern volatile id6_debug_t g_id5_test;
extern volatile uint32_t g_id5_stop;
#define g_axis_test g_id5_test
#define g_axis_stop g_id5_stop
#else
#define g_axis_test g_id6_test
#define g_axis_stop g_id6_stop
extern volatile id6_debug_t g_id6_test;
extern volatile uint32_t g_id6_stop;
#endif
void axis_test_init(void);
void axis_test_poll(uint8_t gm_status,uint8_t gm_ready);
void axis_format_oled(char rows[8][22]);
#if CPI_ID6_POSITION_TEST
#define id6_test_init axis_test_init
#define id6_test_poll() axis_test_poll(1U,1U)
#define id6_format_oled axis_format_oled
#endif
#endif
