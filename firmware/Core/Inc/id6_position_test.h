#ifndef ID6_POSITION_TEST_H
#define ID6_POSITION_TEST_H
#include <stdint.h>
typedef enum { ID6_WAIT, ID6_ENABLE, ID6_MOVE, ID6_HOLD, ID6_FAULT } id6_state_t;
typedef struct {
    id6_state_t state;
    float target_deg,position_deg,rpm,zero_deg;
    uint32_t error,frames,commands,elapsed_ms;
    id6_state_t fault_stage;
    uint8_t fresh,pos_seen,vel_seen,tx_drop,zero_valid;
    uint8_t pos_payload[5],vel_payload[3];
} id6_debug_t;
extern volatile id6_debug_t g_id6_test;
extern volatile uint32_t g_id6_stop;
void id6_test_init(void);
void id6_test_poll(void);
void id6_format_oled(char rows[8][22]);
#endif
