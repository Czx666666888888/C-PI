#ifndef VISUAL_XY_TEST_H
#define VISUAL_XY_TEST_H
#include <stdint.h>
typedef enum {
    VISUAL_XY_OFF=0, VISUAL_XY_WAIT_LINK, VISUAL_XY_WAIT_HOLD, VISUAL_XY_RUNNING,
    VISUAL_XY_REACHED, VISUAL_XY_STOPPED, VISUAL_XY_TIMEOUT, VISUAL_XY_FAULT
} visual_xy_state_t;
typedef enum {
    VISUAL_XY_PI_OK=0, VISUAL_XY_PI_REJECTED, VISUAL_XY_PI_ACK_TIMEOUT, VISUAL_XY_PI_COMM_LOST
} visual_xy_pi_fault_t;
typedef enum {
    XY_TRACK_OK=0, XY_VISION_TIMEOUT, XY_TARGET_LOST, XY_COLOR_CHANGED, XY_TASK_CHANGED
} visual_xy_loss_t;
typedef struct {
    uint32_t loss_ms;
    uint8_t loss, recovery_frames;
    uint32_t state, reason, service_tick, elapsed_ms, x_request, y_request;
    int16_t dx, dy;
    uint32_t wait_flags; /* PI HB=1, task ACK=2, target=4, chassis=8, OPS=16, GM=32, Y task=64. */
    uint8_t pi_fault, pi_state, pi_ack_status, pi_requested_task;
    uint16_t pi_request_seq; /* First Pi failure snapshot; reset only by init. */
    uint8_t hold_fault; /* Task06 startup hold fault, latched until reset. */
    uint8_t aligned; /* KEY XY: settled, still monitoring the active request. */
    uint32_t runtime_request; /* repeatable API identity; 0 for original boot test */
} visual_xy_debug_t;
extern volatile visual_xy_debug_t g_visual_xy;
extern volatile uint32_t g_visual_xy_stop; /* Write 1 once; no automatic restart. */
/* Original StartTask04 ONLY: one combined test after KEY, no full OPS route. */
void visual_xy_test_init(uint32_t now);
/* Repeatable runtime core; Task04 only. Runtime requests still finish on arrival.
 * Caller first selects/locks a BLOCK or RING target and obtains the matching TASK_ACK.
 * Return monotonic request ID; 0 if previous operation is active. */
uint32_t visual_xy_runtime_start(uint32_t now);
uint32_t visual_xy_runtime_start_yaw(uint32_t now,float ops_yaw_deg);
void visual_xy_runtime_cancel(void);
/* OLED owner: override lower four rows on a latched Pi failure. */
uint8_t visual_xy_test_format_pi_fault(char rows[4][22]);
void visual_xy_test_poll(uint32_t now, uint8_t chassis_ready);
/* Output gate: never create a second chassis or actuator writer. */
uint8_t visual_xy_test_drive_permitted(uint32_t now);
uint8_t visual_xy_test_y_permitted(uint32_t now);
#endif
