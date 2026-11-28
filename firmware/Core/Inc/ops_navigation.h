#ifndef OPS_NAVIGATION_H
#define OPS_NAVIGATION_H
#include <stdint.h>

typedef enum {
    OPS_NAV_WAIT_POSE = 0, OPS_NAV_IDLE, OPS_NAV_RUNNING, OPS_NAV_REACHED,
    OPS_NAV_STOPPED, OPS_NAV_LINK_LOST, OPS_NAV_RX_FAULT,
    OPS_NAV_POSE_JUMP, OPS_NAV_GOAL_TIMEOUT, OPS_NAV_BAD_COMMAND, OPS_NAV_ARMING
} ops_nav_state_t;

typedef struct {
    float x_m, y_m, yaw_rad, yaw_deg;
    uint32_t rx_tick, age_ms, frames;
    uint8_t valid;
} ops_nav_pose_t;

/* Debugger mailbox: fill fields FIRST; increment request_id LAST.
 * command=1: immediate absolute goal; command=2: stop.
 * command=3: debugger/resume goal, wait <=2 s for 200 ms fresh pose stream.
 * command=4: immediate relative body move; command=5: debugger relative move.
 * Relative commands use forward_m/left_m/delta_yaw_deg, captured ONCE at start.
 * No automatic boot motion; only a NEW request_id authorizes a goal.
 * Axes at software origin: +Y forward, +X left; yaw CCW positive.
 * Goal yaw is relative to OPS9 software origin, degrees. */
typedef struct {
    float x_m, y_m, yaw_deg, max_speed_mps, max_wz_radps;
    uint32_t timeout_ms, command, request_id;
    float forward_m, left_m, delta_yaw_deg;
} ops_nav_command_t;

typedef struct {
    uint32_t state, ack_id, frame_errors, rx_errors, rejected_jumps;
    float error_x_m, error_y_m, error_yaw_deg;
    float vx_forward_mps, vy_left_mps, wz_ccw_radps;
    float target_x_m, target_y_m, target_yaw_deg;
} ops_nav_debug_t;

extern volatile ops_nav_pose_t g_ops_pose;
extern volatile ops_nav_command_t g_ops_goal;
extern volatile ops_nav_debug_t g_ops_nav;

void ops_nav_rx_byte_isr(uint8_t byte, uint32_t tick);
void ops_nav_rx_error_isr(void);
uint8_t ops_nav_motion_permitted(uint32_t now);
/* C-board mission API: nonblocking; returns queued request_id, 0 if invalid/busy
 * or pose not valid. The existing UART_RX_Task alone accepts/drives the goal.
 * Distances are metres, +forward/+left; yaw delta is CCW degrees in [-180,180]. */
uint32_t ops_nav_move_relative(float forward_m, float left_m, float delta_yaw_deg);
uint32_t ops_nav_forward(float distance_m); /* e.g. ops_nav_forward(0.10f) */
/* Single owner: UART_RX_Task. Outputs zero on idle/fault, recovery needs NEW goal. */
void ops_nav_step(uint32_t now, uint8_t chassis_ready,
                  float *vx_forward, float *vy_left, float *wz_ccw);
#endif
