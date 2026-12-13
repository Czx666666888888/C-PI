#ifndef VISUAL_Y_ALIGN_H
#define VISUAL_Y_ALIGN_H
#include <stdint.h>
#include "stm32f4xx_hal.h"

typedef enum {
    VISUAL_Y_IDLE=0, VISUAL_Y_WAIT_HOLD, VISUAL_Y_ALIGNING, VISUAL_Y_REACHED,
    VISUAL_Y_STOPPED, VISUAL_Y_BUSY, VISUAL_Y_TARGET_LOST, VISUAL_Y_GIMBAL_LOST,
    VISUAL_Y_MOTOR_LOST, VISUAL_Y_TIMEOUT, VISUAL_Y_TRAVEL_LIMIT, VISUAL_Y_CAN_ERROR, VISUAL_Y_UNSTABLE, VISUAL_Y_STEP_TIMEOUT,
    VISUAL_Y_STEP_RANGE=15, VISUAL_Y_NO_PROGRESS /* Keep E115/E116 after retiring E114. */
} visual_y_state_t;
typedef struct {
    uint32_t request_id, command; /* 1=start, 2=stop; write request_id LAST. */
} visual_y_command_t;
typedef struct {
    uint32_t state, ack_id, elapsed_ms, position_errors;
    int16_t dy;
    float motor_rpm, motor_offset_deg, motor_total_deg;
    float feedback_rpm;
    uint32_t feedback_tick;
    uint8_t feedback_seen;
    uint8_t hold_owned, motor_feedback_valid, hold_ready, y_busy, zero_valid;
    float zero_deg, relative_deg;
    uint32_t service_tick;
    /* ID6 diagnostics for this attempt, frozen on exit from active control. */
    uint32_t polls, rx6, pos6, vel6, bad6, pos_age_ms, vel_age_ms;
    uint32_t vel_polls, raw35;
    uint32_t step_commands, position_replies;
    float step_deg; /* signed active KEY increment, zero when idle */
    uint8_t position_status;
    uint32_t enable_replies, velocity_replies;
    uint32_t flags_queries, flags_tick;
    uint8_t flags_seen, drive_flags;
    uint8_t enable_status, velocity_status; /* Last F3/F6 payload, not actual enable/speed. */
} visual_y_debug_t;
extern volatile visual_y_command_t g_visual_y_command;
extern volatile visual_y_debug_t g_visual_y;
/* Explicit once, after KEY/task init. Return queued ID; zero=disabled/busy.
 * Requires active Pi BLOCK/RING consensus. Never starts from a task switch alone. */
uint32_t visual_y_align_start(void);
uint32_t visual_y_align_start_continuous(void); /* Joint coordinator only. */
uint8_t visual_y_align_is_ready(void);
extern volatile uint8_t g_visual_y_motion_gate; /* Joint coordinator: 0 waits with 6020 hold. */
extern volatile uint8_t g_visual_y_supervised, g_visual_y_expected_color;
uint32_t visual_y_align_stop(void); /* Stop ID6; retain healthy 6020 hold at 210deg. */
extern volatile uint32_t g_visual_y_trigger, g_visual_y_request_id; /* 1=start, 2=stop, auto-cleared */
/* StartTask06 ONLY. No other task may call step/release or write motor6.
 * Return 1 while owning the 6020 hold (also after reach/visual abort).
 * First ownership tick returns zero voltage; caller retires its old PID owner.
 * Next tick arms 210deg. Explicit manual gimbal commands must release first. */
void visual_y_align_init(void);
/* Task06 only: hold 210deg while XY waits for Pi/OPS. 0=waiting feedback,
 * 1=healthy hold, 2=latched feedback fault, 3=arrival/correction timeout; never rearms after a gap. */
uint8_t visual_y_chassis_hold(int16_t *voltage);
uint8_t visual_y_align_prepare_hold(int16_t *voltage);
uint8_t visual_y_align_step(uint32_t now, uint8_t allow_start, int16_t *voltage);
void visual_y_align_release(void);
/* CAN1 FIFO1 hook; validates address, packet, length, sign and fixed 0x6B check.
 * 0x36 uses SIGN + u32 magnitude in 0.1deg, not a signed 4-byte integer. */
void visual_y_align_can_feedback(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                                 const uint8_t data[8]);
#endif
