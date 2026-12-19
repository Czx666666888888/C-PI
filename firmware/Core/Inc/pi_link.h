/* 实际编译参数见下方宏定义；运行调用参数及默认值在对应.c文件顶部。 */
#ifndef PI_LINK_H
#define PI_LINK_H

/* 通信容量参数，修改须与Pi及帧容量同步。 */
#define PI_QR_TEXT_MAX 240U
#define PI_OBJECT_MAX 8U

#include <stdint.h>

typedef enum {
    CONTROL_MODE_AUTO = 0,
    CONTROL_MODE_MANUAL
} control_mode_t;

typedef struct {
    uint8_t color;
    uint8_t valid;
    uint8_t received;
    int16_t dx;
    int16_t dy;
    uint16_t age_ms;
    uint16_t seq;
    uint32_t last_rx_tick;
    uint8_t source_type; /* 2=legacy TARGET, 7=LOCALIZATION */
    uint8_t task;        /* 2=block, 3=ring; ring has color=0 (not a color ID) */
    uint32_t task_generation;
} pi_target_t;

typedef struct {
    uint8_t last_type;       /* 1=HB, 2=TARGET, 6=QR, 7=LOCALIZATION, 8=TASK_ACK */
    uint16_t last_seq;
    uint32_t frame_count;    /* structurally valid incoming protocol frames */
    uint32_t target_count;   /* valid TARGET frames */
} pi_rx_info_t;

typedef enum { PI_TASK_STOP=0, PI_TASK_QR=1, PI_TASK_BLOCK=2, PI_TASK_RING=3 } pi_task_code_t;
typedef enum {
    PI_TASK_IDLE=0, PI_TASK_QUEUED, PI_TASK_WAIT_ACK, PI_TASK_ACTIVE,
    PI_TASK_FAILED, PI_TASK_TIMEOUT, PI_TASK_DISCONNECTED
} pi_task_state_t;
typedef struct {
    uint8_t state, requested_task, active_task, active_known, ack_status;
    uint16_t request_seq;
    uint32_t mismatched_acks;
    uint32_t generation; /* changes for every submitted task, including same-task retry */
} pi_task_info_t;
typedef struct {
    uint8_t received, valid, saved, length;
    uint16_t age_ms, seq;
    uint32_t last_rx_tick;
    char text[PI_QR_TEXT_MAX+1U]; /* raw UTF-8 plus LOCAL terminator; length authoritative */
} pi_qr_result_t;
typedef struct { uint8_t color; int16_t dx, dy; } pi_block_t;
typedef struct { int16_t dx, dy; } pi_ring_t;
typedef struct {
    uint8_t received, valid, block_count, ring_count;
    uint16_t age_ms, seq;
    uint32_t last_rx_tick;
    pi_block_t blocks[PI_OBJECT_MAX];
    uint8_t ring_ids; /* optional two bits per ring, in wire order */
    pi_ring_t rings[PI_OBJECT_MAX]; /* sorted by image-centre distance, NOT target IDs */
} pi_localization_t;
extern volatile pi_task_info_t g_pi_task_info;
/* Live Watch: write 0/1/2/3 once; MAIN_Task consumes it and restores 0xFF.
 * request_accepted is queue acceptance only; TASK_ACK determines actual success. */
extern volatile uint8_t g_pi_task_request, g_pi_task_request_accepted;
void pi_link_enable_auto_qr(void); /* MAIN_Task boot setup, reconnect also starts QR */
uint8_t pi_link_request_task(pi_task_code_t task); /* task context, no USB waits */
/* MAIN_Task only: pressed=1 for PA0 low. Init after the boot KEY gate.
 * 30ms debounce; two completed short presses within 450ms switch once.
 * Hold >500ms, startup hold, offline and ACK-wait gestures are ignored.
 * Cycle QR -> BLOCK -> RING -> STOP -> QR. Return 1 if a request was queued. */
void pi_link_key_init(uint8_t pressed, uint32_t now);
uint8_t pi_link_key_poll(uint8_t pressed, uint32_t now);
void pi_link_disconnect_isr(void);
void pi_link_get_task_info(pi_task_info_t *info);
void pi_link_get_qr(pi_qr_result_t *result);
void pi_link_get_localization(pi_localization_t *result);
/* OLED owner only; 8 rows of 21 printable ASCII chars, plus terminators.
 * Long QR content pages; non-ASCII Unicode is displayed as escaped codepoints. */
void pi_link_format_oled(char rows[8][22], uint32_t now);

/* All distances use the sender's dx/dy units; configure in MAIN_Task before use.
 * No default pixel/mm assumption: an unconfigured filter never authorizes motion. */
typedef struct {
    uint16_t max_abs_dx;
    uint16_t max_abs_dy;
    uint16_t cluster_radius;
} pi_filter_config_t;

typedef struct {
    uint32_t sequence_rejects;
    uint32_t stale_rejects;
    uint32_t range_rejects;
    uint32_t consensus_rejects;
    uint32_t published;
    uint32_t ack_drops;
    uint8_t configured;
    uint8_t support; /* agreeing observations in the latest window, not probability */
} pi_filter_info_t;

extern volatile control_mode_t g_control_mode;
extern volatile uint8_t g_auto_red_grab_done;
extern volatile pi_target_t g_pi_target;
extern volatile pi_rx_info_t g_pi_rx_info;
extern volatile pi_target_t g_pi_control_target;
extern volatile pi_filter_info_t g_pi_filter_info;
extern volatile uint8_t g_pi_online;
/* 调试器可直接观察：错误帧、UART/缓冲错误和反馈发送失败次数。 */
extern volatile uint32_t g_pi_frame_errors;
extern volatile uint32_t g_pi_rx_errors;
extern volatile uint32_t g_pi_tx_errors;

void pi_link_rx_byte_isr(uint8_t byte);
void pi_link_rx_error_isr(void);
void pi_link_process(void); /* 仅 MAIN_Task 调用，反馈发送不在中断执行 */
void pi_link_get_target(pi_target_t *target);
void pi_link_get_rx_info(pi_rx_info_t *info);
/* Only MAIN_Task may configure/change filter parameters. Invalid config disables it. */
void pi_link_configure_filter(const pi_filter_config_t *config);
/* Managed tasks use the Pi primary block or the geometric middle of three
 * rings from 0x07. PI_SELECT_RAW and PI_SELECT_C_RING publish each accepted frame without
 * temporal consensus. Unknown/white blocks do not authorize motion.
 * A task switch, lost source, empty result or expired observation invalidates it. */
void pi_link_get_control_target(pi_target_t *target);
/* Newest RAW measurement for tracking and identity checks. Drive via control target only. */
void pi_link_get_raw_target(pi_target_t *target);
uint8_t pi_link_raw_lock_lost(void);
/* Stationary raw pickup only. Never publishes a target or reuses old coordinates. */
uint8_t pi_link_rearm_empty_raw(const pi_target_t *sample);
uint8_t pi_link_c_ring_locked(void);
#define PI_C_RING_EMPTY_MS 150U
uint8_t pi_link_c_ring_paused(void);
#define PI_STACK_EMPTY_MS 150U
uint8_t pi_link_stack_locked(void);
uint8_t pi_link_block_paused(void);
typedef struct {
    const char *reason,*last_loss;
    uint32_t tick,empty_at;
    uint8_t empty;
    int16_t dx,dy; /* selected centre relative to gripper */
    uint8_t slot,count,has_point,locked,single_id,lost,valid;
} pi_c_ring_debug_t;
void pi_link_get_c_ring_debug(pi_c_ring_debug_t *out);
/* Gripper in raw LOCALIZATION coordinates. */
#define PI_GRIP_DX (290 - 320)
#define PI_GRIP_DY (240 - 260)
static inline uint32_t pi_grip_distance_sq(int16_t x,int16_t y) {
    int32_t dx=x-PI_GRIP_DX,dy=y-PI_GRIP_DY;
    return (uint32_t)(dx*dx+dy*dy);
}
/* Gripper alignment for blocks and match rings. Always read a fresh copy of the validated V1
 * target. LOCALIZATION uses (320,240), +right/+up. TARGET already uses
 * the gripper (290,260). Leave the wire data and shared filter untouched. */
static inline void pi_link_get_alignment_target(pi_target_t *target, uint8_t gripper_reference)
{
    pi_link_get_control_target(target);
    if (gripper_reference && target->valid && target->source_type == 7U &&
        (target->task == PI_TASK_BLOCK || target->task == PI_TASK_RING)) {
        target->dx -= PI_GRIP_DX;
        target->dy -= PI_GRIP_DY;
    }
}
/* enabled=1 preserves the legacy rectangle selector. Match modes do
 * not use min/max coordinates. A lost lock requires explicit re-selection. */
enum { PI_SELECT_RECT=1, PI_SELECT_AUTO, PI_SELECT_RAW, PI_SELECT_C_RING, PI_SELECT_T_RING, PI_SELECT_STACK };
/* Resolve a partial row at the current OPS station. Returns n if ambiguous. */
uint8_t pi_link_partial_ring(const pi_ring_t *row,uint8_t n);
typedef struct {
    uint8_t enabled, color;
    int16_t min_dx, max_dx, min_dy, max_dy;
    uint16_t continuity_px;
} pi_selection_t;
void pi_link_select_block(const pi_selection_t *selection);
/* For stacking require a separate held block in the moving hand window. */
void pi_link_select_station(const pi_selection_t *selection,const pi_selection_t *hand);
/* Sort a V1 row in place. True only for three distinct collinear centres. */
uint8_t pi_link_order_row(pi_ring_t row[3]);
/* Zero-based physical slot, left to right. Empty bits are the action ledger. */
void pi_link_select_ring(const pi_selection_t *selection,uint8_t slot,uint8_t empty_mask);
uint32_t pi_link_heartbeat_age_ms(void);
uint8_t pi_link_heartbeat_online(void);
#endif
