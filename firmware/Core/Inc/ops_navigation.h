/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef OPS_NAVIGATION_H
#define OPS_NAVIGATION_H
#include <stdint.h>
#define NAV_VISUAL_LIMIT_PX 10

typedef enum {
    OPS_NAV_WAIT_POSE = 0, OPS_NAV_IDLE, OPS_NAV_RUNNING, OPS_NAV_REACHED,
    OPS_NAV_STOPPED, OPS_NAV_LINK_LOST, OPS_NAV_RX_FAULT,
    OPS_NAV_POSE_JUMP, OPS_NAV_GOAL_TIMEOUT, OPS_NAV_BAD_COMMAND, OPS_NAV_ARMING,
    OPS_NAV_HOLDING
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
 * command=7: relative yaw only, lock starting XY throughout rotation.
 * command=8: visual alignment, KEY can use dy instead of OPS lateral hold; use API below.
 * Relative commands use forward_m/left_m/delta_yaw_deg, captured ONCE at start.
 * No automatic boot motion; only a NEW request_id authorizes a goal.
 * Axes at software origin: +X forward, +Y right; yaw CCW positive.
 * Goal yaw is relative to OPS9 software origin, degrees. */
typedef struct {
    float x_m, y_m, yaw_deg, max_speed_mps, max_wz_radps;
    uint32_t timeout_ms, command, request_id;
    float forward_m, left_m, delta_yaw_deg;
    uint32_t hold_position; /* 0: finish at arrival, 1: keep target until explicit stop/fault */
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

/* Call ONCE after BLOCK/RING TASK_ACK and fresh control data, while navigation
 * is idle. Image dx controls body-forward (pixels, not metres); OPS holds the
 * starting lateral line/yaw. At |dx|<10, stable OPS/yaw finishes the goal.
 * Max 0.07m/s, 0.3rad/s, 10s. Loss/change cancels; never auto-resumes.
 * command=8 is reserved for this API; do not submit it through the mailbox.
 * Debug trigger is consumed once by StartTask04; result=0 means rejected.
 * Hardware direction/calibration UNVERIFIED. */
uint32_t ops_nav_align_visual(void);
/* Joint-test variant: re-correct dx until explicit stop; original 10s deadline remains. */
uint32_t ops_nav_align_visual_continuous(void);
uint32_t ops_nav_align_visual_xy(void);
uint32_t ops_nav_align_visual_xy_yaw(float yaw_deg);
/* Task04 only. Joint test supervises the same request through brief visual gaps. */
void ops_nav_visual_supervise(uint32_t request, uint8_t paused);
uint32_t ops_nav_stop(void); /* Explicit STOP, including a queued/running target. */
extern volatile uint32_t g_ops_visual_align_trigger, g_ops_visual_align_request_id;

/* Configure ONE boot test from main before starting the scheduler.
 * Nonblocking: after physical KEY + ready/fresh pose, task drives for duration_ms.
 * World +X=initial forward, +Y=initial right; signed m/s. Yaw locked at start.
 * No XY position hold. 500..60000ms, 0.02..2.0m/s. Returns 1 if configured.
 * Do not call repeatedly or concurrently from tasks/ISRs; last boot selection wins. */
uint8_t ops_nav_hold(float x_m, float y_m);
uint8_t ops_nav_gyro_straight_y(float speed_mps, uint32_t duration_ms);
uint8_t ops_nav_gyro_straight_x(float speed_mps, uint32_t duration_ms);
/* 只接收/校验位姿；不执行到点、直行或目标邮箱；仅StartTask04调用。 */
uint8_t ops_nav_receive_pose(uint32_t now);
void ops_nav_rx_byte_isr(uint8_t byte, uint32_t tick);
void ops_nav_rx_error_isr(void);
uint8_t ops_nav_motion_permitted(uint32_t now);
/* C-board mission API: nonblocking; returns queued request_id, 0 if invalid/busy
 * or pose not valid. The existing UART_RX_Task alone accepts/drives the goal.
 * Distances are metres, +forward/+left; yaw delta is CCW degrees in [-180,180]. */
uint32_t ops_nav_move_relative(float forward_m, float left_m, float delta_yaw_deg);
uint32_t ops_nav_forward(float distance_m); /* e.g. ops_nav_forward(0.10f) */
/* 原地旋转：任务中仅调用一次，接收请求时锁定起始XY/航向，全程位置纠偏。
 * 正角度逆时针，负角度顺时针，范围[-180,180]度；90接口为逆时针90度。
 * 默认0.4rad/s、位置纠偏最多0.10m/s、10秒超时；到位后停车，不持续保持。
 * 返回请求ID；0=参数非法/忙/无有效位姿。等待ack_id匹配及REACHED才算完成。
 * 不在RTOS启动前/ISR调用；失联或故障停止，恢复不自动续跑。实机UNVERIFIED。 */
uint32_t ops_nav_rotate_in_place(float delta_yaw_deg);
uint32_t ops_nav_rotate_90(void);
/* Absolute OPS coordinates in metres, yaw in degrees. Uses 0.2m/s maximum,
 * 1.0rad/s maximum and 10s timeout. Returns request ID, or 0 if invalid/busy/no pose.
 * Call once from task context; UART_RX_Task remains the only motion owner. */
uint32_t ops_nav_move_to(float x_m, float y_m, float yaw_deg);
/* Mission approach/search cap; cannot raise the existing default speed.
 * Same navigation owner/PID; no driver parameter changes. */
uint32_t ops_nav_move_to_limited(float x_m,float y_m,float yaw_deg,float speed_mps,uint32_t timeout_ms);
/* Same absolute target, but keep correcting after arrival. Every correction has
 * the same 10s timeout; settled holding has no overall time limit.
 * Explicit stop/fault releases hold; fresh data alone never resumes it. */
/* 绝对坐标持续保持接口：位置单位米、角度单位度；停止/故障后不自动恢复。 */
uint32_t ops_nav_hold_at(float x_m, float y_m, float yaw_deg);
/* Hold absolute (0,0.10m) and submitted yaw until explicit stop/fault. */
uint32_t ops_nav_debug_y10cm(void);
/* Live Watch: write trigger=1 while running. Task consumes once, result=ID or 0.
 * No queued retry on invalid pose/busy; a new explicit trigger is required. */
extern volatile uint32_t g_ops_debug_y10cm_trigger;
extern volatile uint32_t g_ops_debug_y10cm_request_id;
void ops_nav_debug_poll(void);
/* Call start ONCE after the physical KEY gate, then poll from the same owner
 * after ops_nav_step. Wait <=5s for ready + 200ms fresh OPS / two newer frames.
 * state: 0=off, 1=waiting, 2=submitted, 3=wait timeout, 4=cancelled/rejected.
 * Reaching/stopping/faulting a submitted goal never rearms this test. */
extern volatile uint32_t g_ops_debug_key_state;
void ops_nav_debug_key_start(uint32_t now);
void ops_nav_debug_key_poll(uint32_t now, uint8_t chassis_ready);
/* Single owner: UART_RX_Task. Outputs zero on idle/fault, recovery needs NEW goal. */
/* 由唯一导航任务调用，生成底盘速度；输出接原chassis_set_target，避免与遥控任务同时争写。 */
void ops_nav_step(uint32_t now, uint8_t chassis_ready,
                  float *vx_forward, float *vy_left, float *wz_ccw);
void ops_nav_QRcode(void); // QR码识别任务OPS导航接口
/* One-shot KEY-gated boot sequence. Select instead of ops_nav_hold in main. */
typedef enum {
    OPS_CATCH_IDLE=0, OPS_CATCH_WAIT_KEY, OPS_CATCH_FIRST, OPS_CATCH_ROTATE,
    OPS_CATCH_LAST, OPS_CATCH_DONE, OPS_CATCH_FAILED
} ops_catch_state_t;
extern volatile uint32_t g_ops_catch_state;
void ops_nav_Catch(void);//Catch任务OPS导航接口，启动后等待KEY触发
/* KEY-gated boot: relative turn, absolute XY, relative turn, then stop. */
typedef enum {
    OPS_PLACE_IDLE=0, OPS_PLACE_WAIT_KEY, OPS_PLACE_ROTATE1, OPS_PLACE_MOVE,
    OPS_PLACE_ROTATE2, OPS_PLACE_DONE, OPS_PLACE_FAILED
} ops_place_state_t;
extern volatile uint32_t g_ops_place_state;
void ops_nav_Place(void);
/* KEY-gated boot: absolute first point, relative turn, absolute last point. */
typedef enum {
    OPS_STACKING_IDLE=0, OPS_STACKING_WAIT_KEY, OPS_STACKING_FIRST, OPS_STACKING_ROTATE,
    OPS_STACKING_LAST, OPS_STACKING_DONE, OPS_STACKING_FAILED
} ops_stacking_state_t;
extern volatile uint32_t g_ops_stacking_state;
void ops_nav_stacking(void);
/* Boot test: QRCODE -> CATCH -> PLACE -> STACKING; each XY point holds 3s. */
typedef enum {
    OPS_ROUTE_IDLE=0, OPS_ROUTE_WAIT_KEY, OPS_ROUTE_RUNNING, OPS_ROUTE_DWELL,
    OPS_ROUTE_FINAL_HOLD, OPS_ROUTE_FAILED
} ops_route_state_t;
extern volatile uint32_t g_ops_route_state, g_ops_route_step;
void ops_nav_test_route(void);
#endif
