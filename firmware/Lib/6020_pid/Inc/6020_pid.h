/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef __PID_H_
#define __PID_H_
 
#include "main.h"
#include "stm32f4xx.h"
 
typedef struct _pid_struct_t
{
  float kp;//比例
  float ki;//积分
  float kd;//微分
  float i_max;//积分限幅
  float out_max;//输出限幅
  
  float ref;      // target value目标角度
  float fdb;      // feedback value设定角度
  float err[2];   // error and last error差值
 
  float p_out;//比例输出
  float i_out;//积分输出
  float d_out;//微分输出
  float output;//pid总输出
}pid_struct_t;
 
void pid_init(pid_struct_t *pid,
              float kp,
              float ki,
              float kd,
              float i_max,
              float out_max);

void gimbal_PID_init(void);
float pid_calc(pid_struct_t *pid, float ref, float fdb);
void pid_reset(pid_struct_t *pid);

void    gimbal_goto_zero(void);
/* Explicit one-shot target. Requires fresh CAN feedback; a feedback gap cancels
 * the target. Fresh data alone cannot rearm it; submit a new target after recovery. */
void    gimbal_stop(void); /* Owner only: disarm/reset, no CAN send. */
void    gimbal_track_angle(float deg); /* Active goal only; preserve PID and feedback epoch. */
void    gimbal_goto_angle(float deg);    /* 通用: 转到任意角度(°) */
/* Car slots only: increasing from 210 to 30/60, decreasing on return. */
void    gimbal_goto_via_zero(float deg, uint8_t increasing);
void    gimbal_goto_30deg(void);
void    gimbal_goto_60deg(void);
void    gimbal_goto_neg150deg(void);
void    gimbal_goto_neg150deg_reverse(void);

void    gimbal_step_to_zero(void);
void    gimbal_step_to_30deg(void);
void    gimbal_step_to_60deg(void);
void    gimbal_step_to_neg150deg(void);

/* Armed position control uses a continuous dead zone. Inside it, target RPM=0
 * and the speed loop still brakes motion; stop/lost feedback returns voltage 0. */
int16_t gimbal_update(uint16_t raw_angle, int16_t raw_speed);
uint8_t gimbal_is_target_reached(uint16_t raw_angle, int16_t raw_speed);

typedef enum {
  GM6020_TEST_DISABLED=0, GM6020_TEST_IDLE, GM6020_TEST_RUNNING,
  GM6020_TEST_REACHED, GM6020_TEST_STOPPED, GM6020_TEST_NO_FEEDBACK,
  GM6020_TEST_TIMEOUT, GM6020_TEST_BAD_REQUEST
} gm6020_test_state_t;
typedef struct {
  float angle_deg;         /* Absolute encoder angle, -180..360; direction per command. */
  uint32_t timeout_ms;     /* 500..30000ms per arrival/correction, includes settling. */
  uint32_t command;        /* 1=shortest move, 2=stop, 3=negative move. Write request_id LAST. */
  uint32_t request_id;
} gm6020_test_command_t;
typedef struct {
  uint32_t state, ack_id, elapsed_ms;
  float target_deg, feedback_deg;
  int16_t speed_rpm, voltage_cmd;
  uint16_t raw_angle;
  uint8_t feedback_valid;
} gm6020_test_debug_t;
extern volatile gm6020_test_command_t g_gm6020_test_command;
extern volatile gm6020_test_debug_t g_gm6020_test;
/* KEY sequence: 0=off, 1=wait feedback, 2=moving/correcting, 3=wait timeout,
 * 4=manual takeover/rejected, 5=3s dwell, 6=final hold, 7=goal fault.
 * Step 0..4: initial -> place1 -> place2 -> place3 -> initial.
 * One goal per step per reset; stop/fault never automatically restarts it. */
extern volatile uint32_t g_gm6020_key_test_state, g_gm6020_key_test_request_id;
extern volatile uint32_t g_gm6020_key_test_step;
/* Nonblocking task-context APIs, test switch only, after KEY/task init.
 * move returns request ID (queue accepted), 0=disabled/busy/bad/stale feedback.
 * Check ack_id and state; REACHED means active position hold. A disturbance
 * resumes RUNNING with a fresh bounded correction of the same target.
 * Stop can supersede a queued/running request. Recovery never resumes a goal. */
uint32_t gimbal_test_move_to(float angle_deg, uint32_t timeout_ms);
/* Absolute encoder poses: INITIAL=210deg, PLACE 1/2/3=0/30/60deg.
 * No automatic sequence. Same queue/feedback/hold contract as move_to. */
uint32_t gimbal_test_move_initial(uint32_t timeout_ms);
/* Return toward INITIAL with decreasing encoder angle; shortest-path hold after arrival. */
uint32_t gimbal_test_move_initial_reverse(uint32_t timeout_ms);
uint32_t gimbal_test_move_place(uint8_t place, uint32_t timeout_ms);
uint32_t gimbal_test_stop(void);
/* Owner: existing StartTask06 only. init disarms pre-KEY mailbox requests.
 * step returns voltage for the existing guarded CAN send; no extra motor writer. */
void gimbal_test_init(void);
void gimbal_test_release(void); /* Owner-only handoff; preserves mailbox IDs for manual preemption. */
int16_t gimbal_test_step(uint32_t now);
 
#endif // __PID_H_
