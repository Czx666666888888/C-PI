/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define DEADBAND_CNT     15.0f /* 6020到位角度死区，count */
#define GIMBAL_ARRIVAL_TOLERANCE_DEG (CPI_COMPETITION_ENABLE ? CPI_COMP_GM_ARRIVAL_DEG : 1.0f)
#define SPEED_DEADBAND   80 /* 6020到位转速阈值，RPM */
#define DIR_SWITCH_CNT   300.0f /* 6020近目标切换最短路径距离，count */
#define GIMBAL_SPEED_KP 50.0f /* SPEED环KP；输出单位速度环为电压协议值、角度环为RPM */
#define GIMBAL_SPEED_KI 0.0f /* SPEED环KI；输出单位速度环为电压协议值、角度环为RPM */
#define GIMBAL_SPEED_KD 0.1f /* Start with unfiltered D disabled. */
#define GIMBAL_SPEED_I_MAX 0.0f /* SPEED环I_MAX；输出单位速度环为电压协议值、角度环为RPM */
#define GIMBAL_SPEED_OUT_MAX 25000.0f /* GM6020 CAN voltage protocol limit */
#define GIMBAL_ANGLE_KP 4.0f /* Position gain, RPM per encoder count. */
#define GIMBAL_ANGLE_KI 0.0f /* ANGLE环KI；输出单位速度环为电压协议值、角度环为RPM */
#define GIMBAL_ANGLE_KD 0.3f /* Start with unfiltered D disabled. */
#define GIMBAL_ANGLE_I_MAX 0.0f /* ANGLE环I_MAX；输出单位速度环为电压协议值、角度环为RPM */
#define GIMBAL_ANGLE_OUT_MAX 100.0f /* Position loop speed request limit, RPM. */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "6020_pid.h"
#include "bsp_can.h"
#include "robot_control_config.h"
#include "FreeRTOS.h"
#include "task.h"
 
pid_struct_t gimbal_yaw_speed_pid;
pid_struct_t gimbal_yaw_angle_pid;

#ifndef LIMIT_MIN_MAX
#define LIMIT_MIN_MAX(val, min, max) \
  do {                                \
    if ((val) < (min))                \
      (val) = (min);                  \
    else if ((val) > (max))           \
      (val) = (max);                  \
  } while (0)
#endif
 
void pid_init(pid_struct_t *pid,
              float kp,
              float ki,
              float kd,
              float i_max,
              float out_max)//PID初始化函数
{
  pid->kp      = kp;
  pid->ki      = ki;
  pid->kd      = kd;
  pid->i_max   = i_max;
  pid->out_max = out_max;
}

void pid_reset(pid_struct_t *pid)
{
  pid->ref    = 0.0f;
  pid->fdb    = 0.0f;
  pid->err[0] = 0.0f;
  pid->err[1] = 0.0f;
  pid->p_out  = 0.0f;
  pid->i_out  = 0.0f;
  pid->d_out  = 0.0f;
  pid->output = 0.0f;
}

float pid_calc(pid_struct_t *pid, float ref, float fdb)//PID运算函数
{
  pid->ref = ref;
  pid->fdb = fdb;
  pid->err[1] = pid->err[0];
  pid->err[0] = pid->ref - pid->fdb;
  
  pid->p_out  = pid->kp * pid->err[0];
  pid->i_out += pid->ki * pid->err[0];
  pid->d_out  = pid->kd * (pid->err[0] - pid->err[1]);
  LIMIT_MIN_MAX(pid->i_out, -pid->i_max, pid->i_max);
  
  pid->output = pid->p_out + pid->i_out + pid->d_out;
  LIMIT_MIN_MAX(pid->output, -pid->out_max, pid->out_max);
  return pid->output;
}
 
/* 编码器 1 圈 = 8192 counts，1° = 8192/360 ≈ 22.756 counts */
#define DEG_TO_CNT(deg)  ((deg) * 8192.0f / 360.0f)

typedef enum
{
  GIMBAL_DIR_AUTO = 0,
  GIMBAL_DIR_FORCE_POS,
  GIMBAL_DIR_FORCE_NEG
} gimbal_dir_mode_t;

static float gimbal_target_cnt = 0.0f; /* 当前目标，单位：有符号 encoder count */
static gimbal_dir_mode_t gimbal_dir_mode = GIMBAL_DIR_AUTO;
static uint8_t gimbal_goal_armed, gimbal_car_route;
static uint32_t gimbal_feedback_epoch;

static float wrap_encoder_err(float err)
{
  while (err > 4096.0f)  err -= 8192.0f;
  while (err < -4096.0f) err += 8192.0f;
  return err;
}

static float calc_directed_err(float target_cnt, float fdb_cnt)
{
  float raw_err = target_cnt - fdb_cnt;
  float short_err = wrap_encoder_err(raw_err);
  float abs_short_err = (short_err >= 0.0f) ? short_err : -short_err;

  /* On the final quarter turn the short path already agrees with travel.
   * Latch AUTO so overshoot cannot trigger another revolution. */
  if (gimbal_car_route && abs_short_err <= DEG_TO_CNT(90.0f)) {
    gimbal_dir_mode = GIMBAL_DIR_AUTO;
    gimbal_car_route = 0U;
  }
  /* Near target, always use shortest-path error to brake and settle. */
  if (abs_short_err <= DIR_SWITCH_CNT)
  {
    return short_err;
  }

  if (gimbal_dir_mode == GIMBAL_DIR_FORCE_POS)
  {
    while (raw_err <= 0.0f) raw_err += 8192.0f;
    while (raw_err > 8192.0f) raw_err -= 8192.0f;
    return raw_err;
  }

  if (gimbal_dir_mode == GIMBAL_DIR_FORCE_NEG)
  {
    while (raw_err >= 0.0f) raw_err -= 8192.0f;
    while (raw_err < -8192.0f) raw_err += 8192.0f;
    return raw_err;
  }

  return short_err;
}

void gimbal_PID_init(void)
{
  /* 塔吊旋转 6020 速度环: 纯 P(ki=0) 跟随摇杆, 回中即停; kp 决定力矩/灵敏度, out_max 是电压上限 */
  pid_init(&gimbal_yaw_speed_pid, GIMBAL_SPEED_KP, GIMBAL_SPEED_KI, GIMBAL_SPEED_KD, GIMBAL_SPEED_I_MAX, GIMBAL_SPEED_OUT_MAX);
  pid_init(&gimbal_yaw_angle_pid, GIMBAL_ANGLE_KP, GIMBAL_ANGLE_KI, GIMBAL_ANGLE_KD, GIMBAL_ANGLE_I_MAX, GIMBAL_ANGLE_OUT_MAX);
    gimbal_target_cnt = 0.0f;
    gimbal_dir_mode = GIMBAL_DIR_AUTO;
    gimbal_goal_armed = 0U;
}

/* ---------- 目标设定函数 ---------- */
void gimbal_stop(void) {
  gimbal_goal_armed=0U;
  pid_reset(&gimbal_yaw_speed_pid); pid_reset(&gimbal_yaw_angle_pid);
}
void gimbal_track_angle(float deg) {
  if (gimbal_goal_armed && !gimbal_car_route && gimbal_dir_mode==GIMBAL_DIR_AUTO)
    gimbal_target_cnt=DEG_TO_CNT(deg);
}
void gimbal_goto_angle(float deg){
  gimbal_target_cnt = DEG_TO_CNT(deg); gimbal_dir_mode = GIMBAL_DIR_AUTO;
  gimbal_car_route = 0U;
  pid_reset(&gimbal_yaw_speed_pid); pid_reset(&gimbal_yaw_angle_pid);
  gimbal_goal_armed = gm6020_get_feedback(0, &gimbal_feedback_epoch);
}
void gimbal_goto_via_zero(float deg, uint8_t increasing)
{
  gimbal_goto_angle(deg);
  gimbal_dir_mode = increasing ? GIMBAL_DIR_FORCE_POS : GIMBAL_DIR_FORCE_NEG;
  gimbal_car_route = 1U;
}
void gimbal_goto_zero(void)      { gimbal_goto_angle(0.0f); }
void gimbal_goto_30deg(void)     { gimbal_goto_angle(30.0f); }
void gimbal_goto_60deg(void)     { gimbal_goto_angle(60.0f); }
void gimbal_goto_neg150deg(void) { gimbal_goto_angle(-150.0f); }
void gimbal_goto_neg150deg_reverse(void)
{
  gimbal_goto_angle(-150.0f);
  gimbal_dir_mode = GIMBAL_DIR_FORCE_NEG;
}

void gimbal_step_to_zero(void)
{
  gimbal_goto_zero();
}

void gimbal_step_to_30deg(void)
{
  gimbal_goto_30deg();
}

void gimbal_step_to_60deg(void)
{
  gimbal_goto_60deg();
}

void gimbal_step_to_neg150deg(void)
{
  gimbal_goto_neg150deg_reverse();
}

/* ---------- 主循环调用：输入当前角度和转速，返回电压指令 ---------- */
int16_t gimbal_update(uint16_t raw_angle, int16_t raw_speed)
{
  uint32_t epoch;
  if (!gm6020_get_feedback(0, &epoch) || epoch != gimbal_feedback_epoch || !gimbal_goal_armed) {
    gimbal_goal_armed = 0U;
    pid_reset(&gimbal_yaw_speed_pid); pid_reset(&gimbal_yaw_angle_pid);
    return 0;
  }
  float angle_fdb = (float)raw_angle;
  if (angle_fdb > 4095.0f) angle_fdb -= 8192.0f;

  float err = calc_directed_err(gimbal_target_cnt, angle_fdb);
  float speed_ref;
  /* Continuous dead zone: requested speed approaches zero at the boundary,
   * rather than jumping between full position gain and zero voltage. */
  if (err > DEADBAND_CNT) err -= DEADBAND_CNT;
  else if (err < -DEADBAND_CNT) err += DEADBAND_CNT;
  else err = 0.0f;
  speed_ref = pid_calc(&gimbal_yaw_angle_pid, 0.0f, -err);
  /* Keep the speed loop active INSIDE the position band. A moving rotor gets
   * opposing voltage for a zero-RPM request; an idle rotor gets zero output.
   * Explicit stop/feedback loss still disarms the goal and returns zero above. */
  return (int16_t)pid_calc(&gimbal_yaw_speed_pid, speed_ref, (float)raw_speed);
}

uint8_t gimbal_is_target_reached(uint16_t raw_angle, int16_t raw_speed)
{
    uint32_t epoch;
    if (!gm6020_get_feedback(0, &epoch) || epoch != gimbal_feedback_epoch || !gimbal_goal_armed) {
      gimbal_goal_armed = 0U;
      return 0U;
    }
    float angle_fdb = (float)raw_angle;
    if (angle_fdb > 4095.0f) angle_fdb -= 8192.0f;
    float err = wrap_encoder_err(gimbal_target_cnt - angle_fdb);
    if (err < 0.0f) err = -err;

    int32_t speed_abs = (raw_speed >= 0) ? (int32_t)raw_speed : -(int32_t)raw_speed;
    if (err <= DEG_TO_CNT(GIMBAL_ARRIVAL_TOLERANCE_DEG) && speed_abs <= SPEED_DEADBAND)
    {
      return 1U;
    }
    return 0U;
}

/* KEY-gated commissioning mailbox. Only StartTask06 consumes/updates the PID. */
volatile gm6020_test_command_t g_gm6020_test_command = {0.0f,10000U,0U,0U};
volatile gm6020_test_debug_t g_gm6020_test;
volatile uint32_t g_gm6020_key_test_state, g_gm6020_key_test_request_id;
volatile uint32_t g_gm6020_key_test_step;
static uint8_t test_ready, test_settling;
static uint32_t test_started, test_settle_at, test_timeout, test_epoch;
static uint8_t test_request_valid(float angle, uint32_t timeout) {
  return (uint8_t)(angle==angle && angle>=-180.0f && angle<=360.0f &&
                  timeout>=500U && timeout<=30000U);
}
static void test_finish(gm6020_test_state_t state) {
  gimbal_goal_armed=0U; test_settling=0U;
  pid_reset(&gimbal_yaw_angle_pid); pid_reset(&gimbal_yaw_speed_pid);
  g_gm6020_test.state=(uint32_t)state; g_gm6020_test.voltage_cmd=0;
}
void gimbal_test_release(void) { test_finish(GM6020_TEST_STOPPED); }
void gimbal_test_init(void) {
  test_ready=(uint8_t)(CPI_GM6020_POSITION_TEST!=0);
  g_gm6020_test.ack_id=g_gm6020_test_command.request_id;
  g_gm6020_test.elapsed_ms=0U;
  test_finish(test_ready?GM6020_TEST_IDLE:GM6020_TEST_DISABLED);
}
static uint32_t test_submit(float angle, uint32_t timeout, uint32_t command) {
  uint32_t id=0U;
  taskENTER_CRITICAL();
  if (CPI_GM6020_POSITION_TEST && test_ready && (command==2U ||
      (test_request_valid(angle,timeout) && gm6020_get_feedback(0,0) &&
       g_gm6020_test.state!=GM6020_TEST_RUNNING &&
       g_gm6020_test_command.request_id==g_gm6020_test.ack_id))) {
    g_gm6020_test_command.angle_deg=angle;
    g_gm6020_test_command.timeout_ms=timeout;
    g_gm6020_test_command.command=command;
    id=g_gm6020_test_command.request_id+1U; if (!id) id=1U;
    __DMB(); g_gm6020_test_command.request_id=id;
  }
  taskEXIT_CRITICAL();
  return id;
}
uint32_t gimbal_test_move_to(float angle, uint32_t timeout) { return test_submit(angle,timeout,1U); }
uint32_t gimbal_test_move_initial(uint32_t timeout) {
  return gimbal_test_move_to(CPI_GM6020_INITIAL_ANGLE_DEG, timeout);
}
uint32_t gimbal_test_move_initial_reverse(uint32_t timeout) {
  return test_submit(CPI_GM6020_INITIAL_ANGLE_DEG, timeout, 3U);
}
uint32_t gimbal_test_move_place(uint8_t place, uint32_t timeout) {
  static const float angles[3] = {CPI_GM6020_PLACE1_ANGLE_DEG,
    CPI_GM6020_PLACE2_ANGLE_DEG, CPI_GM6020_PLACE3_ANGLE_DEG};
  if (place<1U || place>3U) return 0U;
  return gimbal_test_move_to(angles[place-1U], timeout);
}
uint32_t gimbal_test_stop(void) { return test_submit(0.0f,10000U,2U); }
int16_t gimbal_test_step(uint32_t now) {
  gm6020_test_command_t request;
  moto_info_t feedback;
  uint32_t epoch, id;
  uint8_t valid, reached;
  int16_t voltage=0;
  if (!CPI_GM6020_POSITION_TEST || !test_ready) {
    test_finish(GM6020_TEST_DISABLED); return 0;
  }
  valid=gm6020_get_feedback(&feedback,&epoch);
  g_gm6020_test.feedback_valid=valid;
  g_gm6020_test.raw_angle=feedback.rotor_angle;
  g_gm6020_test.feedback_deg=(float)feedback.rotor_angle*360.0f/8192.0f;
  g_gm6020_test.speed_rpm=feedback.rotor_speed;
  id=g_gm6020_test_command.request_id;
  if (id!=g_gm6020_test.ack_id) {
    __DMB(); request=g_gm6020_test_command; __DMB();
    if (id==g_gm6020_test_command.request_id) {
      g_gm6020_test.ack_id=id;
      g_gm6020_test.elapsed_ms=0U;
      test_finish(GM6020_TEST_STOPPED);
      if (request.command==2U) return 0;
      if ((request.command!=1U && request.command!=3U) || !test_request_valid(request.angle_deg,request.timeout_ms)) {
        test_finish(GM6020_TEST_BAD_REQUEST); return 0;
      }
      if (!valid) { test_finish(GM6020_TEST_NO_FEEDBACK); return 0; }
      gimbal_goto_angle(request.angle_deg);
      if (request.command==3U) gimbal_dir_mode=GIMBAL_DIR_FORCE_NEG;
      if (!gimbal_goal_armed || gimbal_feedback_epoch!=epoch) {
        test_finish(GM6020_TEST_NO_FEEDBACK); return 0;
      }
      test_started=now; test_timeout=request.timeout_ms; test_epoch=epoch;
      g_gm6020_test.target_deg=request.angle_deg;
      g_gm6020_test.state=GM6020_TEST_RUNNING;
    }
  }
  if (g_gm6020_test.state!=GM6020_TEST_RUNNING && g_gm6020_test.state!=GM6020_TEST_REACHED) return 0;
  if (!valid || epoch!=test_epoch) { test_finish(GM6020_TEST_NO_FEEDBACK); return 0; }
  reached=gimbal_is_target_reached(feedback.rotor_angle,feedback.rotor_speed);
  /* Reverse travel is one-shot. After arrival, disturbances correct by the
   * shortest path instead of triggering another forced reverse revolution. */
  if (reached) gimbal_dir_mode=GIMBAL_DIR_AUTO;
  if (!gimbal_goal_armed) { test_finish(GM6020_TEST_NO_FEEDBACK); return 0; }
  /* Settled hold has no overall deadline. A disturbance starts one bounded
   * correction of the SAME absolute target, never a newly latched position. */
  if (g_gm6020_test.state==GM6020_TEST_REACHED && !reached) {
    test_started=now; test_settling=0U; g_gm6020_test.state=GM6020_TEST_RUNNING;
  }
  g_gm6020_test.elapsed_ms=g_gm6020_test.state==GM6020_TEST_REACHED?0U:(uint32_t)(now-test_started);
  if (g_gm6020_test.state==GM6020_TEST_RUNNING && g_gm6020_test.elapsed_ms>=test_timeout) {
    test_finish(GM6020_TEST_TIMEOUT); return 0;
  }
  voltage=gimbal_update(feedback.rotor_angle,feedback.rotor_speed);
  if (!gimbal_goal_armed) { test_finish(GM6020_TEST_NO_FEEDBACK); return 0; }
  if (reached) {
    if (!test_settling) { test_settling=1U; test_settle_at=now; }
    if ((uint32_t)(now-test_settle_at)>=200U) {
      g_gm6020_test.state=GM6020_TEST_REACHED;
      g_gm6020_test.elapsed_ms=0U;
    }
  } else test_settling=0U;
  g_gm6020_test.voltage_cmd=voltage;
  return voltage;
}
