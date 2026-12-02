/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
	float kp;
	float ki;
	float kd;
	float i_limit;
	float out_limit;
} chassis_pid_gain_t;

/* 速度控制接口（原有） */
void chassis_init(void);
void chassis_set_gyro_yaw_enable(bool enable);  /* 使能/关闭陀螺仪偏航闭环 */
void chassis_set_heading_hold_gain(float kp);    /* 航向保持 P 增益 (rad/s per rad) */
/* 外部航向：yaw为rad、tick为接收时刻ms，valid=0立即撤销有效性；调用者应与目标写入同步。 */
void chassis_set_heading_feedback(float yaw_rad, uint32_t tick, uint8_t valid);
void chassis_set_heading_hold_limit(float max_wz_radps); /* 纠偏角速限制，rad/s，0关闭 */
void chassis_set_rotation_hold_gain(float kp);   /* 自转中心保持 P 增益 (m/s per m) */
/* 统一速度目标接口：前进vx、左移vy、逆时针wz；遥控与OPS复用，禁止两个任务同时抢写。 */
void chassis_set_target(float vx_mps, float vy_mps, float wz_radps);
/* OPS9 outer position/yaw loop owns pose corrections; keep wheel/rate loops. */
/* OPS外环模式开关，具体偏航分支选择由实现决定，本次注释不改变行为。 */
void chassis_set_external_pose_control(bool enable);
void chassis_set_max_motion(float max_vx_mps, float max_vy_mps, float max_wz_radps, float max_wheel_rpm);
void chassis_set_pid_enable(bool enable);
void chassis_set_pid_gains(const chassis_pid_gain_t *vx_gain, const chassis_pid_gain_t *vy_gain, const chassis_pid_gain_t *wz_gain);
void chassis_set_wheel_pid_gains(const chassis_pid_gain_t *gain);   /* 单轮速度闭环 PID 增益(四个轮共用) */
void chassis_get_wheel_rpm(float wheel_rpm[4]);   /* 读取四轮实测转速(RPM, 底盘坐标系带符号, 轮序: 前左/前右/后左/后右) */
void chassis_get_wheel_cmd_rpm(float wheel_rpm[4]); /* 读取最近下发的四轮目标转速(同坐标系, 诊断用) */
/* 周期执行已有底盘闭环和电机发送；设置目标本身不会阻塞等待运动完成。 */
void chassis_update(float dt_s);
void chassis_stop(void);

/* 便捷运动控制 */
void chassis_forward( float speed_mps);   /* 前进 */
void chassis_backward(float speed_mps);   /* 后退 */
void chassis_move_left(float speed_mps);  /* 左移 */
void chassis_move_right(float speed_mps); /* 右移 */
void chassis_turn(float radps);           /* 原地旋转 */

/* 四向定时平移：速度大小m/s(必须>0，且不超过该轴底盘限速)，时间ms。
 * 非阻塞；返回true表示接受，false表示参数无效/已有等待或运行中的动作。
 * main在RTOS启动前或任务中调用一次提交，不能在循环里重复提交。
 * 需StartTask04持续送入OPS航向并调用chassis_timed_poll；不用OPS到点导航。
 * 就绪后锁定起步航向，计时结束停车；运行中OPS失效/底盘不ready则中止，不自动恢复。
 * 方向为车体系前/后/左/右，不是OPS世界XY坐标。 */
typedef enum {
    CHASSIS_TIMED_WAITING = 0, CHASSIS_TIMED_RUNNING = 1,
    CHASSIS_TIMED_DONE = 2, CHASSIS_TIMED_ABORTED = 3, CHASSIS_TIMED_IDLE = 4
} chassis_timed_state_t;
extern volatile chassis_timed_state_t g_chassis_timed_state;
bool chassis_forward_for(float speed_mps, uint32_t duration_ms);
bool chassis_backward_for(float speed_mps, uint32_t duration_ms);
bool chassis_left_for(float speed_mps, uint32_t duration_ms);
bool chassis_right_for(float speed_mps, uint32_t duration_ms);
/* 唯一目标任务StartTask04周期调用；未提交时不干涉其他控制，完成/中止后保持零目标。 */
void chassis_timed_poll(uint32_t now, uint8_t chassis_ready);
/* 撤销等待/运行请求；由poll或底盘更新服务归零，不从调用线程直接发送CAN。 */
void chassis_timed_cancel(void);

/* 位置控制接口 */
void chassis_move_to(float x_m, float y_m, float theta_rad);
void chassis_position_reset(float x_m, float y_m, float theta_rad);
bool chassis_position_reached(float xy_tol_m, float theta_tol_rad);
void chassis_get_position(float *x_m, float *y_m, float *theta_rad);
void chassis_set_position_gains(float kp_xy, float kp_theta);
void chassis_position_update(float dt_s);

#ifdef __cplusplus
}
#endif

#endif
