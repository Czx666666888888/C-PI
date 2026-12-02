/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本文件定义运行调参接口，默认值见chassis.c顶部；chassis_set_max_motion输入m/s、m/s、rad/s及单轮RPM。
 * chassis_pid_gain_t的kp/ki/kd/i_limit/out_limit用于set_pid_gains、set_wheel_pid_gains；积分/输出单位依各环控制量。
 * heading_hold_gain与rotation_hold_gain、position_gains设置内部航向/位置环增益，OPS模式是否使用见实现分支。
 * set_target速度单位m/s、m/s、rad/s；旧move_to位置m/角度rad，与OPS接口yaw_deg不同，不混用两个位置环。
 */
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
