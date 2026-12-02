/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * Lift.c的LIFT_DEFAULT_PITCH_MM为丝杆每转行程(mm/rev)，MIN/MAX_MM为高度限位(mm)，MAX_RPM为转速上限。
 * ACC/DEC_RPMPS为加减速(RPM/s)，DIR_SIGN为方向，LIFT_MOTOR_ID为地址；FEEDBACK_REQ_DIV为反馈请求分频次数。
 * lift_config_t及lift_init_with_config可覆盖默认值；set_height_limit/set_motion_limit可运行调整；目标/零点/到位容差单位mm。
 * g_lift反馈、当前目标、使能和测试状态不是固定增益；塔吊遥控分支另有freertos.c中的TOWER_LIFT_*设置。
 */
#ifndef __LIFT_H__
#define __LIFT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
	float screw_pitch_mm;
	float min_height_mm;
	float max_height_mm;
	float max_vel_rpm;
	float acc_rpmps;
	float dec_rpmps;
	int8_t cmd_dir_sign;
} lift_config_t;

void lift_init(void);
void lift_init_with_config(const lift_config_t *config);
void lift_enable(bool enable);
void lift_set_zero_height(float current_height_mm);
void lift_define_current_as_zero(void);
void lift_set_height_limit(float min_height_mm, float max_height_mm);
void lift_set_motion_limit(float max_vel_rpm, float acc_rpmps, float dec_rpmps);
void lift_set_target_height(float target_height_mm);
void lift_move_up_mm(float delta_mm);
void lift_move_down_mm(float delta_mm);
void lift_force_move_up_mm(float delta_mm);
void lift_start_down_up_test(float down_mm, float up_mm);
bool lift_is_test_done(void);
/* 可选：仅用于周期拉取反馈和运行测试状态机，基础升降不再依赖此函数。 */
void lift_update(float dt_s);
void lift_stop(void);

bool lift_is_target_reached(float tol_mm);
bool lift_has_feedback(void);
float lift_get_height_mm(void);
float lift_get_target_height_mm(void);
float lift_get_speed_rpm(void);

void lift_can_parse_xv2_feedback(uint32_t ext_id, const uint8_t *rx_data, uint8_t dlc);

#ifdef __cplusplus
}
#endif

#endif
