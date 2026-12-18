/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define CHASSIS_TIMED_MAX_DURATION_MS 60000U /* 单次定时平移最大时间，ms；0时间非法 */
#define CHASSIS_TIMED_HEADING_WZ_LIMIT_RADPS 0.1f /* 四向动作的航向纠偏角速上限，rad/s */
#define CHASSIS_HEADING_TIMEOUT_MS 150U /* 外部航向过期时间，ms；与OPS接收超时同步 */
#ifndef CHASSIS_REVERSE_REAR_MOTORS
#define CHASSIS_REVERSE_REAR_MOTORS (1) /* 选择现有电机命令/反馈方向表，1或0 */
#endif
#define CHASSIS_WHEEL_RADIUS_M      (0.0375f) /* 动力轮半径，m；与OPS测量轮径不同 */
#define CHASSIS_HALF_LENGTH_M       (0.22075f * 0.5f) /* 半轴距，m */
#define CHASSIS_HALF_WIDTH_M        (0.156f * 0.5f) /* 半轮距，m */
#define CHASSIS_GEAR_RATIO          (1.0f) /* 电机至轮子传动比 */
#define CHASSIS_MOTOR_ACC_RPMPS     (800U) /* 电机加速度，RPM/s */
#define CHASSIS_XV2_MAX_RPM         (3000.0f) /* 驱动允许转速上限，RPM */
#define CHASSIS_VEL_PERIOD_MS       (10U) /* 广播速度间隔，ms */
#define CHASSIS_DEFAULT_MAX_WHEEL_RPM (800.0f) /* 默认单轮最大转速，RPM */
#define CHASSIS_MOTOR_MAX_CURRENT_MA (6000U) /* 驱动电流限制，mA */
#define CHASSIS_FORWARD_AXIS_SIGN   (-1.0f) /* 纵向正/逆解符号，必须成对一致 */
#define CHASSIS_WHEEL_OUTLIER_DEADBAND_RPM (40.0f) /* 额外离群纠偏死区，RPM */
#define CHASSIS_WHEEL_OUTLIER_KP           (0.0f)   /* 已关闭: 与单轮PI双重纠偏导致抖动 */
#define CHASSIS_GYRO_WZ_SIGN        (1.0f) /* 内部陀螺角速符号 */
#define CHASSIS_HOLD_POS_DEADZONE   (0.01f) /* 旋转中心保持死区，m */
#define CHASSIS_MOTION_DEADBAND 0.01f /* 运动判定死区，平移m/s、旋转rad/s，沿用原共用阈值 */
#define CHASSIS_INIT_WAIT_MS 500 /* 驱动使能等待，ms */
#define CHASSIS_STOP_DT_S 0.002f /* stop立即刷新时dt，s */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "chassis.h"

#include <math.h>

#include "X_V2.h"
#include "chassis_can.h"
#include "BMI088driver.h"
#include "BMI088Middleware.h"
#include "robot_control_config.h"
#include "ops_navigation.h"
#if CPI_VISUAL_XY_TEST
#include "visual_y_align.h"
#endif

typedef struct
{
	float kp;
	float ki;
	float kd;
	float i_limit;
	float out_limit;
	float integral;
	float prev_err;
} chassis_pid_t;

/* 可调变量区：限速、增益、四轮地址/方向；运行积分与位姿留在后面的状态区。
 * PID顺序kp,ki,kd,i_limit,out_limit,integral,prev_err；末两项是运行状态，保持初始0。 */
static const uint8_t k_motor_ids[4] = {1, 2, 3, 4};
#if CHASSIS_REVERSE_REAR_MOTORS
static const int8_t k_motor_cmd_dir_sign[4] = {1, -1, 1, -1};  // FL(+), FR(-), RL(+), RR(-): 左右两侧镜像安装
/* 回包方向符号 = 指令方向符号 的相反数。X_V2 转速回包(S_VEL)的符号约定与速度指令
 * dir 位相反: 指令 dir=1(CCW) 时回包为正。若不取反, 单轮速度闭环会变成正反馈,
 * 积分失控飙升 → 横移时四轮指令大小/方向错乱、车斜飞(实测 M 与目标 T 反号)。 */
static const int8_t k_motor_feedback_dir_sign[4] = {-1, 1, -1, 1};
#else
static const int8_t k_motor_cmd_dir_sign[4] = {1, 1, 1, 1};
static const int8_t k_motor_feedback_dir_sign[4] = {-1, -1, -1, -1};
#endif
static const float k_motor_rpm_scale[4] = {1.0f, 1.0f, 1.0f, 1.0f};
static float g_max_vx = 1.2f;
static float g_max_vy = 1.2f;
static float g_max_wz = 4.0f;
static float g_max_wheel_rpm = CHASSIS_DEFAULT_MAX_WHEEL_RPM;  /* 底盘速度上限(单轮 RPM) */
static bool g_pid_enable = true;
static float g_heading_kp = 3.0f;        /* 航向保持 P 增益(可调) */
static float g_heading_ki = 0.8f;        /* 航向保持 I 增益(消除横移稳态偏航角, 不宜过大) */
static float g_heading_i_limit = 0.6f;   /* 航向积分限幅(rad/s 量级, 防风up) */
static float g_heading_wz_limit = 0.0f; /* 默认关闭，测试模式显式配置非零限幅(rad/s) */
static float g_pos_hold_kp = 1.5f;       /* 位置误差→速度 的 P 增益(可调) */
static float g_pos_kp_xy    = 1.5f;
static float g_pos_kp_theta = 2.5f;
static chassis_pid_t g_pid_vx = {0.4f, 0.0f, 0.0f, 0.5f, 0.6f, 0.0f, 0.0f};
static chassis_pid_t g_pid_vy = {0.4f, 0.0f, 0.0f, 0.5f, 0.6f, 0.0f, 0.0f};
static chassis_pid_t g_pid_wz = {0.5f, 0.0f, 0.0f, 1.0f, 1.2f, 0.0f, 0.0f};
static chassis_pid_t g_pid_wheel[4] = {
    {0.5f, 1.0f, 0.0f, 150.0f, 300.0f, 0.0f, 0.0f},
    {0.5f, 1.0f, 0.0f, 150.0f, 300.0f, 0.0f, 0.0f},
    {0.5f, 1.0f, 0.0f, 150.0f, 300.0f, 0.0f, 0.0f},
    {0.5f, 1.0f, 0.0f, 150.0f, 300.0f, 0.0f, 0.0f},
};

/* 以下为运行状态与实现。 */

#define CHASSIS_PI (3.14159265358979323846f)
extern volatile uint8_t g_tower_mode_active;



/* 坐标系约定: vx前进, vy左移, wz逆时针。轮序: 前左 前右 后左 后右。 */
/* 速度补偿倍率：如果某个轮子明显偏慢，可以先只改这里，不动解算公式。
 * 之前给后轮(3/4号)1.25 是误判——当时"后轮不转"实为航向保持 wz 吃掉了后轮横移目标,
 * 并非后轮负载大。现在数据(前轮 PI 修正为正、后轮为负)表明质心偏前、前轮负载略大,
 * 故撤回后轮倍率, 四轮回到 1.0, 负载差异交给单轮 PI 闭环精调。 */

/* 最近一次下发的底盘坐标系目标轮速(RPM), 供 OLED 诊断与实测值对比 */
static float g_last_cmd_wheel_rpm[4] = {0.0f, 0.0f, 0.0f, 0.0f};

static float g_target_vx = 0.0f;
static float g_target_vy = 0.0f;
static float g_target_wz = 0.0f;


static bool g_external_heading_enable, g_external_heading_valid;
static uint32_t g_external_heading_tick;
/* 定时动作请求和状态；不在调用者线程直接写入速度目标。 */
typedef enum { TIMED_FORWARD, TIMED_BACKWARD, TIMED_LEFT, TIMED_RIGHT } timed_direction_t;
volatile chassis_timed_state_t g_chassis_timed_state = CHASSIS_TIMED_IDLE;
static timed_direction_t timed_direction;
static float timed_speed_mps;
static uint32_t timed_duration_ms, timed_started_at;
static volatile bool timed_stop_pending;
static bool g_external_pose_control = false;
static bool g_motor_enabled = false;

/* 陀螺仪偏航闭环状态 */
static bool  g_gyro_yaw_enable = false;   /* 使能后 wz 反馈改由陀螺仪测量真实角速度 */

/* 航向保持(角度闭环): 直线/平移时保持偏航角恒定, 消除重心偏移导致的累计偏航。
 * 纯 P 控制有稳态偏航角残留(横移四轮速度差产生的 wz 扰动 → 车停在一个平衡偏角上
 * error=扰动/kp 压不回零), 故加积分项把稳态偏角归零。 */
static float g_heading = 0.0f;           /* 当前偏航角(陀螺积分), rad, 逆时针为正 */
static float g_target_heading = 0.0f;    /* 航向保持目标角, rad */
static float g_heading_integral = 0.0f;  /* 航向积分累计 */

/* 自转中心保持(位置闭环): 纯原地旋转时锁定世界坐标, 消除轮速不对称/质心偏移导致的旋转漂移 */
static float g_hold_x = 0.0f;            /* 旋转起点世界坐标 X(锁存) */
static float g_hold_y = 0.0f;            /* 旋转起点世界坐标 Y(锁存) */

/* 指令边沿检测: 遥控任务每周期都调 set_target, 必须只在"进入"平移/纯旋转的
   瞬间锁存目标, 否则锁存值会被持续覆盖导致闭环失效 */
static bool g_prev_translating = false;  /* 上一次指令是否处于平移态 */
static bool g_prev_rotating    = false;  /* 上一次指令是否处于纯旋转态 */
static bool g_pure_rotate      = false;  /* 当前指令是否为"纯原地旋转"(无平移分量) */

/* 位置控制状态 */
static float g_pos_x = 0.0f;
static float g_pos_y = 0.0f;
static float g_pos_theta = 0.0f;

static float g_target_pos_x = 0.0f;
static float g_target_pos_y = 0.0f;
static float g_target_pos_theta = 0.0f;

static bool  g_position_ctrl_enable = false;

/* 车身速度环(外环): 目标速度 → 修正后的车身速度指令。反馈为四轮编码器换算的车身速度。
 * 横移(vy)时 vx 目标=0, 四轮负载不均会让轮速差漏出 vx 分量(斜飞), 本环负责把它压回 0;
 * 偏转(ω)则由 wz 环 + 航向保持共同抑制。之前反馈被放大10倍(未/10)时高增益会低频振荡,
 * 反馈修正正确后可恢复增益: kp=0.4 快速抑制 vx/vy 泄漏, wz 环 kp=0.5。
 * 单轮 PI 负责四轮稳态拉平, 本环只做外层快速修正, 不加积分(避免与单轮 PI 积分叠加振荡)。 */

/* 单轮速度闭环(编码器): 叠加在电机自带 FOC 速度环之上, 把四轮实际转速拉到各自目标,
 * 输出为轮速修正量(RPM)。结构: 指令 = 期望轮速(前馈) + PI(期望-实测)。
 * 反馈(0.1RPM→RPM)修正正确后, 横移斜飞/偏转的根因是"轮间负载差异 → 四轮速度不一致(稳态)",
 * 这正是本环要消除的:
 *   - kp=0.5: 比例快速响应瞬态偏差;
 *   - ki=1.0: 积分消除负载造成的稳态速度差。后轮负载大, 已由 k_motor_rpm_scale=1.25
 *     前馈粗补掉大部分, 闭环只做精调, 故 ki 不必过大——ki=2.0 时低速反馈噪声被积分
 *     累积放大 → 车身明显抖动, 降到 1.0 平滑低速。
 * 之前"一卡一卡"误归咎于 ki, 实为反馈被放大10倍所致; 反馈正确后 ki 安全。
 * 停车(死区)/换向均清零积分, 防止起步窜动与换向冲击。 */

static float clampf(float x, float min_v, float max_v)
{
	if (x < min_v)
	{
		return min_v;
	}
	if (x > max_v)
	{
		return max_v;
	}
	return x;
}

static float absf(float x)
{
	return (x >= 0.0f) ? x : -x;
}

static float wrap_pi(float a)
{
	a = fmodf(a, 2.0f * CHASSIS_PI);
	if (a >  CHASSIS_PI) { a -= 2.0f * CHASSIS_PI; }
	if (a < -CHASSIS_PI) { a += 2.0f * CHASSIS_PI; }
	return a;
}

static float pid_step(chassis_pid_t *pid, float target, float measure, float dt)
{
	float err = target - measure;
	float derivative;
	float out;

	if (dt <= 0.0f)
	{
		dt = 0.001f;
	}

	pid->integral += err * dt;
	pid->integral = clampf(pid->integral, -pid->i_limit, pid->i_limit);

	derivative = (err - pid->prev_err) / dt;
	pid->prev_err = err;

	out = pid->kp * err + pid->ki * pid->integral + pid->kd * derivative;
	return clampf(out, -pid->out_limit, pid->out_limit);
}

/* 把四轮CAN反馈经方向符号和逆解换算为车体速度；反馈符号、轮序必须与实物一致。 */
static bool read_feedback_body_velocity(float *vx, float *vy, float *wz)
{
	float w[4];
	float k = CHASSIS_HALF_LENGTH_M + CHASSIS_HALF_WIDTH_M;
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		if (g_chassis_motors[i].can_id == 0U)
		{
			*vx = 0.0f;
			*vy = 0.0f;
			*wz = 0.0f;
			return false;
		}

		/* 假设回传速度单位为 RPM。先转轮速(rad/s)，再根据左右轮方向映射。 */
		w[i] = ((float)g_chassis_motors[i].rotor_speed) * (2.0f * CHASSIS_PI / 60.0f) / CHASSIS_GEAR_RATIO;
		w[i] *= (float)k_motor_feedback_dir_sign[i];
	}

	*vx = CHASSIS_FORWARD_AXIS_SIGN * CHASSIS_WHEEL_RADIUS_M * (w[0] + w[1] + w[2] + w[3]) * 0.25f;
	*vy = CHASSIS_WHEEL_RADIUS_M * (-w[0] + w[1] + w[2] - w[3]) * 0.25f;
	*wz = CHASSIS_WHEEL_RADIUS_M * (-w[0] + w[1] - w[2] + w[3]) / (4.0f * k);
	return true;
}

/* 将车体前进/左移/逆时针速度转换为前左、前右、后左、后右轮角速度；内部沿用纵向符号修正。 */
static void body_to_wheel_omega(float vx, float vy, float wz, float wheel_omega[4])
{
	float k = CHASSIS_HALF_LENGTH_M + CHASSIS_HALF_WIDTH_M;
	float inv_r = 1.0f / CHASSIS_WHEEL_RADIUS_M;
	vx *= CHASSIS_FORWARD_AXIS_SIGN;

	/* 轮序: 前左 前右 后左 后右 */
	wheel_omega[0] = (vx - vy - k * wz) * inv_r;
	wheel_omega[1] = (vx + vy + k * wz) * inv_r;
	wheel_omega[2] = (vx + vy - k * wz) * inv_r;
	wheel_omega[3] = (vx - vy + k * wz) * inv_r;
}

static float measured_wheel_rpm(uint8_t i)
{
	/* 电机回传 rotor_speed 为电机轴 RPM(电机自身坐标系)。除以减速比得轮子 RPM,
	   再乘 feedback 方向符号统一到底盘坐标系, 与目标轮速(target)同坐标系。 */
	return ((float)g_chassis_motors[i].rotor_speed) / CHASSIS_GEAR_RATIO * (float)k_motor_feedback_dir_sign[i];
}

void chassis_get_wheel_rpm(float wheel_rpm[4])
{
	/* 供 OLED 诊断用: 返回四轮实测转速(底盘坐标系, 带符号)。轮序: 前左 前右 后左 后右。 */
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		wheel_rpm[i] = measured_wheel_rpm(i);
	}
}

void chassis_get_wheel_cmd_rpm(float wheel_rpm[4])
{
	/* 供 OLED 诊断用: 返回最近一次下发的底盘坐标系目标轮速(带符号), 与实测值对比,
	   可区分"代码没下发(目标≈0)"还是"下发了但电机不转(目标≠0、实测=0)"。 */
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		wheel_rpm[i] = g_last_cmd_wheel_rpm[i];
	}
}

/* 逐轮速度PI：在解算轮速上叠加反馈修正；这不是OPS位置环，输出可能大于原轮速目标。 */
static void apply_wheel_speed_closed_loop(float wheel_omega[4], float dt_s)
{
	uint8_t i;
	/* 记录每轮上一拍目标轮速, 检测换向(前进↔后退 / 左移↔右移)。
	   换向瞬间旧方向累积的负载补偿积分若不清零, 会反向推着轮子多转 → 车身"懵懂一震"。 */
	static float last_target_rpm[4] = {0.0f, 0.0f, 0.0f, 0.0f};

	for (i = 0; i < 4; i++)
	{
		float target_rpm = wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI);
		float meas_rpm   = measured_wheel_rpm(i);
		float corr_rpm;

		/* 目标符号翻转(乘积<0): 清零该轮积分与误差历史, 避免换向冲击 */
		if (last_target_rpm[i] * target_rpm < 0.0f)
		{
			g_pid_wheel[i].integral = 0.0f;
			g_pid_wheel[i].prev_err = 0.0f;
		}
		last_target_rpm[i] = target_rpm;

		corr_rpm = pid_step(&g_pid_wheel[i], target_rpm, meas_rpm, dt_s);
		wheel_omega[i] += corr_rpm * (2.0f * CHASSIS_PI / 60.0f);
	}
}

static void apply_wheel_speed_outlier_correction(float wheel_omega[4])
{
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		float target_rpm = wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI);
		float meas_rpm   = measured_wheel_rpm(i);
		float err        = target_rpm - meas_rpm;
		float excess     = 0.0f;

		if (err > CHASSIS_WHEEL_OUTLIER_DEADBAND_RPM)
		{
			excess = err - CHASSIS_WHEEL_OUTLIER_DEADBAND_RPM;
		}
		else if (err < -CHASSIS_WHEEL_OUTLIER_DEADBAND_RPM)
		{
			excess = err + CHASSIS_WHEEL_OUTLIER_DEADBAND_RPM;
		}

		wheel_omega[i] += CHASSIS_WHEEL_OUTLIER_KP * excess * (2.0f * CHASSIS_PI / 60.0f);
	}
}

/* 将轮角速度换成RPM并套用电机ID/安装符号，统一通过原X_V2广播协议发送。 */
static void send_wheel_rpm_broadcast(const float wheel_omega[4])
{
	uint8_t i;

	/* 记录本次计算的底盘坐标系目标轮速(RPM), 供 OLED 诊断与实测值对比 */
	for (i = 0; i < 4; i++)
	{
		g_last_cmd_wheel_rpm[i] = wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI);
	}

	/* 多机广播下发速度: 4 个电机指令先拼进 MMCL_cmd[], 再一次性 X_V2_Multi_Motor_Cmd(0x00)
	   广播出去。广播帧 ExtId 0x000-0x005 与单电机读回包 ExtId 0x100-0x400 完全不同,
	   不会同 ID 撞帧; 且广播与读在调度里分时(广播的拍不读、读的拍不广播),
	   广播的高优先级 0x000 也不会抢掉任何电机的回包。
	   注意 snF 传 false(立即执行): 传 true 是"同步运动", 电机要等触发才转。 */
	for (i = 0; i < 4; i++)
	{
		float wheel_rpm = wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI);
		float motor_rpm = wheel_rpm * k_motor_rpm_scale[i] * CHASSIS_GEAR_RATIO * (float)k_motor_cmd_dir_sign[i];
		uint8_t dir = (motor_rpm >= 0.0f) ? 0U : 1U;
		float rpm_abs = absf(motor_rpm);

		rpm_abs = clampf(rpm_abs, 0.0f, CHASSIS_XV2_MAX_RPM);

		X_V2_MMCL_Vel_Control(k_motor_ids[i], dir, CHASSIS_MOTOR_ACC_RPMPS, rpm_abs, false);
	}
	X_V2_Multi_Motor_Cmd(0x00);
}

/* 发送调度: 广播速度与读回包二选一, 绝不同拍。
   每 CHASSIS_VEL_PERIOD_MS 拍广播一次速度, 其余拍轮流读一个电机(1→2→3→4)。
   广播帧 0x000 是总线最高优先级, 若与读回包同拍会把回包抢掉; 分时后两者彻底错开。 */
static void chassis_tx_schedule(const float wheel_omega[4], bool stopped)
{
	static uint32_t last_vel_tick = 0U;
	static uint8_t rr_idx = 0U;
#if CPI_VISUAL_XY_TEST || CPI_COMPETITION_ENABLE
	static uint32_t last_read_tick;
#endif
	uint32_t now = HAL_GetTick();
#if !CPI_VISUAL_XY_TEST && !CPI_COMPETITION_ENABLE
	(void)stopped;
#endif

	if ((now - last_vel_tick) >= CHASSIS_VEL_PERIOD_MS)
	{
		last_vel_tick = now;
		send_wheel_rpm_broadcast(wheel_omega);
	}
	else
	{
#if CPI_COMPETITION_ENABLE
        /* Only optional wheel reads yield. Keep every velocity/stop
         * broadcast, and restore normal polling on the first correction. */
        if (stopped) {
            uint32_t gap=now-last_read_tick;
            uint32_t age=now-g_id5_service_tick;
            if (gap<10U || (gap<16U && (age<3U || (age>=8U && age<12U)))) return;
        }
        last_read_tick=now;
#elif CPI_VISUAL_XY_TEST
		/* Only thin wheel telemetry while KEY Y owns a stationary base.
		 * Prefer the middle of Task06's 10 ms period. Bound deferral under
		 * jitter and never defer a zero-speed broadcast or a moving update. */
		if (stopped && g_visual_y_supervised && g_visual_y_motion_gate)
		{
			uint32_t age = now - g_visual_y.service_tick;
			uint32_t gap = now - last_read_tick;
			if (age < CPI_VISUAL_XY_SERVICE_TIMEOUT_MS &&
			    (gap < CHASSIS_VEL_PERIOD_MS ||
			     (gap < 16U && (age < 3U || age > 7U))))
				return;
		}
		last_read_tick = now;
#endif
		X_V2_Read_Sys_Params(k_motor_ids[rr_idx], S_VEL);
		rr_idx = (rr_idx + 1U) & 3U;
	}
}

void chassis_init(void)
{
	uint8_t i;

	g_target_vx = 0.0f;
	g_target_vy = 0.0f;
	g_target_wz = 0.0f;

	/* 给 CAN 总线一点时间完成初始化和同步，防止使能指令在总线未就绪时丢失 */
#ifdef CMSIS_OS2_H_
	osDelay(CHASSIS_INIT_WAIT_MS);
#else
	HAL_Delay(CHASSIS_INIT_WAIT_MS);
#endif

	for (i = 0; i < 4; i++)
	{
		X_V2_En_Control(k_motor_ids[i], true, false);
		/* 确保闭环 FOC 模式(0=开环步进, 1=闭环FOC)。开环模式下电机无速度/扭矩闭环,
		   负载稍重就丢步卡顿, 且 FOC_mA 电流上限也不生效。svF=false 不写 Flash。 */
		X_V2_Modify_Ctrl_Mode(k_motor_ids[i], false, true);
		/* 提高闭环模式最大电流(扭矩上限), 否则负载稍重就"带不动"。
		   svF=false 不写入电机 Flash, 每次上电由本函数重新下发。 */
		X_V2_Modify_FOC_mA(k_motor_ids[i], false, CHASSIS_MOTOR_MAX_CURRENT_MA);
	}
	g_motor_enabled = true;
}

/* 选择外部定位控制：OPS负责位置及航向修正，绕开旧航向保持/自转中心保持分支；不更换底层轮速控制。 */
void chassis_set_external_pose_control(bool enable)
{
    g_external_pose_control = enable;
    g_heading_integral = 0.0f;
}

void chassis_set_gyro_yaw_enable(bool enable)
{
    g_gyro_yaw_enable = enable;
}

void chassis_set_heading_hold_gain(float kp)
{
    g_heading_kp = absf(kp);
}

/* 只更新实测航向，起步目标由set_target的平移边沿锁存，不能每帧覆盖目标。 */
void chassis_set_heading_feedback(float yaw_rad, uint32_t tick, uint8_t valid)
{
    g_external_heading_enable = true;
    g_external_heading_valid = (valid != 0U);
    g_external_heading_tick = tick;
    if (g_external_heading_valid) g_heading = wrap_pi(yaw_rad);
}

void chassis_set_heading_hold_limit(float max_wz_radps)
{
    g_heading_wz_limit = absf(max_wz_radps);
}

void chassis_set_rotation_hold_gain(float kp)
{
    g_pos_hold_kp = absf(kp);
}

/* 遥控和OPS共用的速度入口：vx为当前车头前方，vy为当前车体左方(m/s)，wz为逆时针(rad/s)。
 * 这里只记录目标及控制状态，需由底盘任务周期调用chassis_update才会下发电机。 */
void chassis_set_target(float vx_mps, float vy_mps, float wz_radps)
{
	bool translating;

	g_target_vx = clampf(vx_mps, -g_max_vx, g_max_vx);
	g_target_vy = clampf(vy_mps, -g_max_vy, g_max_vy);
	g_target_wz = clampf(wz_radps, -g_max_wz, g_max_wz);

	/* 平移: 有前后/左右分量且几乎不自转；纯旋转: 只有自转分量, 无平移分量。
	   区分二者, 避免"边转边平移"时误触发航向保持或自转中心保持。 */
	translating    = (absf(g_target_wz) < CHASSIS_MOTION_DEADBAND) &&
	                 (absf(g_target_vx) > CHASSIS_MOTION_DEADBAND || absf(g_target_vy) > CHASSIS_MOTION_DEADBAND);
	g_pure_rotate  = (absf(g_target_wz) >= CHASSIS_MOTION_DEADBAND) &&
	                 (absf(g_target_vx) < CHASSIS_MOTION_DEADBAND) && (absf(g_target_vy) < CHASSIS_MOTION_DEADBAND);

	/* 航向保持: 仅在"进入平移"的瞬间锁存当前航向(边沿触发)。
	   原先每次调用都覆盖 g_target_heading, 使航向误差恒为0, 航向保持实际失效。
	   进入平移瞬间同时清零航向积分, 避免上个运动态残留的积分在本次平移方向不对 → 冲击。 */
	if (translating && !g_prev_translating)
	{
		g_target_heading = g_heading;
		g_heading_integral = 0.0f;
	}
	g_prev_translating = translating;

	/* 自转中心保持: 仅在"进入纯旋转"的瞬间锁存当前世界坐标 */
	if (g_pure_rotate && !g_prev_rotating)
	{
		g_hold_x = g_pos_x;
		g_hold_y = g_pos_y;
	}
	g_prev_rotating = g_pure_rotate;
}

void chassis_set_max_motion(float max_vx_mps, float max_vy_mps, float max_wz_radps, float max_wheel_rpm)
{
	g_max_vx = absf(max_vx_mps);
	g_max_vy = absf(max_vy_mps);
	g_max_wz = absf(max_wz_radps);
	g_max_wheel_rpm = absf(max_wheel_rpm);
}

void chassis_set_pid_enable(bool enable)
{
	g_pid_enable = enable;
}

void chassis_set_pid_gains(const chassis_pid_gain_t *vx_gain, const chassis_pid_gain_t *vy_gain, const chassis_pid_gain_t *wz_gain)
{
	if (vx_gain != 0)
	{
		g_pid_vx.kp = vx_gain->kp;
		g_pid_vx.ki = vx_gain->ki;
		g_pid_vx.kd = vx_gain->kd;
		g_pid_vx.i_limit = absf(vx_gain->i_limit);
		g_pid_vx.out_limit = absf(vx_gain->out_limit);
	}

	if (vy_gain != 0)
	{
		g_pid_vy.kp = vy_gain->kp;
		g_pid_vy.ki = vy_gain->ki;
		g_pid_vy.kd = vy_gain->kd;
		g_pid_vy.i_limit = absf(vy_gain->i_limit);
		g_pid_vy.out_limit = absf(vy_gain->out_limit);
	}

	if (wz_gain != 0)
	{
		g_pid_wz.kp = wz_gain->kp;
		g_pid_wz.ki = wz_gain->ki;
		g_pid_wz.kd = wz_gain->kd;
		g_pid_wz.i_limit = absf(wz_gain->i_limit);
		g_pid_wz.out_limit = absf(wz_gain->out_limit);
	}
}

void chassis_set_wheel_pid_gains(const chassis_pid_gain_t *gain)
{
	uint8_t i;

	if (gain == 0)
	{
		return;
	}

	for (i = 0; i < 4; i++)
	{
		g_pid_wheel[i].kp = gain->kp;
		g_pid_wheel[i].ki = gain->ki;
		g_pid_wheel[i].kd = gain->kd;
		g_pid_wheel[i].i_limit = absf(gain->i_limit);
		g_pid_wheel[i].out_limit = absf(gain->out_limit);
	}
}

/* 底盘周期执行入口：读取反馈、按当前模式做速度修正，再做麦轮解算、单轮PI及CAN发送。
 * OPS模式还检查导航运行许可；保留现有偏航处理和控制参数。 */
void chassis_update(float dt_s)
{
	float vx_meas = 0.0f;
	float vy_meas = 0.0f;
	float wz_meas = 0.0f;
	float vx_cmd = g_target_vx;
	float vy_cmd = g_target_vy;
	float wz_cmd = g_target_wz;
	float gyro_wz;
	float wz_target;
	float wheel_omega[4];
	bool feedback_ok;
	float max_cmd_rpm;
	uint8_t i;

#if CPI_OPS_NAV_ENABLE
	/* Fail closed even if the navigation task stalls or a UART error occurs.
	   This is a zero-only guard inside the existing motor task, not a second planner. */
	if (g_external_pose_control && !ops_nav_motion_permitted(HAL_GetTick()))
	{
		g_target_vx = g_target_vy = g_target_wz = 0.0f;
		vx_cmd = vy_cmd = wz_cmd = 0.0f;
	}
#endif

	/* 外部航向过期或接收无效时，只归零目标；不启用BMI088，不自动产生新运动。 */
	if (g_external_heading_enable && (!g_external_heading_valid ||
	    (uint32_t)(HAL_GetTick() - g_external_heading_tick) > CHASSIS_HEADING_TIMEOUT_MS))
	{
		g_target_vx = g_target_vy = g_target_wz = 0.0f;
		vx_cmd = vy_cmd = wz_cmd = 0.0f;
	}

	/* 即使目标任务延迟，电机更新服务也在到时/撤销后归零；不在此产生非零目标。 */
	if (g_chassis_timed_state == CHASSIS_TIMED_RUNNING &&
	    (!g_external_heading_valid || !g_external_heading_enable ||
	     (uint32_t)(HAL_GetTick() - g_external_heading_tick) > CHASSIS_HEADING_TIMEOUT_MS))
	{
		g_chassis_timed_state = CHASSIS_TIMED_ABORTED;
		timed_stop_pending = true;
	}
	if (g_chassis_timed_state == CHASSIS_TIMED_RUNNING &&
	    (uint32_t)(HAL_GetTick() - timed_started_at) >= timed_duration_ms)
	{
		g_chassis_timed_state = CHASSIS_TIMED_DONE;
		timed_stop_pending = true;
	}
	if (timed_stop_pending)
	{
		timed_stop_pending = false;
		g_target_vx = g_target_vy = g_target_wz = 0.0f;
		vx_cmd = vy_cmd = wz_cmd = 0.0f;
	}

	if (g_tower_mode_active)
	{
		/* 塔吊模式: 底盘任务完全不碰 CAN(回包轮询+轮速指令), 让 TOWER_Task 独占总线 */
		return;
	}

	if (!g_motor_enabled)
	{
		/* 电机失能时仅尝试重新使能（不阻塞），
		   完整初始化 (含 500ms 延时等 CAN 稳定) 已在 Chassis_Task 启动时完成 */
		uint8_t i;
		for (i = 0; i < 4; i++)
		{
			X_V2_En_Control(k_motor_ids[i], true, false);
		}
		g_motor_enabled = true;
	}

	/* 读回包请求已在 chassis_tx_schedule 里轮流下发(1→2→3→4), 这里只从缓存取值。
	   若四轮连读, 电机1/2的高优先级回包(0x100/0x200)会抢占电机3/4的(0x300/0x400),
	   且电机丢仲裁后不重发 → 3/4 反馈丢失; 所以一次只读一个、且与广播速度分时。 */
	feedback_ok = read_feedback_body_velocity(&vx_meas, &vy_meas, &wz_meas);

	/* 陀螺仪偏航角积分(逆时针为正) */
	gyro_wz = 0.0f;
	if (!g_external_pose_control && g_gyro_yaw_enable)
	{
		gyro_wz = CHASSIS_GYRO_WZ_SIGN * g_imu_gyro[2];
		g_heading = wrap_pi(g_heading + gyro_wz * dt_s);
	}

	/* 里程计: 用陀螺航向 + 编码器机体系速度积分世界坐标, 供自转中心保持使用 */
	if (!g_external_pose_control && feedback_ok)
	{
		float cos_t = cosf(g_heading);
		float sin_t = sinf(g_heading);
		g_pos_x += (vx_meas * cos_t - vy_meas * sin_t) * dt_s;
		g_pos_y += (vx_meas * sin_t + vy_meas * cos_t) * dt_s;
	}

	/* 停止死区: 目标速度全为 0 时彻底停车, 跳过航向保持和 PID,
	   避免陀螺零偏导致车停住后仍缓慢自转/蠕动 */
	if (absf(g_target_vx) < CHASSIS_MOTION_DEADBAND && absf(g_target_vy) < CHASSIS_MOTION_DEADBAND && absf(g_target_wz) < CHASSIS_MOTION_DEADBAND)
	{
		/* 停车时清零单轮 PI 积分: 防止横移/直行积累的积分残余, 在下次起步瞬间
		   推着某个轮子多转(停车不彻底/起步窜)。航向积分同理清零。 */
		for (i = 0; i < 4; i++)
		{
			g_pid_wheel[i].integral = 0.0f;
			g_pid_wheel[i].prev_err = 0.0f;
		}
		g_heading_integral = 0.0f;
		body_to_wheel_omega(0.0f, 0.0f, 0.0f, wheel_omega);
		chassis_tx_schedule(wheel_omega, true);
		return;
	}

	/* wz 目标: 直线/平移(wz≈0)时用航向保持(角度闭环), 旋转时用原始目标 */
	wz_target = g_target_wz;
	if (!g_external_pose_control && (g_gyro_yaw_enable || g_external_heading_enable) && absf(g_target_wz) < CHASSIS_MOTION_DEADBAND)
	{
		/* BMI088模式用积分航向；直接测试用OPS/HWT101实测航向。
		 * 目标只在起步锁存；纠偏受g_heading_wz_limit限制，测试为0.1rad/s。 */
		float heading_err = wrap_pi(g_target_heading - g_heading);
		g_heading_integral = clampf(g_heading_integral + heading_err * dt_s,
		                            -g_heading_i_limit, g_heading_i_limit);
		wz_target = clampf(g_heading_kp * heading_err + g_heading_ki * g_heading_integral,
		                   -g_heading_wz_limit, g_heading_wz_limit);
	}
	else if (absf(g_target_wz) >= CHASSIS_MOTION_DEADBAND)
	{
		/* 纯旋转/复合旋转态: 航向保持不介入, 清空其积分, 避免切回平移时残留冲击 */
		g_heading_integral = 0.0f;
	}

	if (g_pid_enable && feedback_ok)
	{
		vx_cmd += pid_step(&g_pid_vx, g_target_vx, vx_meas, dt_s);
		vy_cmd += pid_step(&g_pid_vy, g_target_vy, vy_meas, dt_s);
		/* wz 反馈: 陀螺仪测真实角速度(能感知打滑导致的偏航), 否则退回编码器 */
		if (!g_external_pose_control && g_gyro_yaw_enable)
		{
			wz_cmd = wz_target + pid_step(&g_pid_wz, wz_target, gyro_wz, dt_s);
		}
		else
		{
			wz_cmd = wz_target + pid_step(&g_pid_wz, wz_target, wz_meas, dt_s);
		}
	}
	else
	{
		wz_cmd = wz_target;
	}

	/* 自转中心保持: 纯原地旋转时锁定世界坐标(起点在 set_target 锁存),
	   用陀螺航向把位置误差转到机体系后补偿平移, 消除"打着转飘移" */
	if (!g_external_pose_control && g_gyro_yaw_enable && feedback_ok && g_pure_rotate)
	{
		float ex = g_hold_x - g_pos_x;
		float ey = g_hold_y - g_pos_y;
		if (absf(ex) > CHASSIS_HOLD_POS_DEADZONE || absf(ey) > CHASSIS_HOLD_POS_DEADZONE)
		{
			float cos_t = cosf(g_heading);
			float sin_t = sinf(g_heading);
			vx_cmd += g_pos_hold_kp * ( ex * cos_t + ey * sin_t);
			vy_cmd += g_pos_hold_kp * (-ex * sin_t + ey * cos_t);
		}
	}

	vx_cmd = clampf(vx_cmd, -g_max_vx, g_max_vx);
	vy_cmd = clampf(vy_cmd, -g_max_vy, g_max_vy);
	wz_cmd = clampf(wz_cmd, -g_max_wz, g_max_wz);

	/* 角速度反馈环还会叠加修正，平移时再次限制最终角速。 */
	if (!g_external_pose_control && (g_gyro_yaw_enable || g_external_heading_enable) && absf(g_target_wz) < CHASSIS_MOTION_DEADBAND)
	{
		wz_cmd = clampf(wz_cmd, -g_heading_wz_limit, g_heading_wz_limit);
	}

	body_to_wheel_omega(vx_cmd, vy_cmd, wz_cmd, wheel_omega);

	/* 单轮速度闭环(编码器): 每轮独立跟踪期望转速, 使四轮等速(直线时不走斜) */
	if (g_pid_enable && feedback_ok)
	{
		apply_wheel_speed_closed_loop(wheel_omega, dt_s);
		apply_wheel_speed_outlier_correction(wheel_omega);
	}

	max_cmd_rpm = 0.0f;
	for (i = 0; i < 4; i++)
	{
		float rpm = absf(wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI) * CHASSIS_GEAR_RATIO);
		if (rpm > max_cmd_rpm)
		{
			max_cmd_rpm = rpm;
		}
	}
	if (max_cmd_rpm > g_max_wheel_rpm && max_cmd_rpm > 1e-6f)
	{
		float scale = g_max_wheel_rpm / max_cmd_rpm;
		for (i = 0; i < 4; i++)
		{
			wheel_omega[i] *= scale;
		}
	}

	chassis_tx_schedule(wheel_omega, false);
}

void chassis_stop(void)
{
	chassis_set_target(0.0f, 0.0f, 0.0f);
	X_V2_Stop_Now(1, true);//
	chassis_update(CHASSIS_STOP_DT_S);
}

/* ── 便捷运动控制 ────────────────────────────────── */
/* 便捷前进入口：封装chassis_set_target，不自带定时、位置到位判断或独立导航任务。 */
void chassis_forward(float speed_mps)
{
	chassis_set_target(speed_mps, 0.0f, 0.0f);
}

void chassis_backward(float speed_mps)
{
	chassis_set_target(-speed_mps, 0.0f, 0.0f);
}

/* 便捷左移入口：封装车体系vy，不等同于OPS世界X轴；转向后两者需坐标转换。 */
void chassis_move_left(float speed_mps)
{
	chassis_set_target(0.0f, speed_mps, 0.0f);
}

void chassis_move_right(float speed_mps)
{
	chassis_set_target(0.0f, -speed_mps, 0.0f);
}

/* 提交一次四向动作；IRQ短临界区也支持main在调度器启动前登记。 */
static bool chassis_submit_timed(timed_direction_t direction, float speed, uint32_t duration_ms)
{
    uint32_t irq;
    bool accepted = false;
    float max_speed = (direction == TIMED_FORWARD || direction == TIMED_BACKWARD) ? g_max_vx : g_max_vy;
    if (!(speed > 0.0f) || speed > max_speed || duration_ms == 0U ||
        duration_ms > CHASSIS_TIMED_MAX_DURATION_MS) return false;
    irq = __get_PRIMASK();
    __disable_irq();
    if (g_chassis_timed_state != CHASSIS_TIMED_WAITING && g_chassis_timed_state != CHASSIS_TIMED_RUNNING)
    {
        timed_direction = direction;
        timed_speed_mps = speed;
        timed_duration_ms = duration_ms;
        __DMB();
        g_chassis_timed_state = CHASSIS_TIMED_WAITING;
        accepted = true;
    }
    __set_PRIMASK(irq);
    return accepted;
}

bool chassis_forward_for(float speed_mps, uint32_t duration_ms)
{
    return chassis_submit_timed(TIMED_FORWARD, speed_mps, duration_ms);
}
bool chassis_backward_for(float speed_mps, uint32_t duration_ms)
{
    return chassis_submit_timed(TIMED_BACKWARD, speed_mps, duration_ms);
}
bool chassis_left_for(float speed_mps, uint32_t duration_ms)
{
    return chassis_submit_timed(TIMED_LEFT, speed_mps, duration_ms);
}
bool chassis_right_for(float speed_mps, uint32_t duration_ms)
{
    return chassis_submit_timed(TIMED_RIGHT, speed_mps, duration_ms);
}

void chassis_timed_cancel(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (g_chassis_timed_state == CHASSIS_TIMED_WAITING || g_chassis_timed_state == CHASSIS_TIMED_RUNNING)
    {
        g_chassis_timed_state = CHASSIS_TIMED_ABORTED;
        timed_stop_pending = true;
    }
    __set_PRIMASK(irq);
}

/* 单任务周期服务：等ready/新鲜航向、起步锁定航向、维持方向、到时或失联归零。 */
void chassis_timed_poll(uint32_t now, uint8_t ready)
{
    bool heading_fresh;
    if (g_chassis_timed_state == CHASSIS_TIMED_IDLE) return;
    heading_fresh = g_external_heading_enable && g_external_heading_valid &&
        (uint32_t)(now - g_external_heading_tick) <= CHASSIS_HEADING_TIMEOUT_MS;
    if (!ready || !heading_fresh)
    {
        if (g_chassis_timed_state == CHASSIS_TIMED_RUNNING) g_chassis_timed_state = CHASSIS_TIMED_ABORTED;
        chassis_set_target(0.0f, 0.0f, 0.0f);
        return;
    }
    if (g_chassis_timed_state == CHASSIS_TIMED_WAITING)
    {
        /* 先清平移边沿，确保连续两次提交也只锁定本次起步航向。 */
        chassis_set_target(0.0f, 0.0f, 0.0f);
        timed_stop_pending = false;
        chassis_set_external_pose_control(false);
        chassis_set_gyro_yaw_enable(false);
        chassis_set_heading_hold_limit(CHASSIS_TIMED_HEADING_WZ_LIMIT_RADPS);
        timed_started_at = now;
        g_chassis_timed_state = CHASSIS_TIMED_RUNNING;
    }
    if (g_chassis_timed_state == CHASSIS_TIMED_RUNNING &&
        (uint32_t)(now - timed_started_at) >= timed_duration_ms)
        g_chassis_timed_state = CHASSIS_TIMED_DONE;
    if (g_chassis_timed_state != CHASSIS_TIMED_RUNNING)
    {
        chassis_set_target(0.0f, 0.0f, 0.0f);
        return;
    }
    switch (timed_direction)
    {
        case TIMED_FORWARD: chassis_forward(timed_speed_mps); break;
        case TIMED_BACKWARD: chassis_backward(timed_speed_mps); break;
        case TIMED_LEFT: chassis_move_left(timed_speed_mps); break;
        case TIMED_RIGHT: chassis_move_right(timed_speed_mps); break;
        default: chassis_set_target(0.0f, 0.0f, 0.0f); g_chassis_timed_state = CHASSIS_TIMED_ABORTED; break;
    }
}

void chassis_turn(float radps)
{
	chassis_set_target(0.0f, 0.0f, radps);
}

void chassis_move_to(float x_m, float y_m, float theta_rad)
{
	g_target_pos_x = x_m;
	g_target_pos_y = y_m;
	g_target_pos_theta = theta_rad;
}

void chassis_position_reset(float x_m, float y_m, float theta_rad)
{
	g_pos_x = x_m;
	g_pos_y = y_m;
	g_pos_theta = theta_rad;
}

bool chassis_position_reached(float xy_tol_m, float theta_tol_rad)
{
	float ex = g_target_pos_x - g_pos_x;
	float ey = g_target_pos_y - g_pos_y;
	float et = wrap_pi(g_target_pos_theta - g_pos_theta);
	return ((ex * ex + ey * ey) <= (xy_tol_m * xy_tol_m)) && (absf(et) <= theta_tol_rad);
}

void chassis_get_position(float *x_m, float *y_m, float *theta_rad)
{
	*x_m      = g_pos_x;
	*y_m      = g_pos_y;
	*theta_rad = g_pos_theta;
}

void chassis_set_position_gains(float kp_xy, float kp_theta)
{
	g_pos_kp_xy    = absf(kp_xy);
	g_pos_kp_theta = absf(kp_theta);
}

/*
 * 位置控制更新函数——在位置模式下用此函数替代 chassis_update() 周期调用。
 *
 * 控制结构：
 *   外环  位置 P 控制器：世界系位置误差 → 机体系目标速度
 *   内环  速度 PID（复用 g_pid_vx/vy/wz）：目标速度 → 轮速指令
 *   里程计：用编码器反馈积分更新位姿估计（无反馈时冻结积分）
 *
 * 典型用法：
 *   chassis_position_reset(0, 0, 0);
 *   chassis_move_to(1.0f, 0.0f, 0.0f);
 *   while (!chassis_position_reached(0.03f, 0.05f))
 *       chassis_position_update(0.002f);
 */
/* 旧的底盘内部里程计位置环；与基于g_ops_pose的OPS导航是两条不同的位置控制路径。 */
void chassis_position_update(float dt_s)
{
	float vx_meas = 0.0f;
	float vy_meas = 0.0f;
	float wz_meas = 0.0f;
	float vx_cmd;
	float vy_cmd;
	float wz_cmd;
	float wheel_omega[4];
	bool  feedback_ok;
	float cos_t;
	float sin_t;
	float max_cmd_rpm;
	uint8_t i;

	if (!g_motor_enabled)
	{
		/* 电机失能时仅尝试重新使能（不阻塞），
		   完整初始化 (含 500ms 延时等 CAN 稳定) 已在 Chassis_Task 启动时完成 */
		uint8_t i;
		for (i = 0; i < 4; i++)
		{
			X_V2_En_Control(k_motor_ids[i], true, false);
		}
		g_motor_enabled = true;
	}

	/* 每拍请求四个电机速度回包(不再轮流), 保证位置模式下单轮速度闭环同样有实时反馈。 */
	X_V2_Read_Sys_Params(k_motor_ids[0], S_VEL);
	X_V2_Read_Sys_Params(k_motor_ids[1], S_VEL);
	X_V2_Read_Sys_Params(k_motor_ids[2], S_VEL);
	X_V2_Read_Sys_Params(k_motor_ids[3], S_VEL);

	feedback_ok = read_feedback_body_velocity(&vx_meas, &vy_meas, &wz_meas);

	/* 里程计：有反馈则积分测量速度，无反馈则冻结位姿。 */
	if (feedback_ok)
	{
		g_pos_theta = wrap_pi(g_pos_theta + wz_meas * dt_s);
		cos_t = cosf(g_pos_theta);
		sin_t = sinf(g_pos_theta);
		g_pos_x += (vx_meas * cos_t - vy_meas * sin_t) * dt_s;
		g_pos_y += (vx_meas * sin_t + vy_meas * cos_t) * dt_s;
	}

	/* 外环：位置 P 控制器，世界系误差变换到机体系后乘增益得目标速度。 */
	{
		float ex = g_target_pos_x - g_pos_x;
		float ey = g_target_pos_y - g_pos_y;
		float et = wrap_pi(g_target_pos_theta - g_pos_theta);

		cos_t = cosf(g_pos_theta);
		sin_t = sinf(g_pos_theta);

		vx_cmd = clampf(g_pos_kp_xy * ( ex * cos_t + ey * sin_t), -g_max_vx, g_max_vx);
		vy_cmd = clampf(g_pos_kp_xy * (-ex * sin_t + ey * cos_t), -g_max_vy, g_max_vy);
		wz_cmd = clampf(g_pos_kp_theta * et,                       -g_max_wz, g_max_wz);
	}

	/* 内环：速度 PID 修正（外环输出即为内环目标）。 */
	if (g_pid_enable && feedback_ok)
	{
		vx_cmd += pid_step(&g_pid_vx, vx_cmd, vx_meas, dt_s);
		vy_cmd += pid_step(&g_pid_vy, vy_cmd, vy_meas, dt_s);
		wz_cmd += pid_step(&g_pid_wz, wz_cmd, wz_meas, dt_s);
	}

	vx_cmd = clampf(vx_cmd, -g_max_vx, g_max_vx);
	vy_cmd = clampf(vy_cmd, -g_max_vy, g_max_vy);
	wz_cmd = clampf(wz_cmd, -g_max_wz, g_max_wz);

	body_to_wheel_omega(vx_cmd, vy_cmd, wz_cmd, wheel_omega);

	/* 单轮速度闭环(编码器): 每轮独立跟踪期望转速, 使四轮等速(直线时不走斜) */
	if (g_pid_enable && feedback_ok)
	{
		apply_wheel_speed_closed_loop(wheel_omega, dt_s);
		apply_wheel_speed_outlier_correction(wheel_omega);
	}

	max_cmd_rpm = 0.0f;
	for (i = 0; i < 4; i++)
	{
		float rpm = absf(wheel_omega[i] * 60.0f / (2.0f * CHASSIS_PI) * CHASSIS_GEAR_RATIO);
		if (rpm > max_cmd_rpm)
		{
			max_cmd_rpm = rpm;
		}
	}
	if (max_cmd_rpm > g_max_wheel_rpm && max_cmd_rpm > 1e-6f)
	{
		float scale = g_max_wheel_rpm / max_cmd_rpm;
		for (i = 0; i < 4; i++)
		{
			wheel_omega[i] *= scale;
		}
	}

	send_wheel_rpm_broadcast(wheel_omega);
}
