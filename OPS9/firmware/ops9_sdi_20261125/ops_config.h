/* 实际编译参数见下方宏定义；运行调用参数及默认值在对应.c文件顶部。 */
#ifndef OPS_CONFIG_H
#define OPS_CONFIG_H
/* PD-1503-SDI x1: one rising edge is one count. No AB x4 multiplier. */
#define OPS_PPR_X 1024u /* X上升沿计数/圈，x1而非AB四倍频 */
#define OPS_PPR_Y 1024u /* Y上升沿计数/圈，x1 */
#define OPS_DIAMETER_X_MM 58.0f /* X测量轮有效直径，mm，需实测标定 */
#define OPS_DIAMETER_Y_MM 58.0f /* Y测量轮有效直径，mm，需实测标定 */
#define OPS_SIGN_X 1 /* X计数方向，±1 */
#define OPS_SIGN_Y 1 /* Y计数方向，±1 */
#define OPS_IMU_SIGN 1 /* 航向方向，±1，当前逆时针为正 */
/* User bench/vehicle observation 2026-11-28: +Y forward, +X left,
   physical CCW yaw positive. XY mathematical rotation therefore uses -yaw.
   Preserve measured encoder signs/axis assignment at zero heading. */
#define OPS_YAW_TO_XY_SIGN (-1.0f) /* 当前坐标的yaw至XY旋转符号 */
/* Current installation: PCB X encoder measures lateral +X (left);
   PCB Y encoder measures longitudinal +Y (forward). Supersedes old mode 2. */
#define OPS_AXIS_X_DEG 0.0f /* X轮测量方向角，度，当前横向 */
#define OPS_AXIS_Y_DEG 90.0f /* Y轮测量方向角，度，当前前后 */
/* Wheel contact coordinates relative to the chosen robot reference, mm.
   Defaults describe the intersection of the two rolling-direction lines,
   NOT a measured chassis centre. Set these for rotation about chassis centre. */
#define OPS_WHEEL_X_RX_MM 0.0f /* X轮接地点相对参考点X，mm，需标定 */
#define OPS_WHEEL_X_RY_MM 0.0f /* X轮接地点相对参考点Y，mm，需标定 */
#define OPS_WHEEL_Y_RX_MM 0.0f /* Y轮接地点相对参考点X，mm，需标定 */
#define OPS_WHEEL_Y_RY_MM 0.0f /* Y轮接地点相对参考点Y，mm，需标定 */
#define OPS_IMU_TIMEOUT_MS 300u /* IMU失联时间，ms */
#define OPS_POSE_PERIOD_MS 10u /* 解算调度周期，ms，另需新IMU帧 */
#define OPS_REPORT_PERIOD_MS 100u /* 文本回报周期，ms */
#define OPS_BINARY_PERIOD_MS 10u /* 二进制最小发送间隔，ms，另需新IMU帧 */
/* Protective operating envelope, NOT a measured MCU performance claim. */
#define OPS_MAX_STEP_HZ_PER_AXIS 25000u /* 单轴保护频率，Hz，非实测性能承诺 */
#define OPS_COUNTER_TOLERANCE 3 /* EXTI/定时器容许差异，count */
#define OPS_COUNTER_MISMATCH_SAMPLES 5u /* 连续不符样本数 */
#ifndef OPS_DEBUG
#define OPS_DEBUG 0 /* 由debug/product构建覆盖为1/0 */
#endif
#endif
