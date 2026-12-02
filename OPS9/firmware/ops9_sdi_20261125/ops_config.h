/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * OPS_PPR_X/Y：STEP上升沿计数/圈，当前1024(x1)，不是AB四倍频；OPS_DIAMETER_X/Y_MM：有效测量轮直径(mm)，需实物标定。
 * OPS_SIGN_X/Y：编码器计数方向±1；OPS_IMU_SIGN：物理航向方向±1；前进+Y、右移-X、逆时针yaw增大，按实际安装统一标定。
 * OPS_AXIS_X/Y_DEG：测量滚动方向在机体XY中的夹角(度)；OPS_YAW_TO_XY_SIGN：航向转XY的符号，不能只按接口名称改交叉映射。
 * OPS_WHEEL_X_RX/RY_MM、OPS_WHEEL_Y_RX/RY_MM：各接地点相对参考点的坐标(mm)，旋转补偿依赖实测，0不是精度保证。
 * OPS_IMU_TIMEOUT_MS：IMU过期时间；OPS_POSE_PERIOD_MS：解算调度间隔；OPS_REPORT_PERIOD_MS：文本回报周期；OPS_BINARY_PERIOD_MS：二进制最小间隔(均ms)。
 * 解算/发送还要求新IMU帧，缩短周期不能超过有效航向更新率。对外位置m、yaw rad，内部位置mm。
 * OPS_MAX_STEP_HZ_PER_AXIS：单轴保护频率(Hz)，不是已验证最高性能；OPS_COUNTER_TOLERANCE：EXTI/定时器差异容许计数。
 * OPS_COUNTER_MISMATCH_SAMPLES：连续不符样本数；OPS_DEBUG由构建debug/product覆盖(1/0)，决定默认文本/二进制及调试功能。
 */
#ifndef OPS_CONFIG_H
#define OPS_CONFIG_H
/* PD-1503-SDI x1: one rising edge is one count. No AB x4 multiplier. */
#define OPS_PPR_X 1024u
#define OPS_PPR_Y 1024u
#define OPS_DIAMETER_X_MM 58.0f
#define OPS_DIAMETER_Y_MM 58.0f
#define OPS_SIGN_X 1
#define OPS_SIGN_Y 1
#define OPS_IMU_SIGN 1
/* User bench/vehicle observation 2026-11-28: +Y forward, +X left,
   physical CCW yaw positive. XY mathematical rotation therefore uses -yaw.
   Preserve measured encoder signs/axis assignment at zero heading. */
#define OPS_YAW_TO_XY_SIGN (-1.0f)
/* Current installation: PCB X encoder measures lateral +X (left);
   PCB Y encoder measures longitudinal +Y (forward). Supersedes old mode 2. */
#define OPS_AXIS_X_DEG 0.0f
#define OPS_AXIS_Y_DEG 90.0f
/* Wheel contact coordinates relative to the chosen robot reference, mm.
   Defaults describe the intersection of the two rolling-direction lines,
   NOT a measured chassis centre. Set these for rotation about chassis centre. */
#define OPS_WHEEL_X_RX_MM 0.0f
#define OPS_WHEEL_X_RY_MM 0.0f
#define OPS_WHEEL_Y_RX_MM 0.0f
#define OPS_WHEEL_Y_RY_MM 0.0f
#define OPS_IMU_TIMEOUT_MS 300u
#define OPS_POSE_PERIOD_MS 10u
#define OPS_REPORT_PERIOD_MS 100u
#define OPS_BINARY_PERIOD_MS 10u
/* Protective operating envelope, NOT a measured MCU performance claim. */
#define OPS_MAX_STEP_HZ_PER_AXIS 25000u
#define OPS_COUNTER_TOLERANCE 3
#define OPS_COUNTER_MISMATCH_SAMPLES 5u
#ifndef OPS_DEBUG
#define OPS_DEBUG 0
#endif
#endif
