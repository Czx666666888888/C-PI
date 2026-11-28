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
