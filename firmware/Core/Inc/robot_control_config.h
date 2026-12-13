/* 实际编译参数见下方宏定义；运行调用参数及默认值在对应.c文件顶部。 */
#ifndef ROBOT_CONTROL_CONFIG_H
#define ROBOT_CONTROL_CONFIG_H
/* KEY default: SG90 only. Turn off the servo test before selecting ID5/ID6 or XY.
 * Competition, when explicitly enabled, takes priority over every test. */
#ifndef CPI_SG90_POSITION_TEST
#define CPI_SG90_POSITION_TEST 1
#endif
#define CPI_SG90_TEST_DEG (+80)
#ifndef CPI_ID5_POSITION_TEST
#define CPI_ID5_POSITION_TEST 0
#endif
#include "id5_teach.h"
/* SG90 has no position feedback. Test only, until grip_settle_ms is taught. */
#define CPI_ID5_GRIP_WAIT_MS 500U
#ifndef CPI_ID6_POSITION_TEST
#define CPI_ID6_POSITION_TEST 0
#endif
#define CPI_ID6_TARGET_DEG 720.0f /* signed motor degrees relative to stationary KEY start */
#ifndef CPI_COMPETITION_ENABLE
#define CPI_COMPETITION_ENABLE 0
#endif
/* Current physical Pi link: GPIO UART -> C-board USART6, 115200 8N1.
 * 0 selects the previous USB CDC backend. USART1 remains OPS-only. */
#ifndef CPI_PI_UART6_ENABLE
#define CPI_PI_UART6_ENABLE 1
#endif
/* KEY: camera held at 210 degrees. Both axes use chassis by default. */
#ifndef CPI_VISUAL_XY_TEST
#define CPI_VISUAL_XY_TEST 1
#endif
#ifndef CPI_KEY_CHASSIS_XY
#define CPI_KEY_CHASSIS_XY 1
#endif
#define CPI_KEY_CHASSIS_DY_SIGN (+1) /* +dy -> left, mounting UNVERIFIED */
#define CPI_KEY_CHASSIS_Y_MAX_MPS 0.04f
#define CPI_VISUAL_XY_TASK 2U /* Pi BLOCK; 3=RING */
#define CPI_KEY_XY_ID6_SIGN (-1) /* KEY XY only: -1 reverses dy to motor direction, +1 restores it. */
#if CPI_KEY_XY_ID6_SIGN != 1 && CPI_KEY_XY_ID6_SIGN != -1
#error "CPI_KEY_XY_ID6_SIGN must be +1 or -1"
#endif
/* KEY only. Bounded motor degrees per fresh observation, not a distance calibration. */
#define CPI_KEY_ID6_DEG_PER_PX 0.30f
#define CPI_KEY_ID6_STEP_MAX_DEG 18.0f
#define CPI_KEY_ID6_STEP_TIMEOUT_MS 1500U
#define CPI_KEY_ID6_PROGRESS_PX 2U
#define CPI_VISUAL_XY_ARM_TIMEOUT_MS 10000U
#define CPI_VISUAL_XY_SERVICE_TIMEOUT_MS 50U
#define CPI_VISUAL_XY_STREAM_GAP_MS 2000U /* No accepted localization packets, including empty ones. */
#define CPI_VISUAL_XY_RECOVERY_FRAMES 3U
/* 0: original chassis/OPS selection. 1: KEY-gated GM6020 pose sequence,
 * takes priority over chassis tests; no chassis initialization/update or OPS goals. */
#ifndef CPI_GM6020_POSITION_TEST
#define CPI_GM6020_POSITION_TEST 0
#endif
/* User-measured absolute encoder poses; do not subtract the initial 210deg. */
#define CPI_GM6020_INITIAL_ANGLE_DEG 210.0f
#define CPI_GM6020_PLACE1_ANGLE_DEG 0.0f
#define CPI_GM6020_PLACE2_ANGLE_DEG 30.0f
#define CPI_GM6020_PLACE3_ANGLE_DEG 60.0f
#define CPI_GM6020_KEY_ANGLE_DEG CPI_GM6020_INITIAL_ANGLE_DEG /* compatibility alias; route starts/ends at INITIAL */
#define CPI_GM6020_KEY_GOAL_TIMEOUT_MS 10000U
#define CPI_GM6020_KEY_DWELL_MS 3000U
/* Explicit Y alignment only: no automatic motor6 action on KEY or Pi task switch. */
#ifndef CPI_VISUAL_Y_ALIGN_ENABLE
#define CPI_VISUAL_Y_ALIGN_ENABLE 1
#endif
#define CPI_VISUAL_Y_DEADBAND_PX 10
#define CPI_VISUAL_Y_KP_RPM_PX 0.2f
#define CPI_VISUAL_Y_MAX_RPM 20.0f
#define CPI_VISUAL_Y_ACC_RPMPS 100U
#define CPI_VISUAL_Y_TIMEOUT_MS 10000U
#define CPI_VISUAL_Y_POLL_MS 20U
#define CPI_VISUAL_Y_MOTOR_TIMEOUT_MS 100U
#define CPI_VISUAL_Y_FEEDBACK_WAIT_MS 1000U
/* Experimental MOTOR angles, NOT millimetres; reference persists until MCU reset. */
#define CPI_VISUAL_Y_TRAVEL_TURNS 2.0f /* Adjustable +/- motor turns from the reference. */
#define CPI_VISUAL_Y_TRAVEL_DEG (CPI_VISUAL_Y_TRAVEL_TURNS * 360.0f)
#define CPI_VISUAL_Y_STOP_MARGIN_DEG 15.0f
#define CPI_VISUAL_Y_TOTAL_DEG (CPI_VISUAL_Y_TRAVEL_DEG * 2.0f) /* Cumulative travel budget. */
/* 1：四向定时底盘测试；0：使用OPS导航分支（当前KEY启动绝对XY持续保持）。 */
#ifndef CPI_CHASSIS_STRAIGHT_TEST
#define CPI_CHASSIS_STRAIGHT_TEST 0
#endif

/* Latest Pi USB communication/filter parameters; pixel errors are already centre-relative. */
#define CPI_PI_IMAGE_WIDTH 640U /* Pi图像宽度，px */
#define CPI_PI_IMAGE_HEIGHT 480U /* Pi图像高度，px */
#define CPI_PI_CLUSTER_RADIUS_PX 12U /* 旧TARGET共识半径，px */
#define CPI_PI_LOC_CLUSTER_RADIUS_PX 24U /* 定位共识半径，px */
#define CPI_PI_LOC_FILTER_WINDOW_MS 350U /* 定位滤波窗口，ms */
#define CPI_PI_LOC_CONTROL_TIMEOUT_MS 400U /* 定位数据控制最大年龄，ms */
/* User-selected wiring: OPS9 -> C-board 4-pin USART1, CRSF unplugged.
 * 0 restores the historical CRSF/colour-action task; never connect both TXs. */
#ifndef CPI_OPS_NAV_ENABLE
#define CPI_OPS_NAV_ENABLE 1 /* 1接OPS/暂停CRSF，0历史遥控；USART1不能混接 */
#endif
#if CPI_VISUAL_XY_TEST && (!CPI_OPS_NAV_ENABLE || !CPI_VISUAL_Y_ALIGN_ENABLE)
#error Visual XY test requires OPS and visual Y support
#endif
#if CPI_GM6020_POSITION_TEST && !CPI_OPS_NAV_ENABLE
#error GM6020 test keeps OPS wiring; legacy CRSF must remain disabled
#endif
/* Standalone test: original PA0 KEY gate must be passed before tasks start.
 * 1: wait for ready/fresh OPS and submit one absolute (0,0.10m) goal per boot.
 * 0: restore manual-only trigger. This is a motion test firmware. */
#ifndef CPI_OPS_KEY_Y10CM_TEST
#define CPI_OPS_KEY_Y10CM_TEST 1 /* 1启动main选定的KEY动作，0手动；宏名不代表当前距离 */
#endif
#if CPI_COMPETITION_ENABLE
#undef CPI_SG90_POSITION_TEST
#define CPI_SG90_POSITION_TEST 0
#undef CPI_ID5_POSITION_TEST
#define CPI_ID5_POSITION_TEST 0
#undef CPI_ID6_POSITION_TEST
#define CPI_ID6_POSITION_TEST 0
#endif
#if (CPI_SG90_POSITION_TEST + CPI_ID5_POSITION_TEST + CPI_ID6_POSITION_TEST) > 1
#error Select only one KEY axis test
#endif
#define CPI_AXIS_POSITION_TEST (CPI_ID5_POSITION_TEST || CPI_ID6_POSITION_TEST)
#define CPI_KEY_ACTUATOR_TEST (CPI_AXIS_POSITION_TEST || CPI_SG90_POSITION_TEST)
#if CPI_COMPETITION_ENABLE || CPI_KEY_ACTUATOR_TEST
#undef CPI_VISUAL_XY_TEST
#define CPI_VISUAL_XY_TEST 0
#undef CPI_GM6020_POSITION_TEST
#define CPI_GM6020_POSITION_TEST 0
#undef CPI_CHASSIS_STRAIGHT_TEST
#define CPI_CHASSIS_STRAIGHT_TEST 0
#undef CPI_OPS_KEY_Y10CM_TEST
#define CPI_OPS_KEY_Y10CM_TEST 0
#if CPI_COMPETITION_ENABLE && (!CPI_PI_UART6_ENABLE || !CPI_OPS_NAV_ENABLE || !CPI_VISUAL_Y_ALIGN_ENABLE)
#error Competition requires UART6, OPS1 and visual Y support
#endif
#endif
#endif
