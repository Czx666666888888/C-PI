/* 实际编译参数见下方宏定义；运行调用参数及默认值在对应.c文件顶部。 */
#ifndef ROBOT_CONTROL_CONFIG_H
#define ROBOT_CONTROL_CONFIG_H
/* 0: original chassis/OPS selection. 1: KEY-gated GM6020 pose sequence,
 * takes priority over chassis tests; no chassis initialization/update or OPS goals. */
#ifndef CPI_GM6020_POSITION_TEST
#define CPI_GM6020_POSITION_TEST 1
#endif
/* User-measured absolute encoder poses; do not subtract the initial 210deg. */
#define CPI_GM6020_INITIAL_ANGLE_DEG 210.0f
#define CPI_GM6020_PLACE1_ANGLE_DEG 0.0f
#define CPI_GM6020_PLACE2_ANGLE_DEG 30.0f
#define CPI_GM6020_PLACE3_ANGLE_DEG 60.0f
#define CPI_GM6020_KEY_ANGLE_DEG CPI_GM6020_INITIAL_ANGLE_DEG /* compatibility alias; route starts/ends at INITIAL */
#define CPI_GM6020_KEY_GOAL_TIMEOUT_MS 10000U
#define CPI_GM6020_KEY_DWELL_MS 3000U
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
#if CPI_GM6020_POSITION_TEST && !CPI_OPS_NAV_ENABLE
#error GM6020 test keeps OPS wiring; legacy CRSF must remain disabled
#endif
/* Standalone test: original PA0 KEY gate must be passed before tasks start.
 * 1: wait for ready/fresh OPS and submit one absolute (0,0.10m) goal per boot.
 * 0: restore manual-only trigger. This is a motion test firmware. */
#ifndef CPI_OPS_KEY_Y10CM_TEST
#define CPI_OPS_KEY_Y10CM_TEST 1 /* 1启动main选定的KEY动作，0手动；宏名不代表当前距离 */
#endif
#endif
