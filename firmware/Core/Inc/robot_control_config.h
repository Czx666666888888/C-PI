/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * CPI_OPS_NAV_ENABLE：1=USART1独占接OPS9，0=历史遥控/颜色动作；两种输入不能同时接入。
 * CPI_OPS_KEY_Y10CM_TEST：1=KEY后提交main.c选择的单次启动请求，0=手动下发；宏名不代表当前目标一定是10cm。
 * CPI_PI_IMAGE_WIDTH/HEIGHT：图像宽高，px；MAIN_Task据此设置允许的dx/dy范围，须与Pi实际图像一致。
 * CPI_PI_CLUSTER_RADIUS_PX：旧TARGET共识半径，px；CPI_PI_LOC_CLUSTER_RADIUS_PX：LOCALIZATION共识半径，px。
 * CPI_PI_LOC_FILTER_WINDOW_MS：定位共识窗口，ms；CPI_PI_LOC_CONTROL_TIMEOUT_MS：定位控制数据最大年龄，ms。
 * 这些宏只影响使用它们的分支；Pi的dx/dy已是偏差，不能再减一次中心坐标。
 */
#ifndef ROBOT_CONTROL_CONFIG_H
#define ROBOT_CONTROL_CONFIG_H
/* Latest Pi USB communication/filter parameters; pixel errors are already centre-relative. */
#define CPI_PI_IMAGE_WIDTH 640U
#define CPI_PI_IMAGE_HEIGHT 480U
#define CPI_PI_CLUSTER_RADIUS_PX 12U
#define CPI_PI_LOC_CLUSTER_RADIUS_PX 24U
#define CPI_PI_LOC_FILTER_WINDOW_MS 350U
#define CPI_PI_LOC_CONTROL_TIMEOUT_MS 400U
/* User-selected wiring: OPS9 -> C-board 4-pin USART1, CRSF unplugged.
 * 0 restores the historical CRSF/colour-action task; never connect both TXs. */
#ifndef CPI_OPS_NAV_ENABLE
#define CPI_OPS_NAV_ENABLE 1
#endif
/* Standalone test: original PA0 KEY gate must be passed before tasks start.
 * 1: wait for ready/fresh OPS and submit one absolute (0,0.10m) goal per boot.
 * 0: restore manual-only trigger. This is a motion test firmware. */
#ifndef CPI_OPS_KEY_Y10CM_TEST
#define CPI_OPS_KEY_Y10CM_TEST 1
#endif
#endif
