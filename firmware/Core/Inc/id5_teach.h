#ifndef ID5_TEACH_H
#define ID5_TEACH_H

/* ID5 升降测试。每次从同一收拢标记开始，按 KEY 后自动取软件零点。 */
#define CPI_ID5_TARGET_DEG       (-720.0f) /* 相对零点的电机转角（度），负值下降，正值上升，360° 为一圈 */
#define CPI_ID5_TEST_RPM         1500.0f    /* 比赛与单轴测试共用的往返转速上限（转/分），实际峰值取决于行程和加减速度 */
#define CPI_ID5_TEST_ACC_RPMPS   100U       /* 加速和减速共用的速率（转/分/秒） */
#define CPI_ID5_MOVE_TIMEOUT_MS  10000U     /* 单程超时（毫秒），去程和回零分别计时 */

/* 比赛五个高度已集中到 Core/Src/competition_config.c 的 LIFT_*。 */
#endif
