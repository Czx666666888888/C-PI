#ifndef ID5_TEACH_H
#define ID5_TEACH_H

/* ID5 升降测试。每次从同一收拢标记开始，按 KEY 后自动取软件零点。 */
#define CPI_ID5_TARGET_DEG       (-720.0f) /* 相对零点的电机转角（度），负值下降，正值上升，360° 为一圈 */
#define CPI_ID5_TEST_RPM         1500.0f    /* 比赛与单轴测试共用的往返转速上限（转/分），实际峰值取决于行程和加减速度 */
#define CPI_ID5_TEST_ACC_RPMPS   100U       /* 加速和减速共用的速率（转/分/秒） */
#define CPI_ID5_MOVE_TIMEOUT_MS  10000U     /* 单程超时（毫秒），去程和回零分别计时 */

/* 比赛用的五个高度。首次 ARM_HOME 取零一次，扫码和收拢使用相对角度 0°。
 * 每项都从同一机械标记单独测量。把右侧 ID5_UNSET 换成 OLED 上的 PICK 值，
 * 保留正负号，单位为电机角度，例如 (-360.0f)。回零后 REL 会变回 0，请读 PICK。 */
#define ID5_UNSET                1000000.0f /* 未测标记，五项填齐前不能启动比赛 */
#define ID5_RAW_REL              ID5_UNSET  /* 原料抓取高度：夹爪在转盘上闭合抓料时的位置 */
#define ID5_CAR_REL              ID5_UNSET  /* 车槽取放高度：向 A、B、C 槽放料和从槽内取料共用 */
#define ID5_GROUND_REL           ID5_UNSET  /* 底层高度：粗加工区三个环的放料、回收和暂存区第一批平放共用 */
#define ID5_STACK_REL            ID5_UNSET  /* 第二层高度：将第二批物料放到暂存区同色底件上时的位置 */
#define ID5_SAFE_REL             (360.0f*2) /* 空爪观察和中转共用 +2 圈：取料后抬升、收臂和旋转时，物料能避开车体及槽内货物的位置 */
#endif
