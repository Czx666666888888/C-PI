#include "competition_config.h"
#include "robot_control_config.h"
#include "sg90_pulse.h"
#include <math.h>

/* 启停区 2 比赛调参表。改完重新编译，坐标单位为米，角度为度。
 * 图 3-1 右下蓝区中心为 (0,0)，图上往上是 -X，往左是 +Y。
 * 先调共用行列，再调各环独立位置。同一行或列共用参数，防止拐点变斜线。 */
#define EXIT_Y       0.05f    /* 出口 E2、扫码 Q、拐点 K 共用的行车线 */
#define MID_X       (-1.05f)  /* 扫码 Q、转向 J、暂存观察 N 共用的中心线 */
#define RAW_LINE_X  (-1.90f)  /* 原料区进场拐点所在直线 */
#define RAW_X       (-1.85f)  /* 仅两批原料抓取点 R */
#define RAW_TURN_Y   1.00f    /* 两批原料取完后的转向点，与抓取点共用 X */
#define RAW_Y        1.08f    /* 原料盘实际抓取点，可与离站中心线不同 */
#define CROSS_Y      1.05f    /* 第二批进站 RLINE、J */
#define PROCESS_Y    1.05f    /* 粗加工观察 W */
#define PROCESS_X   (-0.20f)  /* 粗加工三环、W、去暂存的拐点 WN */
#define STORE_Y      1.90f    /* 暂存三环、N、WN */
#define C1_Y         0.90f    /* 粗加工 1 环 */
#define C2_Y         1.05f    /* 粗加工 2 环，允许与观察点 W 分开调整 */
#define C3_Y         1.20f    /* 粗加工 3 环 */
#define T1_X        (-0.90f)  /* 暂存 1 环，两层共用 */
#define T2_X        (-1.05f)  /* 暂存 2 环，允许与观察点 N 分开调整 */
#define T3_X        (-1.20f)  /* 暂存 3 环，两层共用 */

/* ID5 相对上电标记的电机角度，负数下降，正数上升。只改圈数即可。
 * 单轴测试仍在 id5_teach.h 调速。ID6 固定在机械标记，比赛不发伸缩命令。 */
#define REACH_HOME   0.0f
#define LIFT_HOME    0.0f            /* 收拢及扫码使用初始零位 */
#define LIFT_RAW    (-360.0f * 5)    /* 转盘抓取，下降 5 圈 */
#define LIFT_CAR    (-360.0f * 5)    /* 车槽 A/B/C 取放共用 */
#define LIFT_GROUND (-360.0f * 62)   /* 粗加工放置、回收和第一批暂存 */
#define LIFT_STACK  (-360.0f * 35)   /* 第二批同色码垛 */
#define LIFT_SAFE   ( 360.0f * 10)    /* 空爪观察和持物中转，零位上方 10 圈 */

/* 6020 绝对编码器角度。外部作业统一保持 COMP_WORK_DEG（210°）。
 * 第二列为是否经 0° 中转。C 槽回位沿角度减小方向走 60° → 0° → 210°。 */
competition_car_path_t competition_car_path(uint8_t slot) {
    static const competition_car_path_t paths[3]={
        { 0.0f,0}, /* A 槽，第三件装入，第一件取出 */
        {30.0f,1}, /* B 槽，第二件装入，第二件取出 */
        {60.0f,1}  /* C 槽，第一件装入，第三件取出 */
    };
    return paths[slot];
}
const competition_config_t g_competition_config={
    .verified=1U,            /* 已授权按当前参数联调，实车整轮仍为 UNVERIFIED */
    .match_limit_ms=0U,      /* 整场不限时 */
    .action_timeout_ms=10000U, /* 机构单阶段超时，毫秒 */
    .raw_wait_ms=30000U,     /* 单次对齐等待，毫秒 */
    .work_speed_mps=.05f,    /* 仅扫码搜索和搜索后回到 Q 的速度上限，米/秒 */
    .qr_search_x={-.95f,-1.15f}, /* Q 中心读不到时按顺序搜索，最后回 Q */

    /* KEY 后预检就绪时锁定本轮 OPS 原点和航向，以下角度相对出发朝向，逆时针为正。 */
    .chassis_yaw_deg=0,      /* 起始、扫码、回库 */
    .raw_yaw_deg=90,         /* 原料区 */
    .c_yaw_deg=270,          /* 粗加工区，等价于 -90° */
    .t_yaw_deg=0,            /* WN 逆时针转至 0°，暂存区保持 */
    .start_yaw_tolerance_deg=2.0f, /* 工位观察航向允许偏差 */
    .body_front_m=.140f,.body_back_m=.140f, /* OPS 居中，车长 28 cm */
    .body_left_m=.125f,.body_right_m=.125f, /* 车宽 25 cm */
    .home_half_x_m=.15f,.home_half_y_m=.15f, /* 启停区 2 的两个半边长 */

    /* 图 3-1、表 3-2。每行依次是 X 最小、X 最大、Y 最小、Y 最大。
     * 原料侧预留 85 mm，粗加工、暂存侧各预留 150 mm，运行时另扣 2 mm。
     * 按两片蓝区允许通行处理，K 在启停区 1 内，回库仅认启停区 2。 */
    .enforce_road=0U, /* 联调暂时关闭途中越界停车，恢复置 1。回库仍检查整车入区。 */
    .gray_count=6U,.gray={
        {-2.165f, .150f,-.150f, .400f}, /* 右侧扫码道，含启停区 2 和 1 */
        {-2.165f,-1.700f,-.150f,2.100f}, /* 上侧原料道 */
        {-2.165f, .000f, .850f,1.250f}, /* 中央 R → J → W */
        {-1.250f,-.850f,-.150f,2.100f}, /* 中央 Q → J → N */
        {-.400f,  .000f,-.150f,2.100f}, /* 下侧粗加工道 */
        {-2.165f, .000f,1.700f,2.100f}  /* 左侧暂存道 */
    },
    .retract_deg=REACH_HOME, .clearance_lift_deg=LIFT_SAFE,
    .grip_open_deg=+80.0f, .grip_close_deg=-15.0f, /* 夹爪张开、闭合角度 */
    .grip_settle_ms=CPI_ID5_GRIP_WAIT_MS, /* 沿用测试的开闭等待时间 */

    /* 路线点 {X,Y} 按 competition_point_id_t 枚举排列，调上面的行列值，不改顺序。 */
    .points={
        {0,0},                 /* S2  启停区 2 中心，回库使用记录的实际起点 */
        {0,EXIT_Y},            /* E2  出口及回库入口 */
        {MID_X,EXIT_Y},        /* Q   扫码中心，回程仅经过 */
        {RAW_LINE_X,EXIT_Y},        /* K   扫码到原料的拐点 */
        {RAW_X,RAW_Y},         /* R   两批原料抓取位置 */
        {PROCESS_X,PROCESS_Y},   /* W   粗加工观察、离站中心 */
        {PROCESS_X,C1_Y},      /* C1  粗加工 1 环 */
        {PROCESS_X,C2_Y},      /* C2  粗加工 2 环 */
        {PROCESS_X,C3_Y},      /* C3  粗加工 3 环 */
        {MID_X,STORE_Y},       /* N   暂存观察、离站中心 */
        {T1_X,STORE_Y},        /* T1  暂存 1 环 */
        {T2_X,STORE_Y},        /* T2  暂存 2 环 */
        {T3_X,STORE_Y},        /* T3  暂存 3 环 */
        {MID_X,CROSS_Y},       /* J   十字路口，收臂原地换向 */
        {RAW_LINE_X,CROSS_Y},       /* RLINE 第二批进原料区的中间点 */
        {PROCESS_X,STORE_Y},    /* WN  粗加工到暂存的拐点 */
        {RAW_X,RAW_TURN_Y}         /* R2 */
    },
    /* 每行分别为固定伸距、作业高度、中转高度。 */
    .poses={
        {REACH_HOME,LIFT_HOME,  LIFT_SAFE}, /* 收拢 */
        {REACH_HOME,LIFT_RAW,   LIFT_SAFE}, /* 原料 */
        {REACH_HOME,LIFT_CAR,   LIFT_SAFE}, /* 车槽 */
        {REACH_HOME,LIFT_GROUND,LIFT_SAFE}, /* 底层 */
        {REACH_HOME,LIFT_STACK, LIFT_SAFE}, /* 叠层 */
        {REACH_HOME,LIFT_HOME,  LIFT_SAFE}  /* 扫码 */
    }
};
static uint8_t finite_value(float x) { return (uint8_t)(x==x && x>-1000000.0f && x<1000000.0f); }
uint32_t competition_config_error(void) {
    const competition_config_t *c=&g_competition_config;uint8_t i;
    static const uint8_t edges[][2]={
        {CP_S2,CP_E2},{CP_E2,CP_Q},{CP_Q,CP_K},{CP_K,CP_R},{CP_R,CP_RLINE},
        {CP_R,CP_W},{CP_W,CP_C1},{CP_W,CP_C2},{CP_W,CP_C3},{CP_W,CP_WN},
        {CP_WN,CP_N},{CP_N,CP_T1},{CP_N,CP_T2},{CP_N,CP_T3},{CP_N,CP_J},
        {CP_J,CP_RLINE},{CP_J,CP_Q}};
    if(!finite_value(c->work_speed_mps)||c->work_speed_mps<.03f || c->work_speed_mps>.07f) return 0x20007;
    if(c->match_limit_ms>3600000U || c->action_timeout_ms<500U ||
       c->action_timeout_ms>30000U || c->raw_wait_ms<200U ||
       (c->match_limit_ms && c->raw_wait_ms>c->match_limit_ms)) return 0x20001;
    if(c->chassis_yaw_deg!=0.0f || c->points[CP_S2].x!=0.0f || c->points[CP_S2].y!=0.0f ||
       !finite_value(c->raw_yaw_deg)||!finite_value(c->c_yaw_deg)||!finite_value(c->t_yaw_deg)||
       !finite_value(c->start_yaw_tolerance_deg)||c->start_yaw_tolerance_deg<=0 ||
       c->start_yaw_tolerance_deg>3) return 0x20002;
    if(!finite_value(c->retract_deg)||!finite_value(c->clearance_lift_deg)) return 0x20003;
    if(c->grip_open_deg<SG90_MIN_ANGLE_DEG || c->grip_open_deg>SG90_MAX_ANGLE_DEG ||
       c->grip_close_deg<SG90_MIN_ANGLE_DEG || c->grip_close_deg>SG90_MAX_ANGLE_DEG ||
       sg90_pulse_us(c->grip_open_deg)==sg90_pulse_us(c->grip_close_deg) ||
       c->grip_settle_ms<200U || c->grip_settle_ms>3000U) return 0x20004;
    if(!finite_value(c->body_front_m)||!finite_value(c->body_back_m)||!finite_value(c->body_left_m)||
       !finite_value(c->body_right_m)||!finite_value(c->home_half_x_m)||!finite_value(c->home_half_y_m)||
       c->body_front_m<=0 || c->body_back_m<=0 || c->body_left_m<=0 || c->body_right_m<=0 ||
       c->body_front_m+c->body_back_m>.30f || c->body_left_m+c->body_right_m>.30f ||
       c->home_half_x_m<=0 || c->home_half_y_m<=0 || c->home_half_x_m>.15f || c->home_half_y_m>.15f) return 0x20005;
    if(!c->gray_count || c->gray_count>12U) return 0x20006;
    for(i=0;i<c->gray_count;i++) {
        competition_rect_t r=c->gray[i];
        if(!finite_value(r.xmin)||!finite_value(r.xmax)||!finite_value(r.ymin)||!finite_value(r.ymax)||
           r.xmin>=r.xmax || r.ymin>=r.ymax) return 0x21000U+i;
    }
    for(i=0;i<CP_COUNT;i++) if(!finite_value(c->points[i].x)||!finite_value(c->points[i].y)) return 0x30000U+i;
    for(i=0;i<sizeof(edges)/sizeof(edges[0]);i++) {
        competition_point_t a=c->points[edges[i][0]],b=c->points[edges[i][1]];
        /* R is offset from the axis-aligned route junction RLINE. */
        if(edges[i][0]==CP_R) a=c->points[CP_RLINE];
        if(edges[i][1]==CP_R) b=c->points[CP_RLINE];
        if(fabsf(a.x-b.x)>.0001f && fabsf(a.y-b.y)>.0001f) return 0x31000U+i;
    }
    /* Keep the taught topology single-axis and stay within the authorized QR/R search windows. */
    if(c->points[CP_Q].x < -1.15f || c->points[CP_Q].x > -.95f ||
       c->points[CP_Q].y<.03f || c->points[CP_Q].y>.07f ||
       c->points[CP_R].y<.95f || c->points[CP_R].y>1.15f ||
       c->points[CP_R_TURN].x!=c->points[CP_R].x ||
       c->points[CP_R_TURN].y<.95f || c->points[CP_R_TURN].y>1.15f) return 0x30020;
    for(i=0;i<2;i++) if(!finite_value(c->qr_search_x[i]) ||
        c->qr_search_x[i]<-1.15f || c->qr_search_x[i]>-.95f) return 0x30021;
    for(i=0;i<AP_COUNT;i++) {
        const competition_pose_t *p=&c->poses[i];
        if(!finite_value(p->extend_deg)||!finite_value(p->contact_lift_deg)||
           !finite_value(p->carry_lift_deg)) return 0x40000U+i;
    }
    return c->verified==1U?0U:0x10001U;
}
