/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define RX_SIZE 256U /* 接收队列容量，槽；须匹配索引类型/回绕 */
#define POSE_TIMEOUT_MS 150U /* OPS位姿失联时间，ms */
#define PARTIAL_TIMEOUT_MS 30U /* OPS半帧字节间隔，ms */
#define POSITION_TOLERANCE_M 0.005f /* 位置到位容差，m */
#define MIN_TRANSLATION_MPS 0.03f /* above the existing chassis 0.01m/s stop deadband */
#define NAV_POSITION_KP 2.0f /* 位置比例，1/s */
#define NAV_X_CORRECTION_SIGN (1.0f) /* +1时按目标位置误差方向纠偏 */
#define NAV_Y_CORRECTION_SIGN (1.0f) /* Y位置纠偏试验方向；+1原方向，-1反转，实机UNVERIFIED */
#define NAV_YAW_KP 3.0f /* 航向比例，1/s */
#define NAV_YAW_TOLERANCE_DEG 2.0f /* 到位航向容差，度 */
#define NAV_TRANSLATION_YAW_LIMIT_DEG 20.0f /* 允许平移的最大航向误差，度 */
#define NAV_DEFAULT_SPEED_MPS 0.5f /* 绝对目标API默认速度上限，m/s *///这个就是我们的默认速度，后续可以通过函数修改
#define NAV_DEFAULT_WZ_RADPS 2.0f /* 绝对目标API默认角速上限，rad/s */
#define NAV_DEFAULT_TIMEOUT_MS 20000U /* 绝对目标API超时/每次保持纠偏超时，ms */
#define NAV_MIN_SPEED_MPS 0.00f /* 目标速度合法下限，m/s */
#define NAV_MAX_SPEED_MPS 2.0f /* 目标速度合法上限，m/s */
#define NAV_MIN_WZ_RADPS 0.05f /* 角速上限字段合法下限，rad/s */
#define NAV_MAX_WZ_RADPS 3.0f /* 角速上限字段合法上限，rad/s 这一个数字必须要大于目标速度和角速的最大值，否则会出现无法运动的情况 */
#define NAV_MIN_DURATION_MS 500U /* 目标持续时间合法下限，ms */
#define NAV_MAX_DURATION_MS 60000U /* 目标持续时间合法上限，ms */
#define NAV_MAX_ABS_POSITION_M 100.0f /* 绝对XY合法范围，±m */
#define NAV_MAX_RELATIVE_DISTANCE_M 5.0f /* 相对平移最大长度，m */
#define NAV_MAX_RELATIVE_YAW_DEG 180.0f /* 相对转角范围，±度 */
#define NAV_KEY_WAIT_MS 5000U /* KEY后最长等待就绪，ms */
#define NAV_STABLE_MS 200U /* 新鲜定位/到位稳定时间，ms */
#define NAV_STABLE_FRAMES 2U /* 有效/稳定所需更新帧数 */
#define NAV_ARM_WAIT_MS 2000U /* 调试请求恢复后等待，ms */
#define NAV_CONTROL_TIMEOUT_MS 40U /* 控制任务更新超时，ms */
#define NAV_STRAIGHT_WZ_RADPS 0.3f /* 定时直行角速上限，rad/s */
#define NAV_JUMP_MARGIN_M 0.05f /* 位移跳变基础裕量，m */
#define NAV_JUMP_YAW_MARGIN_RAD 0.15f /* 航向跳变基础裕量，rad */
#define NAV_JUMP_SPEED_MPS 3.0f /* 位移跳变随时间增加量，m/s */
#define NAV_JUMP_WZ_RADPS 8.0f /* 航向跳变随时间增加量，rad/s */
#define NAV_DEBUG_GOAL_INITIALIZER {0,0,0,0.15f,0.4f,10000U,0,0,0.10f,0,0,0} /* 调试邮箱初值，字段顺序见ops_navigation.h；运行时最后递增request_id提交 */
#define NAV_FALLBACK_HOLD_X_MM 0.0f /* main未覆盖时的KEY保持X，mm */
#define NAV_FALLBACK_HOLD_Y_MM 100.0f /* main未覆盖时的KEY保持Y，mm */
#define NAV_ROUTE_DWELL_MS 3000U /* Continuous in-tolerance hold at each XY waypoint */
#define NAV_DEBUG_Y_STEP_MM 100.0f /* debug_y10cm便捷目标Y，mm */
#define NAV_ROTATE_SPEED_MPS 0.30f /* 原地旋转中心位置纠偏速度上限，m/s */
#define NAV_ROTATE_MIN_CORRECTION_MPS 0.02f /* 超出位置容差时克服底盘0.01死区 */
#define NAV_ROTATE_WZ_RADPS 1.8f /* 原地旋转角速上限，rad/s */
/* ===== 导航基础参数区结束；以下为任务地图坐标（mm，OPS绝对工作坐标） ===== */
#define QRcode_X_MM -1050.0f /* QR码识别目标X，mm */
#define QRcode_Y_MM 50.0f /* QR码识别目标Y，mm */
#define Catch_X_MM_1 -2000.0f /* Catch目标第一段X，mm */
#define Catch_Y_MM_1 50.0f /* Catch目标第一段Y，mm */
#define Catch_middle_rotate_Yaw 90.0f /* Catch中间旋转目标Yaw，deg */
#define Catch_X_MM_2 -2000.0f /* Catch目标第二段X，mm */
#define Catch_Y_MM_2 1050.0f /* Catch目标第二段Y，mm */
#define Place_rotate_Yaw1 90.0f /* Place旋转目标Yaw，deg */
#define Place_X_MM -200.0f /* Place目标X，mm */
#define Place_Y_MM 1050.0f /* Place目标Y，mm */
#define Place_rotate_Yaw2 90.0f /* Place旋转目标Yaw，deg */
#define Stacking_X_MM_1 -200.0f /* Catch目标第一段X，mm */
#define Stacking_Y_MM_1 1900.0f /* Catch目标第一段Y，mm */
#define Stacking_middle_rotate_Yaw -90.0f /* Catch中间旋转目标Yaw，deg */
#define Stacking_X_MM_2 -1050.0f /* Catch目标第二段X，mm */
#define Stacking_Y_MM_2 1900.0f /* Catch目标第二段Y，mm */
/* 点位参数按mm填写；仅在进入米制导航逻辑时换算一次。 */
#define NAV_MM_TO_M(mm) ((float)(mm) / 1000.0f)
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "ops_navigation.h"
#include "robot_control_config.h"
#include "pi_link.h"
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
typedef struct { uint8_t byte; uint32_t tick; } rx_item_t;
static rx_item_t rx[RX_SIZE];
static volatile uint16_t head, tail;
static volatile uint32_t rx_fault_epoch;
static uint32_t seen_fault_epoch, last_byte_tick;
static uint8_t frame[14], used, have_pose, streak, settling, arming, relative_pending;
static volatile uint8_t running;
static uint8_t holding;
static volatile uint32_t control_tick;
static uint32_t goal_at, settle_at, settle_frame;
static ops_nav_command_t goal;
static pi_target_t visual_binding;
static uint32_t visual_request_id, chassis_xy_request;
static uint32_t supervised_request;
static uint8_t visual_paused;
void ops_nav_visual_supervise(uint32_t request, uint8_t paused) {
    supervised_request=request;
    visual_paused=paused;
}
volatile uint32_t g_ops_visual_align_trigger, g_ops_visual_align_request_id;
#define NAV_VISUAL_KP 0.0014f
#define NAV_VISUAL_MAX_SPEED 0.07f
#define NAV_VISUAL_TIMEOUT_MS 10000U
volatile ops_nav_pose_t g_ops_pose;
volatile ops_nav_command_t g_ops_goal = NAV_DEBUG_GOAL_INITIALIZER;// 默认目标，后续由调试邮箱或相对移动函数覆盖
volatile ops_nav_debug_t g_ops_nav;
volatile uint32_t g_ops_debug_y10cm_trigger;
volatile uint32_t g_ops_debug_y10cm_request_id;
volatile uint32_t g_ops_debug_key_state;
static uint32_t key_at,key_stable_at,key_frames,key_request,key_rx_errors;
static uint8_t key_waiting,key_stable;
volatile uint32_t g_ops_catch_state;
static uint32_t catch_request_id;
static uint32_t ops_nav_Catch_1(void);
static uint32_t ops_nav_Catch_2(void);
static void catch_poll(uint8_t ready);
volatile uint32_t g_ops_place_state;
static uint32_t place_request_id;
static void place_poll(uint8_t ready);
volatile uint32_t g_ops_stacking_state;
static uint32_t stacking_request_id;
static uint32_t ops_nav_stacking_1(void);
static uint32_t ops_nav_stacking_2(void);
static void stacking_poll(uint8_t ready);
volatile uint32_t g_ops_route_state, g_ops_route_step;
static uint32_t route_request_id, route_dwell_at;
static uint8_t route_dwelling;
static uint32_t route_submit(void);
static void route_poll(uint32_t now, uint8_t ready);
/* Boot configuration from main; consumed once after KEY and fresh OPS. */
static uint8_t straight_axis; /* 0=位置/路线，1=世界Y直行，2=世界X直行 */
static float key_hold_x=NAV_MM_TO_M(NAV_FALLBACK_HOLD_X_MM),key_hold_y=NAV_MM_TO_M(NAV_FALLBACK_HOLD_Y_MM);
/* main启动时配置KEY保持测试目标，单位米；不在此处启动电机。 */
uint8_t ops_nav_hold(float x, float y) {
    if(x!=x || y!=y || fabsf(x)>NAV_MAX_ABS_POSITION_M || fabsf(y)>NAV_MAX_ABS_POSITION_M) return 0U;
    key_hold_x=x; key_hold_y=y; straight_axis=0U;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) g_ops_catch_state=OPS_CATCH_IDLE;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) g_ops_place_state=OPS_PLACE_IDLE;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) g_ops_stacking_state=OPS_STACKING_IDLE;
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) g_ops_route_state=OPS_ROUTE_IDLE;
    return 1U;
}
static float straight_speed;
static uint32_t straight_duration;
/* 配置沿OPS世界Y轴的定时直行；只登记启动请求，实际运动由KEY后的任务执行，不含横向位置纠偏。 */
uint8_t ops_nav_gyro_straight_y(float speed, uint32_t duration_ms) {
    if((speed!=speed) || fabsf(speed)<NAV_MIN_SPEED_MPS || fabsf(speed)>NAV_MAX_SPEED_MPS ||// 速度合法性检查
       duration_ms<NAV_MIN_DURATION_MS || duration_ms>NAV_MAX_DURATION_MS) return 0U;
    straight_speed=speed; straight_duration=duration_ms; straight_axis=1U;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) g_ops_catch_state=OPS_CATCH_IDLE;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) g_ops_place_state=OPS_PLACE_IDLE;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) g_ops_stacking_state=OPS_STACKING_IDLE;
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) g_ops_route_state=OPS_ROUTE_IDLE;
    return 1U;
}// 此函数用于在Y轴上进行直线运动，输入速度和持续时间，但是不包含XY位置纠偏
/* 配置沿OPS世界X轴的定时直行；正速度沿初始前方，负速度反向，不是随车头变化的横移轴。 */
uint8_t ops_nav_gyro_straight_x(float speed, uint32_t duration_ms) {
    if(!ops_nav_gyro_straight_y(speed,duration_ms)) return 0U;
    straight_axis=2U; return 1U;
}// 此函数用于在X轴上进行直线运动，输入速度和持续时间，但是不包含XY位置纠偏

static uint8_t finite_float(float x) { return x == x && fabsf(x) <= 1.0e6f; }//检查浮点数是否可接受
static float limit(float x, float max) { return x > max ? max : x < -max ? -max : x; }//对称限幅，限制在max里面
static float wrap(float x) {
    x = fmodf(x, 2.0f*PI_F);
    if (x > PI_F) x -= 2.0f*PI_F;
    if (x < -PI_F) x += 2.0f*PI_F;
    return x;
}//输入输出都为弧度，范围在[-pi, pi]，用于角度归一化，比如目标为-179度，当前179度归一化为2度
static uint8_t crc8(const uint8_t *p, uint8_t n) {
    uint8_t crc=0xffU, i;
    while(n--) { crc^=*p++; for(i=0;i<8;i++) crc=(uint8_t)((crc>>1)^((crc&1U)?0x8cU:0U)); }
    return crc;
}//用于校验
static void stop(ops_nav_state_t state) {
    running=0U; holding=0U; arming=0U; settling=0U; relative_pending=0U; g_ops_nav.state=(uint32_t)state;
}
static uint8_t valid_relative(float forward, float left, float yaw) {
    return (uint8_t)(finite_float(forward) && finite_float(left) && finite_float(yaw) &&
        forward*forward+left*left<=(NAV_MAX_RELATIVE_DISTANCE_M*NAV_MAX_RELATIVE_DISTANCE_M) && fabsf(yaw)<=NAV_MAX_RELATIVE_YAW_DEG);
}
/* 提交相对车体的距离/转角目标；距离单位米，角度单位度，返回请求ID，0表示未接受提交。 */
static uint32_t submit_relative(float forward, float left, float yaw, uint32_t command) {
    uint32_t id=0U;
    if(!valid_relative(forward,left,yaw)) return 0U;
    taskENTER_CRITICAL();
    if(!running && !arming && g_ops_pose.valid && g_ops_goal.request_id==g_ops_nav.ack_id) {
        g_ops_goal.forward_m=forward; g_ops_goal.left_m=left; g_ops_goal.delta_yaw_deg=yaw;
        g_ops_goal.command=command; g_ops_goal.hold_position=0U;
        if(command==7U) {
            g_ops_goal.max_speed_mps=NAV_ROTATE_SPEED_MPS;
            g_ops_goal.max_wz_radps=NAV_ROTATE_WZ_RADPS;
            g_ops_goal.timeout_ms=NAV_DEFAULT_TIMEOUT_MS;
        }
        id=g_ops_goal.request_id+1U; if(!id) id=1U;
        __DMB(); g_ops_goal.request_id=id;
    }
    taskEXIT_CRITICAL();
    return id;
}
uint32_t ops_nav_move_relative(float forward, float left, float yaw) {
    return submit_relative(forward,left,yaw,4U);
}
/* 起始XY/航向由唯一导航任务接收请求时锁定，全转角范围保持位置。 */
uint32_t ops_nav_rotate_in_place(float delta_yaw_deg) {
    return submit_relative(0.0f,0.0f,delta_yaw_deg,7U);
}
uint32_t ops_nav_rotate_90(void) { return ops_nav_rotate_in_place(90.0f); }
uint32_t ops_nav_forward(float distance) { return ops_nav_move_relative(distance,0.0f,0.0f); }
static uint32_t submit_visual(uint32_t continuous,uint8_t chassis_xy,const float *yaw_deg) {
    pi_target_t target;
    uint32_t id=0U;
    taskENTER_CRITICAL();
    pi_link_get_control_target(&target);
    if(!running && !arming && g_ops_pose.valid && pi_link_heartbeat_online() &&
       target.valid && target.source_type==7U &&
       (target.task==PI_TASK_BLOCK || target.task==PI_TASK_RING) &&
       g_ops_goal.request_id==g_ops_nav.ack_id) {
        g_ops_goal.x_m=g_ops_pose.x_m; g_ops_goal.y_m=g_ops_pose.y_m;
        g_ops_goal.yaw_deg=yaw_deg?*yaw_deg:g_ops_pose.yaw_deg;
        g_ops_goal.max_speed_mps=NAV_VISUAL_MAX_SPEED; g_ops_goal.max_wz_radps=0.3f;
        g_ops_goal.timeout_ms=NAV_VISUAL_TIMEOUT_MS;
        g_ops_goal.command=8U; g_ops_goal.hold_position=continuous;
        visual_binding=target;
        id=g_ops_goal.request_id+1U; if(!id) id=1U;
        visual_request_id=id;chassis_xy_request=chassis_xy?id:0U;
        __DMB(); g_ops_goal.request_id=id;
    }
    taskEXIT_CRITICAL();
    return id;
}
uint32_t ops_nav_align_visual(void) { return submit_visual(0U,0U,NULL); }
uint32_t ops_nav_align_visual_continuous(void) { return submit_visual(1U,0U,NULL); }
uint32_t ops_nav_align_visual_xy(void) { return submit_visual(1U,1U,NULL); }
uint32_t ops_nav_align_visual_xy_yaw(float yaw_deg) {
    return submit_visual(1U,1U,&yaw_deg);
}
uint32_t ops_nav_stop(void) {
    uint32_t id;
    taskENTER_CRITICAL();
    g_ops_goal.command=2U;
    id=g_ops_goal.request_id+1U; if(!id) id=1U;
    __DMB(); g_ops_goal.request_id=id;
    taskEXIT_CRITICAL();return id;
}
/* 向目标邮箱提交绝对OPS坐标及航向；只发布请求，不在本函数直接发电机命令。 */
static uint32_t submit_absolute(float x, float y, float yaw_deg, uint32_t hold, float speed, uint32_t timeout) {
    uint32_t id=0U;
    if(!finite_float(x)||!finite_float(y)||!finite_float(yaw_deg)||
       fabsf(x)>NAV_MAX_ABS_POSITION_M||fabsf(y)>NAV_MAX_ABS_POSITION_M) return 0U;
    taskENTER_CRITICAL();
    if(!running && !arming && g_ops_pose.valid && g_ops_goal.request_id==g_ops_nav.ack_id) {
        g_ops_goal.x_m=x; g_ops_goal.y_m=y; g_ops_goal.yaw_deg=yaw_deg;
        g_ops_goal.max_speed_mps=speed; g_ops_goal.max_wz_radps=NAV_DEFAULT_WZ_RADPS;
        g_ops_goal.timeout_ms=timeout; g_ops_goal.command=1U; g_ops_goal.hold_position=hold;
        id=g_ops_goal.request_id+1U; if(!id) id=1U;
        __DMB(); g_ops_goal.request_id=id;
    }
    taskEXIT_CRITICAL();
    return id;
}
/* 一次到位接口：目标为世界坐标米和航向度，到位后结束本次导航。 */
uint32_t ops_nav_move_to(float x, float y, float yaw_deg) {
    return submit_absolute(x,y,yaw_deg,0U,NAV_DEFAULT_SPEED_MPS,NAV_DEFAULT_TIMEOUT_MS);
}
uint32_t ops_nav_move_to_limited(float x,float y,float yaw,float speed,uint32_t timeout) {
    if(!finite_float(speed) || speed<MIN_TRANSLATION_MPS || speed>NAV_DEFAULT_SPEED_MPS ||
       timeout<NAV_MIN_DURATION_MS || timeout>NAV_MAX_DURATION_MS) return 0U;
    return submit_absolute(x,y,yaw,0U,speed,timeout);
}
/* 持续保持接口：到位后保留固定目标，偏离后再次修正；故障或明确停止会解除保持。 */
uint32_t ops_nav_hold_at(float x, float y, float yaw_deg) {
    return submit_absolute(x,y,yaw_deg,1U,NAV_DEFAULT_SPEED_MPS,NAV_DEFAULT_TIMEOUT_MS);
}
uint32_t ops_nav_debug_y10cm(void) {
    return ops_nav_hold_at(0.0f,NAV_MM_TO_M(NAV_DEBUG_Y_STEP_MM),g_ops_pose.yaw_deg);
}//此函数用于在Y轴上移动10cm
void ops_nav_debug_poll(void) {
    if(g_ops_visual_align_trigger==1U) {
        g_ops_visual_align_trigger=0U;
        g_ops_visual_align_request_id=ops_nav_align_visual();
    }
    if(g_ops_debug_y10cm_trigger==1U) {
        g_ops_debug_y10cm_trigger=0U; /* one shot, including a rejected request */
        g_ops_debug_y10cm_request_id=ops_nav_debug_y10cm();
    }
}
void ops_nav_debug_key_start(uint32_t now) {
    key_waiting=1U; key_stable=0U; key_at=now;
    key_request=g_ops_goal.request_id; key_rx_errors=g_ops_nav.rx_errors;
    g_ops_debug_key_state=1U;
}
/* 原KEY门控后的单次启动服务：等待底盘就绪和新鲜定位，再提交已配置的调试目标。 */
void ops_nav_debug_key_poll(uint32_t now, uint8_t ready) {
    if(!key_waiting) return;
    /* An explicit mailbox/manual request cancels the pending automatic test. */
    if(g_ops_goal.request_id!=key_request || g_ops_debug_y10cm_trigger) {
        key_waiting=0U; g_ops_debug_key_state=4U; return;
    }
    if((uint32_t)(now-key_at)>=NAV_KEY_WAIT_MS) {
        key_waiting=0U; g_ops_debug_key_state=3U; return;
    }
    if(key_rx_errors!=g_ops_nav.rx_errors) {
        key_stable=0U; key_rx_errors=g_ops_nav.rx_errors;
    }
    if(!ready || !g_ops_pose.valid || (uint32_t)(now-g_ops_pose.rx_tick)>POSE_TIMEOUT_MS) {
        key_stable=0U; return;
    }
    if(!key_stable) {
        key_stable=1U; key_stable_at=now; key_frames=g_ops_pose.frames; return;
    }
    if((uint32_t)(now-key_stable_at)>=NAV_STABLE_MS && g_ops_pose.frames-key_frames>=NAV_STABLE_FRAMES) {
        key_waiting=0U; /* consume before queueing: never automatically retry */
        if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) {
            route_request_id=route_submit();
            g_ops_debug_y10cm_request_id=route_request_id;
            g_ops_route_state=route_request_id?OPS_ROUTE_RUNNING:OPS_ROUTE_FAILED;
        } else if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) {
            stacking_request_id=ops_nav_stacking_1();
            g_ops_debug_y10cm_request_id=stacking_request_id;
            g_ops_stacking_state=stacking_request_id?OPS_STACKING_FIRST:OPS_STACKING_FAILED;
        } else if(g_ops_place_state==OPS_PLACE_WAIT_KEY) {
            place_request_id=ops_nav_rotate_in_place(Place_rotate_Yaw1);
            g_ops_debug_y10cm_request_id=place_request_id;
            g_ops_place_state=place_request_id?OPS_PLACE_ROTATE1:OPS_PLACE_FAILED;
        } else if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) {
            catch_request_id=ops_nav_Catch_1();
            g_ops_debug_y10cm_request_id=catch_request_id;
            g_ops_catch_state=catch_request_id?OPS_CATCH_FIRST:OPS_CATCH_FAILED;
        } else if(straight_axis) {
            g_ops_goal.forward_m=straight_axis==1U?straight_speed:0.0f;
            g_ops_goal.left_m=straight_axis==2U?straight_speed:0.0f;
            g_ops_goal.yaw_deg=g_ops_pose.yaw_deg;
            g_ops_goal.max_speed_mps=fabsf(straight_speed); g_ops_goal.max_wz_radps=NAV_STRAIGHT_WZ_RADPS;
            g_ops_goal.timeout_ms=straight_duration; g_ops_goal.hold_position=0U;
            g_ops_goal.x_m=g_ops_pose.x_m; g_ops_goal.y_m=g_ops_pose.y_m;
            g_ops_goal.command=6U;
            g_ops_debug_y10cm_request_id=g_ops_goal.request_id+1U;
            if(!g_ops_debug_y10cm_request_id) g_ops_debug_y10cm_request_id=1U;
            straight_axis=0U;
            __DMB(); g_ops_goal.request_id=g_ops_debug_y10cm_request_id;
        } else g_ops_debug_y10cm_request_id=ops_nav_hold_at(key_hold_x,key_hold_y,g_ops_pose.yaw_deg);
        g_ops_debug_key_state=g_ops_debug_y10cm_request_id?2U:4U;
    }
}
static uint8_t valid_request(const ops_nav_command_t *r) {
    if(!finite_float(r->max_speed_mps)||!finite_float(r->max_wz_radps)||
       r->max_speed_mps<NAV_MIN_SPEED_MPS||r->max_speed_mps>NAV_MAX_SPEED_MPS||r->max_wz_radps<NAV_MIN_WZ_RADPS||r->max_wz_radps>NAV_MAX_WZ_RADPS||
       r->timeout_ms<NAV_MIN_DURATION_MS||r->timeout_ms>NAV_MAX_DURATION_MS||r->hold_position>1U) return 0U;
    if(r->command==8U)
        return (uint8_t)(r->request_id==visual_request_id && r->hold_position<=1U &&
            r->max_speed_mps<=NAV_VISUAL_MAX_SPEED && r->max_wz_radps<=0.3f &&
            r->timeout_ms<=NAV_VISUAL_TIMEOUT_MS && finite_float(r->x_m) &&
            finite_float(r->y_m) && finite_float(r->yaw_deg));
    if(r->command==6U)
        return (uint8_t)(finite_float(r->forward_m)&&finite_float(r->left_m)&&finite_float(r->yaw_deg)&&
            r->forward_m*r->forward_m+r->left_m*r->left_m<=r->max_speed_mps*r->max_speed_mps+1e-8f);
    if(r->command==7U)
        return (uint8_t)(r->forward_m==0.0f && r->left_m==0.0f &&
            valid_relative(r->forward_m,r->left_m,r->delta_yaw_deg));
    if(r->command==4U || r->command==5U)
        return valid_relative(r->forward_m,r->left_m,r->delta_yaw_deg);
    return (uint8_t)((r->command==1U || r->command==3U) &&
        finite_float(r->x_m)&&finite_float(r->y_m)&&finite_float(r->yaw_deg)&&
        fabsf(r->x_m)<=NAV_MAX_ABS_POSITION_M&&fabsf(r->y_m)<=NAV_MAX_ABS_POSITION_M);
}
/* 将相对距离目标换算为固定世界坐标；只在目标启动时锁定，避免目标追随当前位置。 */
static void resolve_goal(void) {
    if(relative_pending) {
        float s=sinf(g_ops_pose.yaw_rad), c=cosf(g_ops_pose.yaw_rad);
        goal.x_m=g_ops_pose.x_m+c*goal.forward_m-s*goal.left_m;
        goal.y_m=g_ops_pose.y_m-s*goal.forward_m-c*goal.left_m;
        goal.yaw_deg=g_ops_pose.yaw_deg+goal.delta_yaw_deg;
        relative_pending=0U;
    }
    g_ops_nav.target_x_m=goal.x_m; g_ops_nav.target_y_m=goal.y_m;
    g_ops_nav.target_yaw_deg=goal.yaw_deg;
}
void ops_nav_rx_error_isr(void) { ++rx_fault_epoch; }
/* 供底盘任务检查运行许可：定位新鲜、接收无新故障且导航任务心跳正常才允许运动。 */
uint8_t ops_nav_motion_permitted(uint32_t now) {
    return (uint8_t)(running && g_ops_pose.valid && seen_fault_epoch==rx_fault_epoch &&
        (uint32_t)(now-g_ops_pose.rx_tick)<=POSE_TIMEOUT_MS &&
        (uint32_t)(now-control_tick)<=NAV_CONTROL_TIMEOUT_MS);
}
/* 串口中断入口：仅把字节和接收时刻入队，不解析整帧、不控制电机。 */
void ops_nav_rx_byte_isr(uint8_t byte, uint32_t tick) {
    uint16_t next=(uint16_t)((head+1U)&(RX_SIZE-1U));
    if(next==tail) { ops_nav_rx_error_isr(); return; }
    rx[head].byte=byte; rx[head].tick=tick; __DMB(); head=next;
}
static uint8_t pop(rx_item_t *item) {
    if(tail==head) return 0U;
    __DMB(); *item=rx[tail]; __DMB(); tail=(uint16_t)((tail+1U)&(RX_SIZE-1U)); return 1U;
}
/* 校验完整帧的数值和位姿连续性，再更新g_ops_pose；接收单位为米、弧度。 */
static void accept(uint32_t tick) {
    float x,y,yaw;
    memcpy(&x,frame+1,4); memcpy(&y,frame+5,4); memcpy(&yaw,frame+9,4);
    if(!finite_float(x)||!finite_float(y)||!finite_float(yaw)||fabsf(x)>NAV_MAX_ABS_POSITION_M||fabsf(y)>NAV_MAX_ABS_POSITION_M) {
        ++g_ops_nav.frame_errors; streak=0U; return;
    }
    /* A fresh frame after a gap must not silently resume an old motion goal. */
    if(running && have_pose && (uint32_t)(tick-g_ops_pose.rx_tick)>POSE_TIMEOUT_MS)
        stop(OPS_NAV_LINK_LOST);
    if(running && have_pose) {
        float dt=(float)(uint32_t)(tick-g_ops_pose.rx_tick)*0.001f;
        float dx=x-g_ops_pose.x_m, dy=y-g_ops_pose.y_m;
        /* Reject reset/jump while moving; bounds are guards, not measured accuracy. */
        if(dx*dx+dy*dy > (NAV_JUMP_MARGIN_M+NAV_JUMP_SPEED_MPS*dt)*(NAV_JUMP_MARGIN_M+NAV_JUMP_SPEED_MPS*dt) ||
           fabsf(yaw-g_ops_pose.yaw_rad)>NAV_JUMP_YAW_MARGIN_RAD+NAV_JUMP_WZ_RADPS*dt) {
            ++g_ops_nav.rejected_jumps; streak=0U; have_pose=0U;
            g_ops_pose.valid=0U; stop(OPS_NAV_POSE_JUMP); return;
        }
    }
    if(!have_pose || (uint32_t)(tick-g_ops_pose.rx_tick)>POSE_TIMEOUT_MS) streak=0U;
    if(streak<NAV_STABLE_FRAMES) ++streak;
    g_ops_pose.x_m=x; g_ops_pose.y_m=y; g_ops_pose.yaw_rad=yaw;
    g_ops_pose.yaw_deg=yaw*(180.0f/PI_F); g_ops_pose.rx_tick=tick;
    ++g_ops_pose.frames; have_pose=1U;
}
/* 按原14字节OPS协议找帧、检查CRC；坏帧不刷新有效定位。 */
static void parse(rx_item_t item) {
    if(used && (uint32_t)(item.tick-last_byte_tick)>PARTIAL_TIMEOUT_MS) {
        used=0U; ++g_ops_nav.frame_errors; streak=0U;
    }
    last_byte_tick=item.tick;
    if(!used && item.byte!=0x5cU) return;
    frame[used++]=item.byte;
    if(used<sizeof(frame)) return;
    if(crc8(frame,13U)==frame[13]) { accept(item.tick); used=0U; }
    else {
        ++g_ops_nav.frame_errors; streak=0U;
        do { --used; memmove(frame,frame+1,used); } while(used && frame[0]!=0x5cU);
    }
}
/* 仅处理串口帧、CRC和新鲜度；不读目标邮箱、不生成运动命令。
 * 与ops_nav_step共用原接收实现；仍只允许StartTask04调用。 */
uint8_t ops_nav_receive_pose(uint32_t now) {
    uint16_t budget=RX_SIZE;
    rx_item_t item;
    if(seen_fault_epoch!=rx_fault_epoch) {
        taskENTER_CRITICAL();
        g_ops_nav.rx_errors+=rx_fault_epoch-seen_fault_epoch;
        seen_fault_epoch=rx_fault_epoch; tail=head;
        taskEXIT_CRITICAL();
        used=have_pose=streak=0U; g_ops_pose.valid=0U;
        if(arming) settling=0U; else stop(OPS_NAV_RX_FAULT);
    }
    while(budget-- && pop(&item)) parse(item);
    g_ops_pose.age_ms=have_pose ? (uint32_t)(now-g_ops_pose.rx_tick) : 0xffffffffU;
    g_ops_pose.valid=(uint8_t)(have_pose && streak>=NAV_STABLE_FRAMES && g_ops_pose.age_ms<=POSE_TIMEOUT_MS);
    return g_ops_pose.valid;
}
/* 导航唯一计算入口：先收帧及处理请求，再算位置/航向纠偏，输出车体系vx前进、vy左移(m/s)、wz逆时针(rad/s)。
 * 调用者StartTask04将输出交给原chassis_set_target；本函数不直接发送CAN。 */
void ops_nav_step(uint32_t now, uint8_t ready, float *vx, float *vy, float *wz) {
    ops_nav_command_t request;
    float ex,ey,ea,s,c,vx_world,vy_world,speed;
    uint32_t id;
    control_tick=now;
    *vx=*vy=*wz=0.0f;
    (void)ops_nav_receive_pose(now);
    if(running && (!g_ops_pose.valid || !ready)) stop(OPS_NAV_LINK_LOST);
    id=g_ops_goal.request_id;
    if(id!=g_ops_nav.ack_id) {
        __DMB(); request=g_ops_goal; __DMB();
        if(id==g_ops_goal.request_id) {
            g_ops_nav.ack_id=id;
            if(request.command==2U) stop(OPS_NAV_STOPPED);
            else if(!valid_request(&request)) stop(OPS_NAV_BAD_COMMAND);
            else if(!ready || ((request.command==1U || request.command==4U || request.command==6U || request.command==7U || request.command==8U) && !g_ops_pose.valid)) stop(OPS_NAV_LINK_LOST);
            else {
                goal=request; goal_at=now; settling=0U; holding=0U;
                relative_pending=(uint8_t)(request.command==4U || request.command==5U || request.command==7U);
                arming=(uint8_t)(request.command==3U || request.command==5U); running=(uint8_t)!arming;
                if(!arming) resolve_goal();
                g_ops_nav.state=arming?OPS_NAV_ARMING:OPS_NAV_RUNNING;
            }
        }
    }
    if(arming) {
        if(!ready || (uint32_t)(now-goal_at)>=NAV_ARM_WAIT_MS) { stop(OPS_NAV_LINK_LOST); goto done; }
        if(!g_ops_pose.valid) settling=0U;
        else if(!settling) { settling=1U; settle_at=now; settle_frame=g_ops_pose.frames; }
        else if((uint32_t)(now-settle_at)>=NAV_STABLE_MS && g_ops_pose.frames-settle_frame>=NAV_STABLE_FRAMES) {
            resolve_goal();
            arming=0U; running=1U; settling=0U; goal_at=now; g_ops_nav.state=OPS_NAV_RUNNING;
        }
        if(arming) goto done;
    }
    if(!running) {
        if(g_ops_nav.state<=OPS_NAV_IDLE) g_ops_nav.state=g_ops_pose.valid?OPS_NAV_IDLE:OPS_NAV_WAIT_POSE;
        goto done;
    }
    if(goal.command==8U) {
        pi_target_t target;
        float lateral, side_speed, forward, start_s, start_c;
        uint8_t chassis_xy=goal.hold_position && chassis_xy_request==goal.request_id;
        pi_link_get_alignment_target(&target, supervised_request==goal.request_id ?
                                     visual_binding.task==PI_TASK_BLOCK : chassis_xy);
        /* Only the KEY XY coordinator supervises this exact continuous request. */
        if(!(goal.hold_position && supervised_request==goal.request_id) &&
           (uint32_t)(now-goal_at)>=goal.timeout_ms) { stop(OPS_NAV_GOAL_TIMEOUT); goto done; }
        /* Keep the same visual request and its original deadline, with zero output. */
        if(chassis_xy && !target.valid && pi_link_heartbeat_online() &&
           ((visual_binding.task==PI_TASK_RING && pi_link_c_ring_paused()) ||
            (visual_binding.task==PI_TASK_BLOCK && pi_link_block_paused()))) {
            settling=0U;g_ops_nav.state=OPS_NAV_RUNNING;goto done;
        }
        if(goal.hold_position && supervised_request==goal.request_id && pi_link_heartbeat_online() &&
           (visual_paused || !target.valid || target.color!=visual_binding.color)) {
            settling=0U;g_ops_nav.state=OPS_NAV_RUNNING;goto done;
        }
        if(!pi_link_heartbeat_online() || !target.valid || target.source_type!=7U ||
           target.task_generation!=visual_binding.task_generation ||
           target.task!=visual_binding.task || target.color!=visual_binding.color) {
            stop(OPS_NAV_LINK_LOST); goto done;
        }
        start_s=sinf(goal.yaw_deg*(PI_F/180.0f)); start_c=cosf(goal.yaw_deg*(PI_F/180.0f));
        ex=goal.x_m-g_ops_pose.x_m; ey=goal.y_m-g_ops_pose.y_m;
        lateral=-start_s*ex-start_c*ey;
        ea=wrap(goal.yaw_deg*(PI_F/180.0f)-g_ops_pose.yaw_rad);
        g_ops_nav.error_x_m=ex; g_ops_nav.error_y_m=ey;
        g_ops_nav.error_yaw_deg=ea*(180.0f/PI_F);
        if(abs(target.dx)<NAV_VISUAL_LIMIT_PX &&
           (chassis_xy ? abs(target.dy)<NAV_VISUAL_LIMIT_PX : fabsf(lateral)<=POSITION_TOLERANCE_M) &&
           fabsf(ea)<=NAV_YAW_TOLERANCE_DEG*(PI_F/180.0f)) {
            if(!settling) { settling=1U; settle_at=now; settle_frame=g_ops_pose.frames; }
            if((uint32_t)(now-settle_at)>=NAV_STABLE_MS && g_ops_pose.frames-settle_frame>=NAV_STABLE_FRAMES) {
                if(goal.hold_position) g_ops_nav.state=OPS_NAV_HOLDING;
                else stop(OPS_NAV_REACHED);
            }
            goto done;
        }
        settling=0U;
        g_ops_nav.state=OPS_NAV_RUNNING;
        *wz=limit(NAV_YAW_KP*ea,goal.max_wz_radps);
        if(fabsf(ea)>NAV_TRANSLATION_YAW_LIMIT_DEG*(PI_F/180.0f)) goto done;
        forward=abs(target.dx)<NAV_VISUAL_LIMIT_PX?0.0f:limit(NAV_VISUAL_KP*target.dx,goal.max_speed_mps);
        if(chassis_xy) {
            /* Both translations use visual error. OPS holds heading only. */
            side_speed=abs(target.dy)<NAV_VISUAL_LIMIT_PX?0.0f:limit(
                CPI_KEY_CHASSIS_DY_SIGN*NAV_VISUAL_KP*target.dy,CPI_KEY_CHASSIS_Y_MAX_MPS);
        } else {
            side_speed=fabsf(lateral)<=POSITION_TOLERANCE_M?0.0f:limit(NAV_POSITION_KP*lateral,goal.max_speed_mps);
            if(side_speed!=0.0f && fabsf(side_speed)<MIN_TRANSLATION_MPS)
                side_speed=side_speed>0.0f?MIN_TRANSLATION_MPS:-MIN_TRANSLATION_MPS;
        }
        s=sinf(ea); c=cosf(ea);
        *vx=c*forward-s*side_speed; *vy=s*forward+c*side_speed;
        speed=sqrtf((*vx)*(*vx)+(*vy)*(*vy));
        if(speed>goal.max_speed_mps) { *vx*=goal.max_speed_mps/speed; *vy*=goal.max_speed_mps/speed; }
        goto done;
    }
    if(goal.command==6U) {
        if((uint32_t)(now-goal_at)>=goal.timeout_ms) { stop(OPS_NAV_STOPPED); goto done; }
        ea=wrap(goal.yaw_deg*(PI_F/180.0f)-g_ops_pose.yaw_rad);
        g_ops_nav.error_x_m=g_ops_nav.error_y_m=0.0f;
        g_ops_nav.error_yaw_deg=ea*(180.0f/PI_F);
        *wz=limit(NAV_YAW_KP*ea,goal.max_wz_radps);
        /* Fixed OPS/world X/Y direction, no XY position correction. */
        if(fabsf(ea)<=NAV_TRANSLATION_YAW_LIMIT_DEG*(PI_F/180.0f)) {
            s=sinf(g_ops_pose.yaw_rad); c=cosf(g_ops_pose.yaw_rad);
            *vx=c*goal.left_m-s*goal.forward_m;
            *vy=-s*goal.left_m-c*goal.forward_m;
        }
        goto done;
    }
    if(!holding && (uint32_t)(now-goal_at)>=goal.timeout_ms) { stop(OPS_NAV_GOAL_TIMEOUT); goto done; }
    ex=goal.x_m-g_ops_pose.x_m; ey=goal.y_m-g_ops_pose.y_m;
    ea=wrap(goal.yaw_deg*(PI_F/180.0f)-g_ops_pose.yaw_rad);
    g_ops_nav.error_x_m=ex; g_ops_nav.error_y_m=ey; g_ops_nav.error_yaw_deg=ea*(180.0f/PI_F);
    if(ex*ex+ey*ey<=POSITION_TOLERANCE_M*POSITION_TOLERANCE_M && fabsf(ea)<=NAV_YAW_TOLERANCE_DEG*(PI_F/180.0f)) {
        if(!settling) { settling=1U; settle_at=now; settle_frame=g_ops_pose.frames; }
        if((uint32_t)(now-settle_at)>=NAV_STABLE_MS && g_ops_pose.frames-settle_frame>=NAV_STABLE_FRAMES) {
            if(goal.hold_position) { holding=1U; g_ops_nav.state=OPS_NAV_HOLDING; }
            else stop(OPS_NAV_REACHED);
        }
        goto done;
    }
    /* A disturbance starts one bounded correction, not a new target. */
    if(holding) { holding=0U; goal_at=now; }
    g_ops_nav.state=OPS_NAV_RUNNING;
    settling=0U;
    *wz=limit(NAV_YAW_KP*ea,goal.max_wz_radps);
    /* Large heading errors: align first; small errors: translate and correct yaw together. */
    if(goal.command!=7U && fabsf(ea)>NAV_TRANSLATION_YAW_LIMIT_DEG*(PI_F/180.0f)) goto done;
    vx_world=NAV_X_CORRECTION_SIGN*NAV_POSITION_KP*ex;
    vy_world=NAV_Y_CORRECTION_SIGN*NAV_POSITION_KP*ey;
    speed=sqrtf(vx_world*vx_world+vy_world*vy_world);
    if(goal.command==7U) {
        /* 旋转时全程保持起始位置；容差内不追逐定位噪声。 */
        float correction=0.0f;
        if(ex*ex+ey*ey>POSITION_TOLERANCE_M*POSITION_TOLERANCE_M && speed>0.0f) {
            correction=speed<NAV_ROTATE_MIN_CORRECTION_MPS?NAV_ROTATE_MIN_CORRECTION_MPS:speed;
            if(correction>goal.max_speed_mps) correction=goal.max_speed_mps;
        }
        if(speed>0.0f) { vx_world*=correction/speed; vy_world*=correction/speed; }
    }
    else if(speed>goal.max_speed_mps) { vx_world*=goal.max_speed_mps/speed; vy_world*=goal.max_speed_mps/speed; }
    else if(speed>POSITION_TOLERANCE_M && speed<MIN_TRANSLATION_MPS) {
        vx_world*=MIN_TRANSLATION_MPS/speed; vy_world*=MIN_TRANSLATION_MPS/speed;
    }
    /* OPS world +X forward, +Y right at yaw=0; body vx forward, vy left. */
    s=sinf(g_ops_pose.yaw_rad); c=cosf(g_ops_pose.yaw_rad);
    *vx=c*vx_world-s*vy_world;
    *vy=-s*vx_world-c*vy_world;
done:
    catch_poll(ready);
    place_poll(ready);
    stacking_poll(ready);
    route_poll(now,ready);
    g_ops_nav.vx_forward_mps=*vx; g_ops_nav.vy_left_mps=*vy; g_ops_nav.wz_ccw_radps=*wz;
}
void ops_nav_QRcode(void){
    ops_nav_hold(NAV_MM_TO_M(QRcode_X_MM),NAV_MM_TO_M(QRcode_Y_MM));
}
/* Boot selection only: call once in main, before starting the scheduler.
 * KEY readiness service and ops_nav_step own every actual request. */
void ops_nav_Catch(void) {
    if(g_ops_catch_state!=OPS_CATCH_IDLE) return;
    if(g_ops_stacking_state>=OPS_STACKING_FIRST && g_ops_stacking_state<=OPS_STACKING_LAST) return;
    if(g_ops_place_state>=OPS_PLACE_ROTATE1 && g_ops_place_state<=OPS_PLACE_ROTATE2) return;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) g_ops_place_state=OPS_PLACE_IDLE;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) g_ops_stacking_state=OPS_STACKING_IDLE;
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) g_ops_route_state=OPS_ROUTE_IDLE;
    straight_axis=0U;
    g_ops_catch_state=OPS_CATCH_WAIT_KEY;
}
static uint32_t ops_nav_Catch_1(void) {
    return ops_nav_move_to(NAV_MM_TO_M(Catch_X_MM_1),NAV_MM_TO_M(Catch_Y_MM_1),g_ops_pose.yaw_deg);
}
static uint32_t ops_nav_Catch_2(void) {
    return ops_nav_move_to(NAV_MM_TO_M(Catch_X_MM_2),NAV_MM_TO_M(Catch_Y_MM_2),g_ops_nav.target_yaw_deg);
}
/* Called only by the existing navigation owner. No blocking waits or new task. */
static void catch_poll(uint8_t ready) {
    uint32_t next=0U;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) {
        if(g_ops_debug_key_state>=3U) g_ops_catch_state=OPS_CATCH_FAILED;
        return;
    }
    if(g_ops_catch_state<OPS_CATCH_FIRST || g_ops_catch_state>OPS_CATCH_LAST) return;
    if(!ready || !g_ops_pose.valid || g_ops_goal.request_id!=catch_request_id) {
        g_ops_catch_state=OPS_CATCH_FAILED; return;
    }
    if(g_ops_nav.ack_id!=catch_request_id) return; /* Request not consumed yet. */
    if(g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return;
    if(g_ops_nav.state!=OPS_NAV_REACHED) {
        g_ops_catch_state=OPS_CATCH_FAILED; return;
    }
    if(g_ops_catch_state==OPS_CATCH_LAST) {
        g_ops_catch_state=OPS_CATCH_DONE; return;
    }
    if(g_ops_catch_state==OPS_CATCH_FIRST)
        next=ops_nav_rotate_in_place(Catch_middle_rotate_Yaw);
    else next=ops_nav_Catch_2();
    if(!next) { g_ops_catch_state=OPS_CATCH_FAILED; return; }
    catch_request_id=next;
    ++g_ops_catch_state;
}
/* Select before the scheduler starts, just like ops_nav_Catch/ops_nav_hold. */
void ops_nav_Place(void) {
    if(g_ops_place_state!=OPS_PLACE_IDLE) return;
    if(g_ops_stacking_state>=OPS_STACKING_FIRST && g_ops_stacking_state<=OPS_STACKING_LAST) return;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) g_ops_stacking_state=OPS_STACKING_IDLE;
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) g_ops_route_state=OPS_ROUTE_IDLE;
    if(g_ops_catch_state>=OPS_CATCH_FIRST && g_ops_catch_state<=OPS_CATCH_LAST) return;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) g_ops_catch_state=OPS_CATCH_IDLE;
    straight_axis=0U;
    g_ops_place_state=OPS_PLACE_WAIT_KEY;
}
static void place_poll(uint8_t ready) {
    uint32_t next=0U;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) {
        if(g_ops_debug_key_state>=3U) g_ops_place_state=OPS_PLACE_FAILED;
        return;
    }
    if(g_ops_place_state<OPS_PLACE_ROTATE1 || g_ops_place_state>OPS_PLACE_ROTATE2) return;
    if(!ready || !g_ops_pose.valid || g_ops_goal.request_id!=place_request_id) {
        g_ops_place_state=OPS_PLACE_FAILED; return;
    }
    if(g_ops_nav.ack_id!=place_request_id) return;
    if(g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return;
    if(g_ops_nav.state!=OPS_NAV_REACHED) {
        g_ops_place_state=OPS_PLACE_FAILED; return;
    }
    if(g_ops_place_state==OPS_PLACE_ROTATE2) {
        g_ops_place_state=OPS_PLACE_DONE; return;
    }
    if(g_ops_place_state==OPS_PLACE_ROTATE1)
        next=ops_nav_move_to(NAV_MM_TO_M(Place_X_MM),NAV_MM_TO_M(Place_Y_MM),g_ops_nav.target_yaw_deg);
    else next=ops_nav_rotate_in_place(Place_rotate_Yaw2);
    if(!next) { g_ops_place_state=OPS_PLACE_FAILED; return; }
    place_request_id=next;
    ++g_ops_place_state;
}




/* Boot selection only: call once in main, before starting the scheduler.
 * KEY readiness service and ops_nav_step own every actual request. */
void ops_nav_stacking(void) {
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) g_ops_route_state=OPS_ROUTE_IDLE;
    if(g_ops_stacking_state!=OPS_STACKING_IDLE) return;
    if(g_ops_catch_state>=OPS_CATCH_FIRST && g_ops_catch_state<=OPS_CATCH_LAST) return;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) g_ops_catch_state=OPS_CATCH_IDLE;
    if(g_ops_place_state>=OPS_PLACE_ROTATE1 && g_ops_place_state<=OPS_PLACE_ROTATE2) return;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) g_ops_place_state=OPS_PLACE_IDLE;
    straight_axis=0U;
    g_ops_stacking_state=OPS_STACKING_WAIT_KEY;
}
static uint32_t ops_nav_stacking_1(void) {
    return ops_nav_move_to(NAV_MM_TO_M(Stacking_X_MM_1),NAV_MM_TO_M(Stacking_Y_MM_1),g_ops_pose.yaw_deg);
}
static uint32_t ops_nav_stacking_2(void) {
    return ops_nav_move_to(NAV_MM_TO_M(Stacking_X_MM_2),NAV_MM_TO_M(Stacking_Y_MM_2),g_ops_nav.target_yaw_deg);
}
/* Called only by the existing navigation owner. No blocking waits or new task. */
static void stacking_poll(uint8_t ready) {
    uint32_t next=0U;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) {
        if(g_ops_debug_key_state>=3U) g_ops_stacking_state=OPS_STACKING_FAILED;
        return;
    }
    if(g_ops_stacking_state<OPS_STACKING_FIRST || g_ops_stacking_state>OPS_STACKING_LAST) return;
    if(!ready || !g_ops_pose.valid || g_ops_goal.request_id!=stacking_request_id) {
        g_ops_stacking_state=OPS_STACKING_FAILED; return;
    }
    if(g_ops_nav.ack_id!=stacking_request_id) return; /* Request not consumed yet. */
    if(g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return;
    if(g_ops_nav.state!=OPS_NAV_REACHED) {
        g_ops_stacking_state=OPS_STACKING_FAILED; return;
    }
    if(g_ops_stacking_state==OPS_STACKING_LAST) {
        g_ops_stacking_state=OPS_STACKING_DONE; return;
    }
    if(g_ops_stacking_state==OPS_STACKING_FIRST)
        next=ops_nav_rotate_in_place(Stacking_middle_rotate_Yaw);
    else next=ops_nav_stacking_2();
    if(!next) { g_ops_stacking_state=OPS_STACKING_FAILED; return; }
    stacking_request_id=next;
    ++g_ops_stacking_state;
}

/* One selected boot route, all goals executed by the existing navigation owner. */
void ops_nav_test_route(void) {
    if(g_ops_route_state!=OPS_ROUTE_IDLE) return;
    if((g_ops_catch_state>=OPS_CATCH_FIRST && g_ops_catch_state<=OPS_CATCH_LAST) ||
       (g_ops_place_state>=OPS_PLACE_ROTATE1 && g_ops_place_state<=OPS_PLACE_ROTATE2) ||
       (g_ops_stacking_state>=OPS_STACKING_FIRST && g_ops_stacking_state<=OPS_STACKING_LAST)) return;
    if(g_ops_catch_state==OPS_CATCH_WAIT_KEY) g_ops_catch_state=OPS_CATCH_IDLE;
    if(g_ops_place_state==OPS_PLACE_WAIT_KEY) g_ops_place_state=OPS_PLACE_IDLE;
    if(g_ops_stacking_state==OPS_STACKING_WAIT_KEY) g_ops_stacking_state=OPS_STACKING_IDLE;
    straight_axis=0U; g_ops_route_step=0U; route_dwelling=0U;
    g_ops_route_state=OPS_ROUTE_WAIT_KEY;
}
static uint32_t route_submit(void) {
    float yaw=g_ops_route_step?g_ops_nav.target_yaw_deg:g_ops_pose.yaw_deg;
    switch(g_ops_route_step) {
        case 0: return ops_nav_hold_at(NAV_MM_TO_M(QRcode_X_MM),NAV_MM_TO_M(QRcode_Y_MM),yaw);
        case 1: return ops_nav_hold_at(NAV_MM_TO_M(Catch_X_MM_1),NAV_MM_TO_M(Catch_Y_MM_1),yaw);
        case 2: return ops_nav_rotate_in_place(Catch_middle_rotate_Yaw);
        case 3: return ops_nav_hold_at(NAV_MM_TO_M(Catch_X_MM_2),NAV_MM_TO_M(Catch_Y_MM_2),yaw);
        case 4: return ops_nav_rotate_in_place(Place_rotate_Yaw1);
        case 5: return ops_nav_hold_at(NAV_MM_TO_M(Place_X_MM),NAV_MM_TO_M(Place_Y_MM),yaw);
        case 6: return ops_nav_rotate_in_place(Place_rotate_Yaw2);
        case 7: return ops_nav_hold_at(NAV_MM_TO_M(Stacking_X_MM_1),NAV_MM_TO_M(Stacking_Y_MM_1),yaw);
        case 8: return ops_nav_rotate_in_place(Stacking_middle_rotate_Yaw);
        case 9: return ops_nav_hold_at(NAV_MM_TO_M(Stacking_X_MM_2),NAV_MM_TO_M(Stacking_Y_MM_2),yaw);
        default: return 0U;
    }
}
static void route_poll(uint32_t now, uint8_t ready) {
    uint8_t rotation;
    if(g_ops_route_state==OPS_ROUTE_WAIT_KEY) {
        if(g_ops_debug_key_state>=3U) g_ops_route_state=OPS_ROUTE_FAILED;
        return;
    }
    if(g_ops_route_state<OPS_ROUTE_RUNNING || g_ops_route_state>OPS_ROUTE_FINAL_HOLD) return;
    if(!ready || !g_ops_pose.valid || g_ops_goal.request_id!=route_request_id) {
        g_ops_route_state=OPS_ROUTE_FAILED; return;
    }
    if(g_ops_nav.ack_id!=route_request_id) return;
    if(g_ops_nav.state!=OPS_NAV_RUNNING && g_ops_nav.state!=OPS_NAV_HOLDING &&
       g_ops_nav.state!=OPS_NAV_REACHED) { g_ops_route_state=OPS_ROUTE_FAILED; return; }
    if(g_ops_route_state==OPS_ROUTE_FINAL_HOLD) return;
    rotation=(uint8_t)(g_ops_route_step==2U || g_ops_route_step==4U ||
                       g_ops_route_step==6U || g_ops_route_step==8U);
    if(rotation) {
        if(g_ops_nav.state!=OPS_NAV_REACHED) return;
    } else {
        if(g_ops_nav.state!=OPS_NAV_HOLDING) {
            route_dwelling=0U; g_ops_route_state=OPS_ROUTE_RUNNING; return;
        }
        if(!route_dwelling) { route_dwelling=1U; route_dwell_at=now; }
        g_ops_route_state=OPS_ROUTE_DWELL;
        if((uint32_t)(now-route_dwell_at)<NAV_ROUTE_DWELL_MS) return;
        if(g_ops_route_step==9U) { g_ops_route_state=OPS_ROUTE_FINAL_HOLD; return; }
        /* Deliberate handoff of our held goal; no external target is overwritten. */
        stop(OPS_NAV_REACHED);
    }
    ++g_ops_route_step; route_dwelling=0U;
    route_request_id=route_submit();
    g_ops_route_state=route_request_id?OPS_ROUTE_RUNNING:OPS_ROUTE_FAILED;
}
