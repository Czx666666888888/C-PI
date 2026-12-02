/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * POSE_TIMEOUT_MS：位姿过期时间(ms)；PARTIAL_TIMEOUT_MS：半帧字节间隔超时(ms)；RX_SIZE：接收槽数，须保持环形索引约束。
 * POSITION_TOLERANCE_M：到位距离(m)；MIN_TRANSLATION_MPS：低速纠偏下限(m/s)，需配合chassis.c停车死区。
 * ops_nav_step内位置比例为1/s(vx_world=ex、vy_world=ey)，航向比例2/s(limit(2*ea,...))，修改航向需同时看定时直行分支。
 * 航向到位2度，平移允许航向误差15度；稳定到位200ms且至少两帧更新。这些是函数内字面量，不是另有同名宏。
 * submit_absolute：绝对目标默认限速1m/s、限角速1rad/s、超时10000ms；调试邮箱初值与此独立，不能只改邮箱初值。
 * valid_request/gyro_straight：允许速度0.02..2m/s、角速0.05..1rad/s、持续500..60000ms；绝对XY限±100m，相对平移限5m、转角±180度。
 * g_ops_goal：目标x_m/y_m(m)、yaw_deg(度)、max_speed_mps(m/s)、max_wz_radps(rad/s)、timeout_ms(ms)、hold_position(0/1)。
 * 调试下发先填字段/command，最后递增request_id；command=2停止。g_ops_pose/g_ops_nav是反馈状态，不是调参入口。
 * KEY等待5000ms，定位稳定200ms/两帧；延迟启动等待2000ms；定时直行角速上限0.3rad/s，目标/时长由main配置。
 * ops_nav_motion_permitted的40ms是控制更新超时；运动跳变界限为0.05+3*dt(m)、0.15+8*dt(rad)，dt为秒。
 * OPS世界+Y前进、+X向左、逆时针yaw为正；输出车体vx前进/vy左移。14字节帧、0x5c、CRC8是协议常量，不作调参。
 * 导航限速之后还经过chassis.c速度环/轮速限制，不能把导航上限当成实测车速。
 */
#include "ops_navigation.h"
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define RX_SIZE 256U
#define POSE_TIMEOUT_MS 150U
#define PARTIAL_TIMEOUT_MS 30U
#define POSITION_TOLERANCE_M 0.005f
#define MIN_TRANSLATION_MPS 0.02f /* above the existing chassis 0.01m/s stop deadband */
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
volatile ops_nav_pose_t g_ops_pose;
volatile ops_nav_command_t g_ops_goal = {0,0,0,0.15f,0.4f,10000U,0,0,0.10f,0,0,0};
volatile ops_nav_debug_t g_ops_nav;
volatile uint32_t g_ops_debug_y10cm_trigger;
volatile uint32_t g_ops_debug_y10cm_request_id;
volatile uint32_t g_ops_debug_key_state;
static uint32_t key_at,key_stable_at,key_frames,key_request,key_rx_errors;
static uint8_t key_waiting,key_stable;
/* Boot configuration from main; consumed once after KEY and fresh OPS. */
static uint8_t straight_axis;
static float key_hold_x=0.0f,key_hold_y=0.10f;
/* main启动时配置KEY保持测试目标，单位米；不在此处启动电机。 */
uint8_t ops_nav_configure_hold_test(float x, float y) {
    if(x!=x || y!=y || fabsf(x)>100.0f || fabsf(y)>100.0f) return 0U;
    key_hold_x=x; key_hold_y=y; straight_axis=0U; return 1U;
}
static float straight_speed;
static uint32_t straight_duration;
/* 配置沿OPS世界Y轴的定时直行；只登记启动请求，实际运动由KEY后的任务执行，不含横向位置纠偏。 */
uint8_t ops_nav_gyro_straight_y(float speed, uint32_t duration_ms) {
    if((speed!=speed) || fabsf(speed)<0.02f || fabsf(speed)>2.0f ||
       duration_ms<500U || duration_ms>60000U) return 0U;
    straight_speed=speed; straight_duration=duration_ms; straight_axis=1U; return 1U;
}
/* 配置沿OPS世界X轴的定时直行；正速度沿初始左方，负速度反向，不是随车头变化的横移轴。 */
uint8_t ops_nav_gyro_straight_x(float speed, uint32_t duration_ms) {
    if(!ops_nav_gyro_straight_y(speed,duration_ms)) return 0U;
    straight_axis=2U; return 1U;
}

static uint8_t finite_float(float x) { return x == x && fabsf(x) <= 1.0e6f; }
static float limit(float x, float max) { return x > max ? max : x < -max ? -max : x; }
static float wrap(float x) {
    x = fmodf(x, 2.0f*PI_F);
    if (x > PI_F) x -= 2.0f*PI_F;
    if (x < -PI_F) x += 2.0f*PI_F;
    return x;
}
static uint8_t crc8(const uint8_t *p, uint8_t n) {
    uint8_t crc=0xffU, i;
    while(n--) { crc^=*p++; for(i=0;i<8;i++) crc=(uint8_t)((crc>>1)^((crc&1U)?0x8cU:0U)); }
    return crc;
}
static void stop(ops_nav_state_t state) {
    running=0U; holding=0U; arming=0U; settling=0U; relative_pending=0U; g_ops_nav.state=(uint32_t)state;
}
static uint8_t valid_relative(float forward, float left, float yaw) {
    return (uint8_t)(finite_float(forward) && finite_float(left) && finite_float(yaw) &&
        forward*forward+left*left<=25.0f && fabsf(yaw)<=180.0f);
}
/* 提交相对车体的距离/转角目标；距离单位米，角度单位度，返回请求ID，0表示未接受提交。 */
uint32_t ops_nav_move_relative(float forward, float left, float yaw) {
    uint32_t id=0U;
    if(!valid_relative(forward,left,yaw)) return 0U;
    taskENTER_CRITICAL();
    if(!running && !arming && g_ops_pose.valid && g_ops_goal.request_id==g_ops_nav.ack_id) {
        g_ops_goal.forward_m=forward; g_ops_goal.left_m=left; g_ops_goal.delta_yaw_deg=yaw;
        g_ops_goal.command=4U; g_ops_goal.hold_position=0U;
        id=g_ops_goal.request_id+1U; if(!id) id=1U;
        __DMB(); g_ops_goal.request_id=id;
    }
    taskEXIT_CRITICAL();
    return id;
}
uint32_t ops_nav_forward(float distance) { return ops_nav_move_relative(distance,0.0f,0.0f); }
/* 向目标邮箱提交绝对OPS坐标及航向；只发布请求，不在本函数直接发电机命令。 */
static uint32_t submit_absolute(float x, float y, float yaw_deg, uint32_t hold) {
    uint32_t id=0U;
    if(!finite_float(x)||!finite_float(y)||!finite_float(yaw_deg)||
       fabsf(x)>100.0f||fabsf(y)>100.0f) return 0U;
    taskENTER_CRITICAL();
    if(!running && !arming && g_ops_pose.valid && g_ops_goal.request_id==g_ops_nav.ack_id) {
        g_ops_goal.x_m=x; g_ops_goal.y_m=y; g_ops_goal.yaw_deg=yaw_deg;
        g_ops_goal.max_speed_mps=1.0f; g_ops_goal.max_wz_radps=1.0f;
        g_ops_goal.timeout_ms=10000U; g_ops_goal.command=1U; g_ops_goal.hold_position=hold;
        id=g_ops_goal.request_id+1U; if(!id) id=1U;
        __DMB(); g_ops_goal.request_id=id;
    }
    taskEXIT_CRITICAL();
    return id;
}
/* 一次到位接口：目标为世界坐标米和航向度，到位后结束本次导航。 */
uint32_t ops_nav_move_to(float x, float y, float yaw_deg) {
    return submit_absolute(x,y,yaw_deg,0U);
}
/* 持续保持接口：到位后保留固定目标，偏离后再次修正；故障或明确停止会解除保持。 */
uint32_t ops_nav_hold_at(float x, float y, float yaw_deg) {
    return submit_absolute(x,y,yaw_deg,1U);
}
uint32_t ops_nav_debug_y10cm(void) {
    return ops_nav_hold_at(0.0f,0.10f,g_ops_pose.yaw_deg);
}
void ops_nav_debug_poll(void) {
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
    if((uint32_t)(now-key_at)>=5000U) {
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
    if((uint32_t)(now-key_stable_at)>=200U && g_ops_pose.frames-key_frames>=2U) {
        key_waiting=0U; /* consume before queueing: never automatically retry */
        if(straight_axis) {
            g_ops_goal.forward_m=straight_axis==1U?straight_speed:0.0f;
            g_ops_goal.left_m=straight_axis==2U?straight_speed:0.0f;
            g_ops_goal.yaw_deg=g_ops_pose.yaw_deg;
            g_ops_goal.max_speed_mps=fabsf(straight_speed); g_ops_goal.max_wz_radps=0.3f;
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
       r->max_speed_mps<0.02f||r->max_speed_mps>2.0f||r->max_wz_radps<0.05f||r->max_wz_radps>1.0f||
       r->timeout_ms<500U||r->timeout_ms>60000U||r->hold_position>1U) return 0U;
    if(r->command==6U)
        return (uint8_t)(finite_float(r->forward_m)&&finite_float(r->left_m)&&finite_float(r->yaw_deg)&&
            r->forward_m*r->forward_m+r->left_m*r->left_m<=r->max_speed_mps*r->max_speed_mps+1e-8f);
    if(r->command==4U || r->command==5U)
        return valid_relative(r->forward_m,r->left_m,r->delta_yaw_deg);
    return (uint8_t)((r->command==1U || r->command==3U) &&
        finite_float(r->x_m)&&finite_float(r->y_m)&&finite_float(r->yaw_deg)&&
        fabsf(r->x_m)<=100.0f&&fabsf(r->y_m)<=100.0f);
}
/* 将相对距离目标换算为固定世界坐标；只在目标启动时锁定，避免目标追随当前位置。 */
static void resolve_goal(void) {
    if(relative_pending) {
        float s=sinf(g_ops_pose.yaw_rad), c=cosf(g_ops_pose.yaw_rad);
        goal.x_m=g_ops_pose.x_m+s*goal.forward_m+c*goal.left_m;
        goal.y_m=g_ops_pose.y_m+c*goal.forward_m-s*goal.left_m;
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
        (uint32_t)(now-control_tick)<=40U);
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
    if(!finite_float(x)||!finite_float(y)||!finite_float(yaw)||fabsf(x)>100.0f||fabsf(y)>100.0f) {
        ++g_ops_nav.frame_errors; streak=0U; return;
    }
    /* A fresh frame after a gap must not silently resume an old motion goal. */
    if(running && have_pose && (uint32_t)(tick-g_ops_pose.rx_tick)>POSE_TIMEOUT_MS)
        stop(OPS_NAV_LINK_LOST);
    if(running && have_pose) {
        float dt=(float)(uint32_t)(tick-g_ops_pose.rx_tick)*0.001f;
        float dx=x-g_ops_pose.x_m, dy=y-g_ops_pose.y_m;
        /* Reject reset/jump while moving; bounds are guards, not measured accuracy. */
        if(dx*dx+dy*dy > (0.05f+3.0f*dt)*(0.05f+3.0f*dt) ||
           fabsf(yaw-g_ops_pose.yaw_rad)>0.15f+8.0f*dt) {
            ++g_ops_nav.rejected_jumps; streak=0U; have_pose=0U;
            g_ops_pose.valid=0U; stop(OPS_NAV_POSE_JUMP); return;
        }
    }
    if(!have_pose || (uint32_t)(tick-g_ops_pose.rx_tick)>POSE_TIMEOUT_MS) streak=0U;
    if(streak<2U) ++streak;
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
/* 导航唯一计算入口：先收帧及处理请求，再算位置/航向纠偏，输出车体系vx前进、vy左移(m/s)、wz逆时针(rad/s)。
 * 调用者StartTask04将输出交给原chassis_set_target；本函数不直接发送CAN。 */
void ops_nav_step(uint32_t now, uint8_t ready, float *vx, float *vy, float *wz) {
    uint16_t budget=RX_SIZE;
    rx_item_t item;
    ops_nav_command_t request;
    float ex,ey,ea,s,c,vx_world,vy_world,speed;
    uint32_t id;
    control_tick=now;
    *vx=*vy=*wz=0.0f;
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
    g_ops_pose.valid=(uint8_t)(have_pose && streak>=2U && g_ops_pose.age_ms<=POSE_TIMEOUT_MS);
    if(running && (!g_ops_pose.valid || !ready)) stop(OPS_NAV_LINK_LOST);
    id=g_ops_goal.request_id;
    if(id!=g_ops_nav.ack_id) {
        __DMB(); request=g_ops_goal; __DMB();
        if(id==g_ops_goal.request_id) {
            g_ops_nav.ack_id=id;
            if(request.command==2U) stop(OPS_NAV_STOPPED);
            else if(!valid_request(&request)) stop(OPS_NAV_BAD_COMMAND);
            else if(!ready || ((request.command==1U || request.command==4U || request.command==6U) && !g_ops_pose.valid)) stop(OPS_NAV_LINK_LOST);
            else {
                goal=request; goal_at=now; settling=0U; holding=0U;
                relative_pending=(uint8_t)(request.command==4U || request.command==5U);
                arming=(uint8_t)(request.command==3U || request.command==5U); running=(uint8_t)!arming;
                if(!arming) resolve_goal();
                g_ops_nav.state=arming?OPS_NAV_ARMING:OPS_NAV_RUNNING;
            }
        }
    }
    if(arming) {
        if(!ready || (uint32_t)(now-goal_at)>=2000U) { stop(OPS_NAV_LINK_LOST); goto done; }
        if(!g_ops_pose.valid) settling=0U;
        else if(!settling) { settling=1U; settle_at=now; settle_frame=g_ops_pose.frames; }
        else if((uint32_t)(now-settle_at)>=200U && g_ops_pose.frames-settle_frame>=2U) {
            resolve_goal();
            arming=0U; running=1U; settling=0U; goal_at=now; g_ops_nav.state=OPS_NAV_RUNNING;
        }
        if(arming) goto done;
    }
    if(!running) {
        if(g_ops_nav.state<=OPS_NAV_IDLE) g_ops_nav.state=g_ops_pose.valid?OPS_NAV_IDLE:OPS_NAV_WAIT_POSE;
        goto done;
    }
    if(goal.command==6U) {
        if((uint32_t)(now-goal_at)>=goal.timeout_ms) { stop(OPS_NAV_STOPPED); goto done; }
        ea=wrap(goal.yaw_deg*(PI_F/180.0f)-g_ops_pose.yaw_rad);
        g_ops_nav.error_x_m=g_ops_nav.error_y_m=0.0f;
        g_ops_nav.error_yaw_deg=ea*(180.0f/PI_F);
        *wz=limit(2.0f*ea,goal.max_wz_radps);
        /* Fixed OPS/world X/Y direction, no XY position correction. */
        if(fabsf(ea)<=15.0f*(PI_F/180.0f)) {
            s=sinf(g_ops_pose.yaw_rad); c=cosf(g_ops_pose.yaw_rad);
            *vx=s*goal.left_m+c*goal.forward_m;
            *vy=c*goal.left_m-s*goal.forward_m;
        }
        goto done;
    }
    if(!holding && (uint32_t)(now-goal_at)>=goal.timeout_ms) { stop(OPS_NAV_GOAL_TIMEOUT); goto done; }
    ex=goal.x_m-g_ops_pose.x_m; ey=goal.y_m-g_ops_pose.y_m;
    ea=wrap(goal.yaw_deg*(PI_F/180.0f)-g_ops_pose.yaw_rad);
    g_ops_nav.error_x_m=ex; g_ops_nav.error_y_m=ey; g_ops_nav.error_yaw_deg=ea*(180.0f/PI_F);
    if(ex*ex+ey*ey<=POSITION_TOLERANCE_M*POSITION_TOLERANCE_M && fabsf(ea)<=2.0f*(PI_F/180.0f)) {
        if(!settling) { settling=1U; settle_at=now; settle_frame=g_ops_pose.frames; }
        if((uint32_t)(now-settle_at)>=200U && g_ops_pose.frames-settle_frame>=2U) {
            if(goal.hold_position) { holding=1U; g_ops_nav.state=OPS_NAV_HOLDING; }
            else stop(OPS_NAV_REACHED);
        }
        goto done;
    }
    /* A disturbance starts one bounded correction, not a new target. */
    if(holding) { holding=0U; goal_at=now; }
    g_ops_nav.state=OPS_NAV_RUNNING;
    settling=0U;
    *wz=limit(2.0f*ea,goal.max_wz_radps);
    /* Large heading errors: align first; small errors: translate and correct yaw together. */
    if(fabsf(ea)>15.0f*(PI_F/180.0f)) goto done;
    vx_world=ex; vy_world=ey; /* position P gain: 1 / s */
    speed=sqrtf(vx_world*vx_world+vy_world*vy_world);
    if(speed>goal.max_speed_mps) { vx_world*=goal.max_speed_mps/speed; vy_world*=goal.max_speed_mps/speed; }
    else if(speed>POSITION_TOLERANCE_M && speed<MIN_TRANSLATION_MPS) {
        vx_world*=MIN_TRANSLATION_MPS/speed; vy_world*=MIN_TRANSLATION_MPS/speed;
    }
    /* Reported frame is +X left, +Y forward, physical yaw CCW positive.
     * C-board body command is vx forward, vy left. Do not use R(+yaw) XY here. */
    s=sinf(g_ops_pose.yaw_rad); c=cosf(g_ops_pose.yaw_rad);
    *vx=s*vx_world+c*vy_world;
    *vy=c*vx_world-s*vy_world;
done:
    g_ops_nav.vx_forward_mps=*vx; g_ops_nav.vy_left_mps=*vy; g_ops_nav.wz_ccw_radps=*wz;
}
