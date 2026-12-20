#include "competition_port.h"
#include "id6_position_test.h"
#include "id6_relative.h"
#include "competition_config.h"
#include "robot_control_config.h"
#include "ops_navigation.h"
#include "visual_xy_test.h"
#include "visual_y_align.h"
#include "6020_pid.h"
#include "bsp_can.h"
#include "chassis_can.h"
#include "X_V2.h"
#include "SG90.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* Task04 owns scheduler/OPS/XY; Task06 owns ALL actuator writes.
 * Mailboxes publish id/state LAST under a critical section. No ACK is completion.
 * SG90 dwell is an action only. No sensor confirms cargo. */
typedef struct {
    float pos, rpm;
    uint32_t pos_tick,vel_tick,frames,epoch,errors;
    uint8_t pos_seen,vel_seen;
#if CPI_AXIS_POSITION_TEST
    uint8_t pos_payload[5],vel_payload[3];
#endif
} axis_feedback_t;
static volatile axis_feedback_t feedback[2]; /* motor5 lift, motor6 reach */
/* Raw ID5 replies only. 0x100 distinguishes silence from status 00. */
#define ID5_NO_REPLY 0x100U
static volatile uint16_t enable_reply,move_reply;
static volatile uint16_t id5_rejected;
static volatile uint16_t rack_cfg,rack_ack,rack_home,rack_flags,rack_last_flags;
static volatile uint32_t rack_status_at;
static void rack_status_rx(uint16_t v,uint32_t now);
static volatile uint16_t rack_fd_reply; /* bit8 seen, bit9 rejected, low byte driver status */
static volatile uint8_t rack_fd_wait;
/* Raw OLED snapshot: Task04 publishes, display task only reads. */
#include "competition_recovery.h"
/* The nearest unambiguous cap, regardless of colour, while OPS holds R. */
typedef struct { uint32_t request,capture; int16_t dx,dy; uint8_t valid,color;uint16_t seq; uint8_t empty; } raw_aim_t;
static volatile raw_aim_t raw_aim;
static const char * volatile raw_stage;
static volatile int raw_reach10;
typedef struct {
    uint32_t request;

    int16_t dx,dy;
    uint8_t want,seen,match_ok;
    const char *stage,*last;
} raw_view_t;
static volatile raw_view_t raw_view;
/* One deadline per second-layer station, shared across observation and XY. */
#define STACK_WAIT_MS 3000U
typedef struct {
    uint32_t start,elapsed;
    float x,y;
    uint8_t active,slot,color,item,leg,seen,valid,gap,memory;
    int16_t dx,dy;
    const char *step;
} stack_watch_t;
static stack_watch_t stack_watch;
/* Task04 owns each OPS search leg through STOP acknowledgement. */
typedef struct {
    uint32_t id,at;
    float x,y;
    int16_t offset_mm;
    int8_t first,direction;
    uint8_t leg,stopping,started;
} c_search_t;
static c_search_t c_search;
/* Task04 owns this approach hold separately from the post-XY transfer hold. */
static struct {uint32_t id,stop,at;} view_ops;
typedef struct {float x,y,yaw,dx,dy,da,lx,ly,la;const char *why;} view_diag_t;
static volatile view_diag_t view_diag;
enum { VIEW_X=0x75011, VIEW_Y, VIEW_YAW, VIEW_ARM };
#define VIEW_POS_M .05f
#define VIEW_YAW_DEG 5.f
#define RING_SEARCH_RADIUS_M .15f
#define RING_SEARCH_LIMIT_M (RING_SEARCH_RADIUS_M + .03f)
/* Station alignment: search has separate limits. Preserve the first XY origin across target loss. */
#define STATION_XY_RETURN_M .25f /* Radial trigger, not a cumulative travel budget. */
#define C_MOTION_YAW_DEG 6.0f
#define C_HOLD_DRIFT_M .02f
#define C_TRANSFER_DRIFT_M .05f /* Radial drift during pickup and placement only. */
typedef struct {
    uint32_t hold_id;
    float start_x,start_y,offset,hold_x,hold_y;
    uint32_t returns;
    uint8_t origin_valid,returning,xy_resume;
    uint8_t phase,batch,item,tracking;
} c_guard_t;
static c_guard_t c_guard;
/* Field-frame OPS stop, committed only on mechanical placement success.
 * The QR item keeps its car slot (2-item) even when visiting in reverse. */
typedef struct {
    float x,y;
    uint8_t valid,color,item,batch;
} placement_t;
static placement_t placed_c[2][3],placed_t[2][3];

static uint8_t station_xy(const mission_request_t *q) {
    return q->action==ALIGN_SLOT || q->action==PICK_C;
}
static uint8_t numbered_ring(const mission_request_t *q) {
    return (q->phase==P_C_PLACE || (q->phase==P_T_PLACE && !q->batch)) &&
           (q->action==OBS_SLOT || q->action==ALIGN_SLOT);
}
static inline void remember_stop(const mission_request_t *q) {
    placement_t *p;
    if(q->batch>=2U || q->slot>=3U || !q->color || q->color>6U ||
       (q->action!=PLACE_C && q->action!=PLACE_T && q->action!=STACK_T)) return;
    p=q->action==PLACE_C?&placed_c[q->batch][q->slot]:&placed_t[q->batch][q->slot];
    p->x=c_guard.hold_x;p->y=c_guard.hold_y;
    p->color=q->color;p->batch=q->batch;p->item=q->item;p->valid=1;
}
/* Resolve at dispatch, after the corresponding placement has completed. */
static inline uint8_t recall_stop(mission_request_t *q) {
    uint8_t t=q->phase==P_T_PLACE && q->batch==1U;
    uint8_t slot;
    const placement_t *p;
    if(!t && q->phase!=P_C_PICK) return 1;
    if(q->kind==MC_NAV) {
        if(q->cross_zone || q->slot==(t?CP_N:CP_W)) return 1;
        slot=(uint8_t)(q->slot-(t?CP_T1:CP_C1));
    } else if((t && (q->action==ARM_VIEW || q->action==OBS_SLOT || q->action==ALIGN_SLOT)) ||
              (!t && q->action==PICK_C)) slot=q->slot;
    else return 1;
    if(slot>=3U || q->batch>=2U || q->item>=3U) return 0;
    p=t?&placed_t[0][slot]:&placed_c[q->batch][slot];
    if(!p->valid || p->color!=g_mission.colors[q->batch][q->item] ||
       (t?g_mission.store_slot_by_color[p->color]!=slot+1U:
          (p->batch!=q->batch || p->item!=q->item || g_mission.cslots[q->batch][q->item]!=slot))) return 0;
    q->x=p->x;q->y=p->y;
    return 1;
}
static volatile mission_request_t arm_box;
static volatile mission_result_t arm_result;
static volatile uint32_t task04_tick,task06_tick;
static volatile uint32_t arm_fault;
static volatile uint32_t arm_received_id;
static volatile uint8_t waiting_for_raw;
static volatile uint8_t arm_cancel,need_align,align_finished,align_released,arm_ready;
/* Captured once at the boundary fault, before the scheduler latches it. */
static struct {
    int32_t x_mm,y_mm,yaw_tenths,over_mm;
    uint8_t rect,side;
} road_failure;
static struct {
    const char *reason;
    float x,y,yaw,dx,dy,heading_error,offset;
} window_fault;
volatile uint32_t g_competition_stop;
volatile competition_fault_t g_competition_fault;
static volatile uint8_t arm_last_stage;
static uint8_t dispatched,qr_step,qr_locked,qr_task_sent,xy_started;
static uint32_t work_hold,xy_stop,hold_at;
static uint32_t nav_id,stable_at,stable_frames,qr_at,qr_session_at,xy_wait_at;
static uint32_t xy_id,expected_generation;
static uint8_t expected_pi_task,pi_bound;
static uint8_t stable,selector_set;

static char locked_code[16];

static uint32_t request_watch_at;

static const competition_config_t *cfg(void) {return &g_competition_config;}
static uint8_t fresh_axis(axis_feedback_t *a,uint8_t index,uint32_t *sample_at) {
    uint32_t now;
    taskENTER_CRITICAL();*a=feedback[index];taskEXIT_CRITICAL();
    /* The ISR may have published a newer tick while Task06 waited for CAN. */
    now=HAL_GetTick();*sample_at=now;
    return (uint8_t)(a->pos_seen && a->vel_seen && now-a->pos_tick<100U && now-a->vel_tick<100U);
}
/* A peer may publish its heartbeat after this task sampled now. */
static uint8_t peer_late(uint32_t now,uint32_t tick) {
    return (uint8_t)((int32_t)(now-tick)>=50);
}
/* Only cyclic traffic during transit may lose one packet. Never mask a
 * one-shot arm command, invalid pose, lost heartbeat or feedback fault. */
#include "competition_comm.h"
/* Task04 publishes live preflight inputs. */
typedef struct {
    uint8_t ok,seen,stable_ms,frames;
    uint32_t pos_age,vel_age;
} startup_view_t;
static volatile startup_view_t startup_view;
static void startup_sample(uint32_t now,uint8_t chassis,uint8_t ops,uint8_t pi,
                           uint8_t gm,uint8_t arm,uint32_t elapsed,uint32_t frames) {
    axis_feedback_t lift;
    startup_view_t v;
    (void)fresh_axis(&lift,0,&now);
    v.pos_age=lift.pos_seen?now-lift.pos_tick:UINT32_MAX;
    v.vel_age=lift.vel_seen?now-lift.vel_tick:UINT32_MAX;
    v.ok=(uint8_t)((chassis?1U:0U) | (ops?2U:0U) | (pi?4U:0U) |
        (v.pos_age<100U?8U:0U) |
        (v.vel_age<100U?16U:0U) |
        (gm?32U:0U) | (arm?64U:0U));
    v.seen=(uint8_t)(startup_view.seen | v.ok);
    v.stable_ms=(uint8_t)(elapsed>200U?200U:elapsed);
    v.frames=(uint8_t)(frames>2U?2U:frames);
    taskENTER_CRITICAL();startup_view=v;taskEXIT_CRITICAL();
}
void competition_can_feedback(CAN_HandleTypeDef *can,const CAN_RxHeaderTypeDef *h,const uint8_t d[8]) {
#if CPI_COMPETITION_ENABLE || CPI_AXIS_POSITION_TEST
    uint8_t index;uint32_t mag,now=HAL_GetTick();volatile axis_feedback_t *a;
    if(can->Instance!=CAN1 || h->IDE!=CAN_ID_EXT || h->RTR!=CAN_RTR_DATA ||
       (h->ExtId!=0x500U && h->ExtId!=0x600U)) return;
#if CPI_COMPETITION_ENABLE
    if(h->ExtId==0x600U && h->DLC==3U && d[2]==0x6BU) {
        uint16_t v=0x100U|d[1];
        switch(d[0]) {
        case 0xFD:
            if(rack_fd_wait) {
                if(d[1]!=0x02U && d[1]!=0x9FU) rack_fd_reply=v|0x200U;
                else if(!rack_fd_reply) rack_fd_reply=v;
                return;
            }
            break;
        case 0x4C: rack_cfg=v;return;
        case 0x9A: rack_ack=v;return;
        case 0x3B: /* Retain busy and failure even across two ISR arrivals. */
            rack_home=v|(rack_home&0x208U)|((v&4U)?0x200U:0U);return;
        case 0x3A: rack_status_rx(v,now);return;
        case 0x0E:
        case 0x45: case 0x46: case 0xC6: if(d[1]!=2U) feedback[1].errors++;return;
        default:break;
        }
    }
    if(h->ExtId==0x500U && h->DLC==3U && d[2]==0x6BU) {
        if(d[0]==0xF3U) enable_reply=d[1];
        if(d[0]==0xFDU) move_reply=d[1];
    }
#endif
    index=(uint8_t)((h->ExtId>>8)-5U);a=&feedback[index];
    if(h->DLC==3U && d[0]==0xFDU && d[2]==0x6BU) {
        if(d[1]!=0x02U && d[1]!=0x9FU) {
            if(!index) id5_rejected=0xFD00U|d[1];
            a->errors++;
        }
        return; /* Receipt alone never completes motion. */
    }
    if(h->DLC==3U && (d[0]==0xF3U || d[0]==0xF6U || d[0]==0xFEU) && d[2]==0x6BU) {
        if(d[1]!=2U) {
            if(!index && d[0]==0xF3U) id5_rejected=0xF300U|d[1];
            a->errors++;
        }
        return;
    }
    if(h->DLC==7U && d[0]==0x36U && d[1]<=1U && d[6]==0x6BU) {
        mag=((uint32_t)d[2]<<24)|((uint32_t)d[3]<<16)|((uint32_t)d[4]<<8)|d[5];
        if(mag>0x7FFFFFFFU) {a->errors++;return;}
#if CPI_AXIS_POSITION_TEST
        for(uint8_t i=0;i<5U;i++) a->pos_payload[i]=d[i+1U];
#endif
        if(!a->pos_seen || now-a->pos_tick>=100U) a->epoch++;
        a->pos=(float)mag*(d[1]?-.1f:.1f);a->pos_tick=now;a->pos_seen=1U;a->frames++;
    } else if(h->DLC==5U && d[0]==0x35U && d[1]<=1U && d[4]==0x6BU) {
#if CPI_AXIS_POSITION_TEST
        for(uint8_t i=0;i<3U;i++) a->vel_payload[i]=d[i+1U];
#endif
        if(!a->vel_seen || now-a->vel_tick>=100U) a->epoch++;
        a->rpm=(float)(((uint16_t)d[2]<<8)|d[3])*(d[1]?-.1f:.1f);
        a->vel_tick=now;a->vel_seen=1U;
    } else if(h->DLC && (d[0]==0x36U || d[0]==0x35U)) a->errors++;
#else
    (void)can;(void)h;(void)d;
#endif
}
/* Shared Task06 path. Caller owns the entire transaction. Use the measured
 * position as reference (raf=2); never repeat a relative move on silence. */
static uint8_t id5_enable_once(void) {
    uint32_t before=g_chassis_can_tx_drop_count;
    enable_reply=ID5_NO_REPLY;
    X_V2_En_Control(5U,true,false);
    return before==g_chassis_can_tx_drop_count;
}
static uint8_t axis_at_goal(float error,const axis_feedback_t *f,uint32_t since) {
    return (uint8_t)(fabsf(error)<=2.0f && fabsf(f->rpm)<=2.0f &&
        (int32_t)(f->pos_tick-since)>0 && (int32_t)(f->vel_tick-since)>0);
}
static uint8_t id5_move_once(float delta,uint16_t acc) {
    uint32_t before=g_chassis_can_tx_drop_count;
    move_reply=ID5_NO_REPLY;
    X_V2_Traj_Pos_Control(5U,delta<0?1U:0U,acc,acc,CPI_ID5_TEST_RPM,fabsf(delta),2U,false);
    return before==g_chassis_can_tx_drop_count;
}
#if CPI_AXIS_POSITION_TEST
/* Exclusive KEY test: Task02 only starts CAN1. Reuse the real FIFO1 axis
 * decoder above. There is no other X_V2 transmitter in this mode. */
#if CPI_ID5_POSITION_TEST
#define AXIS_ADDR 5U
#define AXIS_LABEL "ID5"
#define AXIS_TARGET CPI_ID5_TARGET_DEG
#define AXIS_RPM CPI_ID5_TEST_RPM
#define AXIS_ACC CPI_ID5_TEST_ACC_RPMPS
#define AXIS_MOVE_MS CPI_ID5_MOVE_TIMEOUT_MS
#else
#define AXIS_ADDR 6U
#define AXIS_LABEL "ID6"
#define AXIS_TARGET CPI_ID6_TARGET_DEG
#define AXIS_RPM CPI_VISUAL_Y_MAX_RPM
#define AXIS_ACC CPI_VISUAL_Y_ACC_RPMPS
#define AXIS_MOVE_MS CPI_VISUAL_Y_TIMEOUT_MS
#endif
volatile id6_debug_t g_axis_test;
volatile uint32_t g_axis_stop;
static uint32_t axis_started,axis_at,axis_query,axis_test_epoch,axis_drops,axis_stable_at;
static uint8_t axis_stable;
static id6_relative_t axis_ref;
static void axis_fail(uint32_t error) {
    g_axis_test.fault_stage=g_axis_test.state;
    g_axis_test.tx_drop=(uint8_t)(g_chassis_can_tx_drop_count!=axis_drops);
    g_axis_test.error=error;
    g_axis_test.state=ID6_FAULT;
    X_V2_Stop_Now(AXIS_ADDR,false);
}
static void axis_submit_delta(float delta,id6_state_t state) {
    /* raf=2: relative to actual feedback. Each leg gets its own timeout. */
#if CPI_ID5_POSITION_TEST
    if(!id5_move_once(delta,AXIS_ACC)) {axis_fail(2);return;}
#else
    X_V2_Traj_Pos_Control(AXIS_ADDR,delta<0?1U:0U,AXIS_ACC,AXIS_ACC,
                          AXIS_RPM,fabsf(delta),2U,false);
#endif
    g_axis_test.commands++;
    axis_at=HAL_GetTick();axis_stable=0U;
    g_axis_test.state=state;
}
void axis_test_init(void) {
#if CPI_ID5_POSITION_TEST
    SG90_Init();
    SG90_SetAngle(g_competition_config.grip_open_deg);
    g_axis_test.close_sent=0U;
#endif
    axis_started=axis_at=HAL_GetTick();
    axis_query=axis_started-CPI_VISUAL_Y_POLL_MS;
    axis_drops=g_chassis_can_tx_drop_count;
    g_axis_test.target_deg=AXIS_TARGET;
    g_axis_test.state=ID6_WAIT;
}
void axis_test_poll(uint8_t gm_status,uint8_t gm_ready) {
    axis_feedback_t f;
    uint32_t now=HAL_GetTick();
    if(g_axis_test.state==ID6_FAULT) return;
    if(g_axis_stop) {axis_fail(1);return;}
    g_axis_test.gm_ready=gm_ready;
    if(gm_status>=2U || (!gm_ready && g_axis_test.state!=ID6_WAIT)) {axis_fail(8);return;}
#if CPI_ID5_POSITION_TEST
    if(!(fabsf(g_axis_test.target_deg)>0.0f && fabsf(g_axis_test.target_deg)<1000000.0f &&
         AXIS_RPM>0.0f && AXIS_RPM<=2000.0f && AXIS_ACC>0U && AXIS_ACC<=800U && AXIS_MOVE_MS>0U)) {
        axis_fail(9);return;
    }
#endif
    if(now-axis_query>=CPI_VISUAL_Y_POLL_MS) {
        axis_query=now;
        X_V2_Read_Sys_Params(AXIS_ADDR,S_CPOS);
        X_V2_Read_Sys_Params(AXIS_ADDR,S_VEL);
    }
    taskENTER_CRITICAL();f=feedback[AXIS_ADDR-5U];taskEXIT_CRITICAL();
    /* Sample time after the ISR snapshot, including any CAN mailbox wait. */
    now=HAL_GetTick();
    g_axis_test.pos_seen=f.pos_seen;g_axis_test.vel_seen=f.vel_seen;
    for(uint8_t i=0;i<5U;i++) g_axis_test.pos_payload[i]=f.pos_payload[i];
    for(uint8_t i=0;i<3U;i++) g_axis_test.vel_payload[i]=f.vel_payload[i];
    g_axis_test.position_deg=f.pos;g_axis_test.rpm=f.rpm;g_axis_test.frames=f.frames;
    g_axis_test.elapsed_ms=now-axis_started;
    g_axis_test.fresh=(uint8_t)(f.pos_seen && f.vel_seen &&
        now-f.pos_tick<CPI_VISUAL_Y_MOTOR_TIMEOUT_MS && now-f.vel_tick<CPI_VISUAL_Y_MOTOR_TIMEOUT_MS);
    if(g_chassis_can_tx_drop_count!=axis_drops || f.errors) {axis_fail(2);return;}
    if(g_axis_test.state==ID6_WAIT) {
        if(now-axis_started>=CPI_VISUAL_Y_TIMEOUT_MS) {axis_fail(gm_ready?3:8);return;}
        if(!gm_ready) return;
        if(!g_axis_test.fresh || (int32_t)(f.pos_tick-axis_started)<=0 ||
           (int32_t)(f.vel_tick-axis_started)<=0) return;
        if(fabsf(f.rpm)>2.0f) {axis_fail(4);return;}
        axis_test_epoch=f.epoch;
#if CPI_ID5_POSITION_TEST
        if(!id5_enable_once()) {axis_fail(2);return;}
#else
        X_V2_En_Control(AXIS_ADDR,true,false);
#endif
        id6_relative_begin(&axis_ref,f.pos,HAL_GetTick());g_axis_test.state=ID6_ENABLE;
    } else if(!g_axis_test.fresh || f.epoch!=axis_test_epoch) {
        axis_fail(5);return;
    } else if(g_axis_test.state==ID6_ENABLE) {
        float delta=g_axis_test.target_deg;
        int status=id6_relative_step(&axis_ref,f.pos,f.rpm,f.pos_tick,f.vel_tick);
        if(status<0) {axis_fail(4);return;}
        if(!status) return;
        g_axis_test.zero_deg=axis_ref.zero;
        g_axis_test.zero_valid=1U;
        axis_submit_delta(delta,ID6_MOVE);
    } else {
        float rel=id6_relative_deg(&axis_ref,f.pos);
        float goal=g_axis_test.target_deg;
#if CPI_ID5_POSITION_TEST
        if(g_axis_test.state==ID5_GRIP) {
            uint32_t wait=g_competition_config.grip_settle_ms;
            if(!wait) wait=CPI_ID5_GRIP_WAIT_MS;
            if(fabsf(rel-goal)>2.0f || fabsf(f.rpm)>2.0f) {axis_fail(7);return;}
            /* Require samples taken after the dwell, not just elapsed time. */
            if(now-axis_at>=AXIS_MOVE_MS) {axis_fail(6);return;}
            if((int32_t)(f.pos_tick-axis_at)<(int32_t)wait ||
               (int32_t)(f.vel_tick-axis_at)<(int32_t)wait) return;
            if(fabsf(rel)<=2.0f) g_axis_test.state=ID6_HOLD;
            else axis_submit_delta(-rel,ID5_RETURN);
            if(g_chassis_can_tx_drop_count!=axis_drops) axis_fail(2);
            return;
        }
        if(g_axis_test.close_sent) goal=0.0f;
#endif
        if(g_axis_test.state!=ID6_HOLD && now-axis_at>=AXIS_MOVE_MS) {axis_fail(6);return;}
        if(axis_at_goal(rel-goal,&f,axis_at)) {
            if(!axis_stable) {axis_stable=1;axis_stable_at=now;}
            if(now-axis_stable_at>=200U && g_axis_test.state!=ID6_HOLD) {
#if CPI_ID5_POSITION_TEST
                if(g_axis_test.state==ID6_MOVE) {
                    g_axis_test.grip_rel_deg=rel;
                    g_axis_test.state=ID5_GRIP;
                    SG90_SetAngle(g_competition_config.grip_close_deg);
                    g_axis_test.close_sent=1U;
                    axis_at=HAL_GetTick();
                } else
#endif
                g_axis_test.state=ID6_HOLD;
            }
        } else {
            axis_stable=0;
            if(g_axis_test.state==ID6_HOLD) {axis_fail(7);return;}
        }
    }
    if(g_chassis_can_tx_drop_count!=axis_drops) axis_fail(2);
}
static const char *axis_reason(const id6_debug_t *d) {
    switch(d->error) {
    case 1: return "STOP REQUEST";
    case 2: return d->tx_drop?"CAN TX DROP":"CAN REPLY ERROR";
    case 4:
        if(fabsf(d->rpm)>2.0f) return "START RPM HIGH";
        return "ENABLE POS DRIFT";
    case 5: return "FEEDBACK GAP";
    case 6: return "MOVE TIMEOUT";
    case 7: return "HOLD LOST";
    case 8: return "GM210 HOLD FAULT";
    case 9: return "CHECK ID5 CONFIG";
    default:
        if(!d->pos_seen && !d->vel_seen) return "NO " AXIS_LABEL " FEEDBACK";
        if(!d->pos_seen) return "NO POS 36";
        if(!d->vel_seen) return "NO RPM 35";
        if(d->error==3U) return "START RX TIMEOUT";
        return d->fresh?"FEEDBACK OK":"STALE FEEDBACK";
    }
}
void axis_format_oled(char rows[8][22]) {
    static const char *const names[]={"WAIT","ENABLE","MOVE","HOLD","FAULT","GRIP","RETURN"};
    id6_debug_t d;
    taskENTER_CRITICAL();d=g_axis_test;taskEXIT_CRITICAL();
    if(d.state==ID6_FAULT)
        snprintf(rows[0],22,AXIS_LABEL " %s>FAULT ERR%u",names[d.fault_stage],(unsigned)d.error);
    else snprintf(rows[0],22,AXIS_LABEL " %s",names[d.state]);
    snprintf(rows[1],22,"%s",axis_reason(&d));
    if(d.pos_seen) snprintf(rows[2],22,"POS %+.1f deg",(double)d.position_deg);
    else snprintf(rows[2],22,"POS --");
    if(d.vel_seen) snprintf(rows[3],22,"RPM %+.1f",(double)d.rpm);
    else snprintf(rows[3],22,"RPM --");
    snprintf(rows[4],22,"CMD%u RX%lu",(unsigned)d.commands,(unsigned long)d.frames);
    if(d.close_sent) snprintf(rows[4],22,"CMD%u GRIP CLOSE CMD",(unsigned)d.commands);
    if(d.error==4U) {
        /* Freeze the exact accepted sign and magnitude bytes before STOP. */
        snprintf(rows[5],22,"DRIFT 2deg RPM 2");
        snprintf(rows[6],22,"36 %02X %02X%02X%02X%02X 6B",d.pos_payload[0],
                 d.pos_payload[1],d.pos_payload[2],d.pos_payload[3],d.pos_payload[4]);
        snprintf(rows[7],22,"35 %02X %02X%02X 6B",d.vel_payload[0],d.vel_payload[1],d.vel_payload[2]);
    } else {
        if(d.close_sent) snprintf(rows[5],22,"PICK %+.1f deg",(double)d.grip_rel_deg);
        else snprintf(rows[5],22,"GOAL %+.1f deg",(double)d.target_deg);
        if(d.zero_valid) {
            snprintf(rows[6],22,"ZERO %+.1f deg",(double)d.zero_deg);
            snprintf(rows[7],22,"REL %+.1f deg",(double)(d.position_deg-d.zero_deg));
        } else {
            snprintf(rows[6],22,"TIME %lu ms",(unsigned long)d.elapsed_ms);
            snprintf(rows[7],22,"ZERO --");
        }
    }
}
#endif
static uint8_t task_active(uint8_t task) {
    pi_task_info_t info;pi_link_get_task_info(&info);
    return (uint8_t)(info.state==PI_TASK_ACTIVE && info.active_task==task);
}
static uint8_t task_fault(void) {
    pi_task_info_t info;pi_link_get_task_info(&info);
    return (uint8_t)(info.state==PI_TASK_FAILED || info.state==PI_TASK_TIMEOUT || info.state==PI_TASK_DISCONNECTED);
}
static uint8_t request_pi(uint8_t task) {
    if(!pi_link_request_task((pi_task_code_t)task)) return 0;
    expected_pi_task=task;pi_bound=0;return 1;
}
static uint8_t terminal(void) { return (uint8_t)(g_mission.state==M_FAILED || g_mission.state==M_COMPLETE); }
static void stop_all(void) {
    arm_cancel=1U;(void)ops_nav_stop();visual_xy_runtime_cancel();
}
static uint8_t retry_station(mission_error_t error,uint32_t code,uint32_t now);
static void fault(mission_error_t e,uint32_t raw,uint32_t now) {
    if(g_mission.state==M_RUNNING && retry_station(e,raw,now)) return;
    if(!g_competition_fault.latched && g_mission.state!=M_COMPLETE) {
        pi_task_info_t p;pi_link_get_task_info(&p);
        g_competition_fault.tick=now;g_competition_fault.request_id=g_mission.request.id;
        g_competition_fault.raw_error=raw;g_competition_fault.ops_state=g_ops_nav.state;
        g_competition_fault.ops_frame_errors=g_ops_nav.frame_errors;g_competition_fault.ops_rx_errors=g_ops_nav.rx_errors;
        g_competition_fault.pi_frame_errors=g_pi_frame_errors;g_competition_fault.pi_rx_errors=g_pi_rx_errors;
        g_competition_fault.pi_generation=p.generation;g_competition_fault.pi_request_seq=p.request_seq;
        g_competition_fault.pi_state=p.state;g_competition_fault.pi_ack_status=p.ack_status;
        g_competition_fault.phase=g_mission.phase;g_competition_fault.batch=g_mission.batch;
        g_competition_fault.item=g_mission.item;g_competition_fault.action=g_mission.request.action;
        g_competition_fault.arm_stage=arm_last_stage;
        g_competition_fault.axis5_errors=feedback[0].errors;g_competition_fault.axis6_errors=feedback[1].errors;
        g_competition_fault.latched=1;
    }
    mission_fail(&g_mission,e,raw,now);stop_all();
}
static void accepted(uint32_t now,uint32_t raw,uint8_t mechanical,uint8_t material) {
    mission_result_t r;memset(&r,0,sizeof(r));r.id=g_mission.request.id;r.done=1;
    r.received=1;
    r.raw_error=raw;r.mechanical=mechanical;r.material=material;
    if(g_mission.request.kind==MC_QR) memcpy(r.qr,locked_code,16);
    mission_accept(&g_mission,&r,now);dispatched=0U;nav_id=0U;
    if(g_mission.state==M_FAILED) fault(g_mission.error,g_mission.raw_error,now);
    else if(terminal()) stop_all();
}
/* Task04 only. The OPS driver continues to use its original world frame.
 * +X forward, +Y right, positive yaw CCW. Latch once, before ARM_HOME. */
static float start_x,start_y,start_yaw,start_cos,start_sin;
static void capture_start(void) {
    float angle;
    start_x=g_ops_pose.x_m;start_y=g_ops_pose.y_m;start_yaw=g_ops_pose.yaw_deg;
    angle=remainderf(start_yaw,360.0f)*.0174532925199433f;
    start_cos=cosf(angle);start_sin=sinf(angle);
}
static float field_heading(void) {
    return remainderf(g_ops_pose.yaw_deg-start_yaw,360.0f);
}
static void competition_field_to_ops(float x,float y,float *ox,float *oy) {
    *ox=start_x+start_cos*x+start_sin*y;
    *oy=start_y-start_sin*x+start_cos*y;
}
static uint32_t move_field(float x,float y,float yaw) {
    float ox,oy;competition_field_to_ops(x,y,&ox,&oy);
    return ops_nav_move_to(ox,oy,start_yaw+yaw);
}
static uint32_t move_field_slow(float x,float y,float yaw) {
    float ox,oy;competition_field_to_ops(x,y,&ox,&oy);
    return ops_nav_move_to_limited(ox,oy,start_yaw+yaw,cfg()->work_speed_mps,30000U);
}
static uint8_t station_goal(const mission_request_t *q) {
    return q->kind==MC_NAV &&
        (((q->phase==P_C_PLACE || q->phase==P_C_PICK) && q->slot>=CP_C1 && q->slot<=CP_C3) ||
         (q->phase==P_T_PLACE && q->slot>=CP_T1 && q->slot<=CP_T3));
}
static uint32_t station_hold(const mission_request_t *q) {
    float ox,oy;
    competition_field_to_ops(q->x,q->y,&ox,&oy);
    return ops_nav_hold_at(ox,oy,start_yaw+q->yaw_deg);
}
static uint8_t nav_done(uint32_t now) {
    if(g_ops_goal.request_id!=nav_id) {fault(ME_REQUEST,0x71001,now);return 0;}
    if(g_ops_nav.ack_id!=nav_id) return 0;
    g_mission.child_received=1;
    if(g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return 0;
    if(station_goal(&g_mission.request)) {
        if(g_ops_nav.state!=OPS_NAV_HOLDING) {fault(ME_NAV,g_ops_nav.state,now);return 0;}
        view_ops.id=nav_id;
        return 1;
    }
    if(g_ops_nav.state!=OPS_NAV_REACHED) {fault(ME_NAV,g_ops_nav.state,now);return 0;}
    return 1;
}
static void field_pose(float *x,float *y) {
    float dx=g_ops_pose.x_m-start_x,dy=g_ops_pose.y_m-start_y;
    *x=start_cos*dx-start_sin*dy;*y=start_sin*dx+start_cos*dy;
}
static uint8_t whole_vehicle_home(void) {
    float x,y,a=field_heading()*.0174532925199433f,co=cosf(a),si=sinf(a);
    uint8_t i;field_pose(&x,&y);
    for(i=0;i<4;i++) {
        float f=(i&1U)?cfg()->body_front_m:-cfg()->body_back_m;
        float r=(i&2U)?cfg()->body_right_m:-cfg()->body_left_m;
        float cx=x+co*f+si*r-cfg()->points[CP_S2].x;
        float cy=y-si*f+co*r-cfg()->points[CP_S2].y;
        if(fabsf(cx)>cfg()->home_half_x_m-.002f || fabsf(cy)>cfg()->home_half_y_m-.002f) return 0;
    }
    return 1;
}
static uint8_t vehicle_legal(void) {
    float x,y,a=field_heading()*.0174532925199433f,co=cosf(a),si=sinf(a);
    float xmin=1000,xmax=-1000,ymin=1000,ymax=-1000;uint8_t i;
    float best=1.e9f;
    uint8_t rect=0,side=0;
    if(whole_vehicle_home()) return 1;
    field_pose(&x,&y);
    for(i=0;i<4;i++) {
        float f=(i&1U)?cfg()->body_front_m:-cfg()->body_back_m;
        float r=(i&2U)?cfg()->body_right_m:-cfg()->body_left_m;
        float cx=x+co*f+si*r,cy=y-si*f+co*r;
        if(cx<xmin) xmin=cx;
        if(cx>xmax) xmax=cx;
        if(cy<ymin) ymin=cy;
        if(cy>ymax) ymax=cy;
    }
    for(i=0;i<cfg()->gray_count;i++) {
        competition_rect_t r=cfg()->gray[i];
        /* Largest violation for each corridor, including the 2 mm margin. */
        float over[4]={r.xmin+.002f-xmin,xmax-(r.xmax-.002f),
                       r.ymin+.002f-ymin,ymax-(r.ymax-.002f)};
        uint8_t j,worst=0;
        for(j=1;j<4;j++) if(over[j]>over[worst]) worst=j;
        if(over[worst]<=0.0f) return 1;
        if(over[worst]<best) {best=over[worst];rect=i;side=worst;}
    }
    road_failure.x_mm=(int32_t)roundf(x*1000.f);
    road_failure.y_mm=(int32_t)roundf(y*1000.f);
    road_failure.yaw_tenths=(int32_t)roundf(field_heading()*10.f);
    road_failure.over_mm=(int32_t)ceilf(best*1000.f);
    road_failure.rect=rect;road_failure.side=side;
    return 0;
}
static uint8_t road_limit_exceeded(void) {
    return (uint8_t)(cfg()->enforce_road && !vehicle_legal());
}
static uint8_t turn_window(const mission_request_t *q,uint8_t picks,float x,float y) {
    /* The return to raw still carries batch 0 at J. Only the initial trip has no picks. */
    uint8_t pivot=(q->phase==P_RAW && q->batch==0U && !picks)?CP_K:CP_J;
    if(q->phase==P_C_PLACE) {
        float delta=remainderf(q->yaw_deg-field_heading(),360.0f);
        if(picks!=3U+6U*q->batch || delta<=0.0f || delta>=180.0f) return 0;
        if(q->slot==CP_R_TURN)
            return q->x==cfg()->points[CP_R_TURN].x && q->y==cfg()->points[CP_R_TURN].y &&
                   fabsf(x-q->x)<=.01f && fabsf(y-q->y)<=.01f;
        pivot=CP_W;
    } else if(q->phase==P_T_PLACE) {
        float delta=remainderf(q->yaw_deg-field_heading(),360.0f);
        if(picks!=6U+6U*q->batch || delta<=0.0f || delta>=180.0f) return 0;
        pivot=CP_WN;
    }
    return q->slot==pivot && fabsf(x-cfg()->points[pivot].x)<=.01f &&
           fabsf(y-cfg()->points[pivot].y)<=.01f;
}
static uint8_t leaving_stop(uint8_t phase,uint8_t batch,uint8_t item,float x,float y) {
    return c_guard.hold_id && c_guard.phase==phase && c_guard.batch==batch &&
           c_guard.item==item && hypotf(x-c_guard.hold_x,y-c_guard.hold_y)<=C_HOLD_DRIFT_M;
}
static uint8_t route_axis(const mission_request_t *q,float x,float y) {
    /* Only the taught R approach leaves the entry line laterally. */
    if(q->kind==MC_NAV && q->phase==P_RAW && q->slot==CP_R)
        return q->x==cfg()->points[CP_R].x && q->y==cfg()->points[CP_R].y &&
               fabsf(x-cfg()->points[CP_RLINE].x)<=.02f;
    if(q->phase==P_C_PLACE && q->cross_zone) {
        /* Validate the W departure against the turn point, not the pickup pose. */
        if(q->kind==MC_NAV && q->slot==CP_R_TURN)
            return q->item==2U && q->x==cfg()->points[CP_R_TURN].x && q->y==cfg()->points[CP_R_TURN].y &&
                   q->yaw_deg==cfg()->raw_yaw_deg;
        if(q->kind==MC_NAV && q->slot==CP_W)
            return x<q->x && fabsf(y-cfg()->points[CP_R_TURN].y)<=.02f &&
                   q->x==cfg()->points[CP_W].x && q->y==cfg()->points[CP_W].y;
    }
    /* Both axes can change after XY. Check the preceding stop, not the
     * destination item, before leaving a station with the arm stowed. */
    if(q->kind==MC_NAV && q->phase==P_T_PLACE && q->cross_zone && q->slot==CP_WN)
        return leaving_stop(P_C_PICK,q->batch,2U,x,y);
    if(q->kind==MC_NAV && !q->cross_zone) {
        if(q->phase==P_C_PICK)
            return q->item>0U && q->item<3U && q->slot>=CP_C1 && q->slot<=CP_C3 &&
                   leaving_stop(P_C_PICK,q->batch,q->item-1U,x,y);
        if(q->phase==P_T_PLACE && q->slot==CP_N)
            return leaving_stop(P_T_PLACE,q->batch,0U,x,y);
        if(q->phase==P_C_PLACE || q->phase==P_T_PLACE) {
            uint8_t first=q->phase==P_C_PLACE?CP_C1:CP_T1;
            competition_point_t hub=cfg()->points[q->phase==P_C_PLACE?CP_W:CP_N];
            if(q->slot<first || q->slot>first+2U || q->item>=3U) return 0;
            if(q->item==2U) return hypotf(x-hub.x,y-hub.y)<=C_HOLD_DRIFT_M;
            return leaving_stop(q->phase,q->batch,q->item+1U,x,y);
        }
    }
    return (uint8_t)(fabsf(x-q->x)<=.02f || fabsf(y-q->y)<=.02f);
}
static uint8_t action_window(const mission_request_t *q) {
    competition_point_t p;
    float x,y,dx,dy,yaw,err;
    uint8_t point;
    const char *why=NULL;
    if(q->action==ARM_HOME || q->action==ARM_STOW) return 1;
    if(q->phase==P_RAW && q->action!=ARM_VIEW)
        return (uint8_t)(q->action==PICK_RAW || q->action==STOW);
    field_pose(&x,&y);yaw=field_heading();err=remainderf(yaw-q->yaw_deg,360.f);
    if(station_xy(q) || q->action==TAKE || q->action==PLACE_C || q->action==PLACE_T ||
       q->action==STACK_T || (q->phase==P_C_PICK && q->action==STOW)) {
        c_guard_t *g=&c_guard;
        dx=x-g->start_x;dy=y-g->start_y;
        if(g->batch!=q->batch || g->item!=q->item) why="WRONG ITEM";
        else if(work_hold || !station_xy(q)) {
            dx=x-g->hold_x;dy=y-g->hold_y;
            if(!work_hold || work_hold!=g->hold_id) why="HOLD ID";
            else if(hypotf(dx,dy)>(q->action==ALIGN_SLOT?C_HOLD_DRIFT_M:C_TRANSFER_DRIFT_M+1.e-6f))
                why="HOLD DRIFT";
        } else if(g->tracking) {
            g->offset=hypotf(dx,dy);
            if(g->offset>STATION_XY_RETURN_M+1.e-6f) why="XY OFFSET";
        }
        if(!why && fabsf(err)>C_MOTION_YAW_DEG) why="YAW";
    } else {
        if(q->action==ARM_VIEW) {p.x=q->x;p.y=q->y;}
        else {
            point=q->phase==P_SCAN?CP_Q:q->phase==P_T_PLACE?(uint8_t)(CP_T1+(q->action==TAKE?
              (q->batch?g_mission.store_slot_by_color[q->color]-1U:g_mission.cslots[0][q->item]):q->slot)):
              (uint8_t)(CP_C1+g_mission.cslots[q->batch][q->item]);
            if(point>=CP_COUNT) return 0;
            p=cfg()->points[point];
        }
        dx=x-p.x;dy=y-p.y;
        if(fabsf(dx)>.02f) why="STATION X";
        else if(fabsf(dy)>.02f) why="STATION Y";
    }
    if(!why) return 1;
    window_fault.reason=why;window_fault.x=x;window_fault.y=y;window_fault.yaw=yaw;
    window_fault.dx=dx;window_fault.dy=dy;window_fault.heading_error=err;
    window_fault.offset=hypotf(dx,dy);
    return 0;
}
void competition_init(uint32_t now) {
    memset(&stack_watch,0,sizeof(stack_watch));
    memset(&comm_budget,0,sizeof(comm_budget));
    memset((void *)&comm_failure,0,sizeof(comm_failure));
    memset((void *)&recovery,0,sizeof(recovery));
    memset(&view_ops,0,sizeof(view_ops));
    startup_view.pos_age=startup_view.vel_age=UINT32_MAX;
    startup_view.seen=startup_view.ok=startup_view.stable_ms=startup_view.frames=0;
    memset(&c_search,0,sizeof(c_search));
    memset(placed_c,0,sizeof(placed_c));memset(placed_t,0,sizeof(placed_t));
    memset(&c_guard,0,sizeof(c_guard));memset(&window_fault,0,sizeof(window_fault));
    work_hold=xy_stop=0;mission_init(&g_mission,now);task04_tick=now;dispatched=0;stable=0;
    arm_cancel=0;g_competition_stop=0;qr_task_sent=expected_pi_task=pi_bound=0;
    if(competition_config_error()) fault(ME_CONFIG,competition_config_error(),now);
}
static uint32_t qr_stop;
#define QR_SCAN_DWELL_MS 5000U /* Q 点和每个搜索端点的静止扫码时间 */
/* Start the camera once on departure. MC_QR owns the acceptance window. */
static uint8_t qr_prewarm(uint32_t now) {
    if(qr_task_sent) return 1;
    if(!request_pi(PI_TASK_QR)) {fault(ME_REQUEST,0x72001,now);return 0;}
    qr_task_sent=1;qr_at=now;qr_step=0;qr_locked=0;qr_stop=0;
    return 1;
}
static void scan_poll(uint32_t now) {
    pi_qr_result_t qr;
    if(!qr_task_sent) { (void)qr_prewarm(now);return; }
    if(task_fault()) {fault(ME_LINK,0x72002,now);return;}
    /* Bound each navigation request and Pi handshake, not the search session. */
    if(now-qr_at>=30000U && (nav_id || qr_stop || !task_active(qr_locked?PI_TASK_STOP:PI_TASK_QR))) {
        fault(ME_TIMEOUT,0x7400B,now);return;
    }
    if(!qr_locked) {
        if(!task_active(PI_TASK_QR)) return;
        if(!g_mission.child_received) {
            qr_session_at=qr_at=now;
            g_mission.child_received=1;
        }
        pi_link_get_qr(&qr);
        if(qr.valid && qr.length==15U && now-qr.last_rx_tick+qr.age_ms<=400U &&
           (int32_t)(qr.last_rx_tick-qr.age_ms-qr_session_at)>0 && mission_parse_code(&g_mission,qr.text,qr.length)) {
            memcpy(locked_code,qr.text,15);locked_code[15]=0;qr_locked=1;
            /* STOP selects the primary camera without enabling block tracking. */
            if(!request_pi(PI_TASK_STOP)) {fault(ME_REQUEST,0x7200A,now);return;}
            qr_at=now;
            /* Cancel only our own search leg. Never overwrite a fault or another owner. */
            if(nav_id) {
                if(g_ops_goal.request_id!=nav_id || g_ops_nav.ack_id!=nav_id ||
                   (g_ops_nav.state!=OPS_NAV_RUNNING && g_ops_nav.state!=OPS_NAV_REACHED)) {
                    fault(ME_NAV,0x72006,now);return;
                }
                if(g_ops_nav.state==OPS_NAV_RUNNING) {
                    qr_stop=ops_nav_stop();nav_id=0;qr_at=now;
                    if(!qr_stop) fault(ME_REQUEST,0x72007,now);
                    return;
                }
            }
        }
    }
    if(qr_stop) {
        if(g_ops_goal.request_id!=qr_stop) {fault(ME_REQUEST,0x72008,now);return;}
        if(g_ops_nav.ack_id!=qr_stop) return;
        if(g_ops_nav.state!=OPS_NAV_STOPPED) {fault(ME_NAV,0x72009,now);return;}
        qr_stop=0;
    }
    if(nav_id) {if(!nav_done(now)) return;nav_id=0;qr_at=now;}
    if(qr_locked) {
        float x,y;
        if(!task_active(PI_TASK_STOP)) return;
        field_pose(&x,&y);
        if(fabsf(x-cfg()->points[CP_Q].x)>.005f || fabsf(y-cfg()->points[CP_Q].y)>.005f) {
            qr_at=now;
            nav_id=move_field_slow(cfg()->points[CP_Q].x,cfg()->points[CP_Q].y,cfg()->chassis_yaw_deg);
            if(!nav_id) fault(ME_REQUEST,0x72003,now);
            return;
        }
        accepted(now,0,1,0);return;
    }
    if(now-qr_at>=QR_SCAN_DWELL_MS) {
        float x;
        /* 未识别到有效任务码时，循环搜索两个端点并回 Q，不重复提交 Pi 任务。 */
        x=qr_step<2U?cfg()->qr_search_x[qr_step]:cfg()->points[CP_Q].x;
        qr_step=(uint8_t)((qr_step+1U)%3U);qr_at=now;
        nav_id=move_field_slow(x,cfg()->points[CP_Q].y,cfg()->chassis_yaw_deg);
        if(!nav_id) fault(ME_REQUEST,0x72005,now);
    }
}
static void reset_selector(const mission_request_t *q) {
    pi_selection_t s={PI_SELECT_AUTO,0,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
    if(q->action==PICK_RAW) s.enabled=PI_SELECT_RAW;
    if(q->phase==P_T_PLACE && q->batch==1U &&
       (q->action==OBS_SLOT || q->action==ALIGN_SLOT)) s.enabled=PI_SELECT_STACK;
    if(numbered_ring(q)) {
        const mission_stock_t *row=q->phase==P_C_PLACE?g_mission.c:g_mission.bottom;
        uint8_t i,empty_mask=0;
        for(i=0;i<3;i++) if(row[i].known && !row[i].color) empty_mask|=(uint8_t)(1U<<i);
        s.enabled=q->phase==P_C_PLACE?PI_SELECT_C_RING:PI_SELECT_T_RING;
        pi_link_select_ring(&s,q->slot,empty_mask);
    } else {
        s.color=q->color;
        pi_link_select_station(&s,NULL);
    }
    selector_set=1;xy_wait_at=HAL_GetTick();
}
/* Task04 only. Compare observations only with the same empty-hand observation height.
 * Never inject a remembered centre into either motion controller. */
typedef struct {
    pi_ring_t point[3];
    uint8_t mask,batch,phase;
    float axis,yaw;
} row_view_t;
static row_view_t survey,sample;
static uint32_t view_at,view_last;
static uint16_t view_seq;
static uint8_t base_view(const mission_request_t *q) {
    return (uint8_t)(q->phase==P_T_PLACE && q->batch==1U);
}
static uint8_t collect_row(const mission_request_t *q,const pi_localization_t *l,row_view_t *v) {
    uint8_t i,j;
    if(base_view(q)) {
        /* At heading 0 the bottom row appears T3, T2, T1. Keep the
         * stored slot order intact when checking the camera geometry. */
        pi_ring_t row[3];
        for(i=0;i<l->block_count;i++) {
            const pi_block_t *b=&l->blocks[i];
            uint8_t s;
            if(!b->color || b->color>6) continue;
            s=g_mission.store_slot_by_color[b->color];
            if(!s || s>3) continue;
            --s;
            if(v->mask&(1U<<s)) return 0;
            v->point[s].dx=b->dx;v->point[s].dy=b->dy;v->mask|=(uint8_t)(1U<<s);
        }
        for(i=0;i<3;i++) for(j=0;j<i;j++)
            if((v->mask&(1U<<i)) && (v->mask&(1U<<j)) && v->point[i].dx>=v->point[j].dx) return 0;
        if(v->mask==7) {
            memcpy(row,v->point,sizeof(row));
            if(!pi_link_order_row(row)) return 0;
        }
        return v->mask!=0;
    }
    if(l->ring_count==3) {
        pi_ring_t row[3];
        memcpy(row,l->rings,sizeof(row));
        if(!pi_link_order_row(row)) return 0;
        for(i=0;i<3;i++) v->point[i]=row[2U-i];
        v->mask=7;return 1;
    }
    /* Only a uniquely centred observation at N can anchor slot 2. */
    i=pi_link_partial_ring(l->rings,l->ring_count);
    if(i>=l->ring_count) return 0;
    v->mask=2;v->point[1]=l->rings[i];
    if(l->ring_count==2) {
        i=1U-i;
        if(l->rings[i].dx==v->point[1].dx) return 0;
        j=l->rings[i].dx<v->point[1].dx?2U:0U;
        v->point[j]=l->rings[i];v->mask|=(uint8_t)(1U<<j);
    }
    return 1;
}
static uint8_t slot_consistent(const mission_request_t *q,const row_view_t *v) {
    uint8_t a=0,b=2;
    const competition_point_t *p=&cfg()->points[CP_T1];
    float span,pitch,dx,dy,k;
    /* The live C lock already checks station order, inventory and continuity. */
    if(numbered_ring(q)) return (uint8_t)(q->slot<3U && pi_link_c_ring_locked());
    if(base_view(q) && q->slot<3U && placed_t[0][q->slot].valid)
        return placed_t[0][q->slot].color==q->color && g_mission.store_slot_by_color[q->color]==q->slot+1U;
    if(q->phase!=P_T_PLACE || !survey.mask || survey.mask>7U || survey.batch!=q->batch || survey.phase!=q->phase ||
       fabsf(remainderf(v->yaw-survey.yaw,360.0f))>cfg()->start_yaw_tolerance_deg) return 0;
    while(!(survey.mask&(1U<<a))) ++a;
    while(!(survey.mask&(1U<<b))) --b;
    /* One reference cannot yield a pitch. At a new OPS point compare
     * with the centre observation, never blindly accept a side slot. */
    if(a==b) {
        int32_t ex=v->point[q->slot].dx-survey.point[a].dx;
        int32_t ey=v->point[q->slot].dy-survey.point[a].dy;
        uint32_t limit=2U*CPI_PI_LOC_CLUSTER_RADIUS_PX;
        /* An isolated coloured base at N may be a side slot. Its original
         * pixels cannot represent the gripper after moving to that slot. */
        if(a!=1U) return (uint8_t)(pi_grip_distance_sq(v->point[q->slot].dx,
            v->point[q->slot].dy)<=limit*limit);
        return (uint8_t)((uint32_t)(ex*ex+ey*ey)<=limit*limit);
    }
    span=p[a].x-p[b].x;
    if(span<=0) return 0;
    pitch=fabsf((float)(survey.point[b].dx-survey.point[a].dx))/(b-a);
    k=((p[a].x-p[q->slot].x)-(v->axis-survey.axis))/span;
    dx=survey.point[a].dx+k*(survey.point[b].dx-survey.point[a].dx);
    dy=survey.point[a].dy+k*(survey.point[b].dy-survey.point[a].dy);
    /* A conservative identity check, not a pixel-to-motor correction. */
    return (uint8_t)(fabsf(v->point[q->slot].dx-dx)<pitch*.5f &&
                     fabsf(v->point[q->slot].dy-dy)<pitch*.5f);
}
static uint8_t stable_view(const row_view_t *v,uint16_t seq,uint32_t now) {
    uint8_t i,changed=(uint8_t)(sample.mask!=v->mask || now-view_last>400U);
    for(i=0;i<3;i++) if(v->mask&(1U<<i)) {
        if(abs(v->point[i].dx-sample.point[i].dx)>3 || abs(v->point[i].dy-sample.point[i].dy)>3) changed=1;
    }
    if(changed) {sample=*v;view_at=view_last=now;view_seq=seq;return 0;}
    if(seq==view_seq) return 0;
    view_seq=seq;view_last=now;
    return (uint8_t)(now-view_at>=200U);
}
/* Keep the OPS request exclusive until its exact STOP is acknowledged. */
static inline uint8_t view_service(uint32_t now) {
    uint32_t id=view_ops.stop?view_ops.stop:view_ops.id;
    if(!id) return 1;
    if(g_ops_goal.request_id!=id) {fault(ME_REQUEST,0x75006,now);return 0;}
    if(g_ops_nav.ack_id!=id) {
        if(now-view_ops.at>=500U) fault(ME_NAV,0x75007,now);
        return 0;
    }
    if(view_ops.stop) {
        if(g_ops_nav.state!=OPS_NAV_STOPPED) {fault(ME_NAV,0x75007,now);return 0;}
        view_ops.stop=0;
    } else if(g_ops_nav.state!=OPS_NAV_RUNNING && g_ops_nav.state!=OPS_NAV_HOLDING &&
              g_ops_nav.state!=OPS_NAV_ARMING) {fault(ME_NAV,0x73006,now);return 0;}
    return 1;
}
static uint8_t view_release(uint32_t now) {
    if(view_ops.stop) return 0;
    if(!view_ops.id) return 1;
    view_ops.stop=ops_nav_stop();view_ops.at=now;view_ops.id=0;
    if(!view_ops.stop) fault(ME_REQUEST,0x75006,now);
    return 0;
}
static uint8_t view_check(const mission_request_t *q,uint32_t now) {
    view_diag_t d={0};
    uint32_t code=0;
    uint8_t searching=numbered_ring(q) && c_search.leg;
    field_pose(&d.x,&d.y);d.yaw=field_heading();
    d.dx=d.x-q->x;d.dy=d.y-q->y;d.da=remainderf(d.yaw-q->yaw_deg,360.f);
    d.lx=searching && q->phase==P_T_PLACE?RING_SEARCH_LIMIT_M:VIEW_POS_M;
    d.ly=searching && q->phase==P_C_PLACE?RING_SEARCH_LIMIT_M:VIEW_POS_M;
    d.la=searching && c_search.id?C_MOTION_YAW_DEG:VIEW_YAW_DEG;
    if(q->kind==MC_OBSERVE && (!g_mission.at_view || !g_mission.hand.known || g_mission.hand.color)) {
        d.why=!g_mission.at_view?"ARM VIEW":!g_mission.hand.known?"HAND UNKNOWN":"HAND FULL";code=VIEW_ARM;
    } else if(fabsf(d.dx)>d.lx+1.e-6f) {d.why="X LIMIT";code=VIEW_X;}
    else if(fabsf(d.dy)>d.ly+1.e-6f) {d.why="Y LIMIT";code=VIEW_Y;}
    else if(fabsf(d.da)>d.la) {d.why="YAW LIMIT";code=VIEW_YAW;}
    taskENTER_CRITICAL();view_diag=d;taskEXIT_CRITICAL();
    if(code) {fault(ME_NAV,code,now);return 0;}
    return 1;
}
/* Only a fresh, accepted localisation can authorize motion, including zero rings.
 * Search endpoints are relative to entry, never relative to a drifting last stop. */
static uint8_t c_search_ready(const mission_request_t *q,const pi_target_t *t,uint32_t now) {
    c_search_t *s=&c_search;
    pi_c_ring_debug_t v;
    float x,y,ox,oy,goal,axis,origin;
    uint8_t storage=q->phase==P_T_PLACE;
    uint8_t found=(uint8_t)(t->valid && t->task==PI_TASK_RING && !t->color &&
        t->task_generation==expected_generation && pi_link_c_ring_locked() &&
        (int32_t)(t->last_rx_tick-t->age_ms-xy_wait_at)>0);
    field_pose(&x,&y);
    if(!s->started) {s->x=x;s->y=y;s->started=1;s->at=now;}
    /* Increasing ring numbers follow +Y at C and -X at T. */
    axis=storage?-x:y;origin=storage?-s->x:s->y;
    s->offset_mm=(int16_t)roundf((axis-origin)*1000.f);
    if(s->id && g_ops_goal.request_id!=s->id) {fault(ME_REQUEST,0x75006,now);return 0;}
    if(s->stopping) {
        if(g_ops_nav.ack_id!=s->id) {
            if(now-s->at>=500U) fault(ME_NAV,0x75007,now);
            return 0;
        }
        if(g_ops_nav.state!=OPS_NAV_STOPPED) {fault(ME_NAV,0x75007,now);return 0;}
        s->id=0;s->stopping=0;s->direction=0;s->at=now;
        if(!found) return 0;
    }
    if(found) {
        if(!s->id) return 1;
        s->id=ops_nav_stop();s->stopping=1;s->at=now;
        if(!s->id) fault(ME_REQUEST,0x75006,now);
        return 0;
    }
    pi_link_get_c_ring_debug(&v);
    if(v.lost || v.empty) {
        if(s->id) {
            s->id=ops_nav_stop();s->stopping=1;s->at=now;
            if(!s->id) {fault(ME_REQUEST,0x75006,now);return 0;}
        }
        if(v.lost) reset_selector(q);
        return 0;
    }
    if(!v.valid || v.slot!=q->slot || (int32_t)(v.tick-xy_wait_at)<=0 ||
       (int32_t)(now-v.tick)>(int32_t)CPI_PI_LOC_CONTROL_TIMEOUT_MS) {
        if(s->id) fault(ME_LINK,0x75008,now);
        return 0;
    }
    if(s->id) {
        /* A digit may become legible after starting a blind outward leg.
         * Brake before returning through the centre in the indicated direction. */
        if((s->leg&1U) && ((v.single_id==1U && s->direction<0) ||
                           (v.single_id==3U && s->direction>0))) {
            s->id=ops_nav_stop();s->stopping=1;s->at=now;
            if(!s->id) fault(ME_REQUEST,0x75006,now);
            return 0;
        }
        if(now-s->at>=4000U) {fault(ME_NAV,0x75007,now);return 0;}
        if(g_ops_nav.ack_id!=s->id || g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return 0;
        if(g_ops_nav.state!=OPS_NAV_REACHED) {fault(ME_NAV,0x75007,now);return 0;}
        s->id=0;s->direction=0;s->at=now;
        return 0;
    }
    /* Allow fresh frames at each endpoint. Each round visits both sides and returns. */
    if(now-s->at<200U) return 0;
    if(s->leg>=8U) {fault(ME_TARGET,0x75003,now);return 0;}
    if(s->leg%4U==0U) s->first=v.single_id==3U?-1:1;
    goal=origin;
    if(s->leg%4U==0U) goal+=s->first*RING_SEARCH_RADIUS_M;
    if(s->leg%4U==2U) goal-=s->first*RING_SEARCH_RADIUS_M;
    /* On leaving the centre a readable edge digit overrides the sweep order. */
    if(!(s->leg%2U) && (v.single_id==1U || v.single_id==3U))
        goal=origin+(v.single_id==1U?RING_SEARCH_RADIUS_M:-RING_SEARCH_RADIUS_M);
    if(!view_release(now)) return 0;
    competition_field_to_ops(storage?-goal:s->x,storage?s->y:goal,&ox,&oy);
    s->id=ops_nav_move_to_limited(ox,oy,start_yaw+q->yaw_deg,.10f,4000U);
    if(!s->id) {fault(ME_REQUEST,0x75006,now);return 0;}
    s->direction=goal>axis?1:-1;s->at=now;++s->leg;
    return 0;
}
#include "stack_watch.inc"
static void observe_poll(const mission_request_t *q,uint32_t now) {
    float x,y;
    row_view_t v;
    uint16_t seq;
    mission_result_t result;
    uint8_t task=base_view(q)?PI_TASK_BLOCK:PI_TASK_RING;
    uint8_t coarse=numbered_ring(q);
    field_pose(&x,&y);
    if(!view_check(q,now)) return;
    if(stack_station(q)) stack_sample(q,now);
    if(now-g_mission.submitted>=(coarse?26000U:cfg()->action_timeout_ms)) {
        fault(ME_TARGET,q->action==OBS_ROW?0x75002:0x75003,now);return;
    }
    if(task_fault()) {fault(ME_LINK,0x75004,now);return;}
    if(!pi_bound || !task_active(task)) {
        if(coarse && c_search.id) fault(ME_LINK,0x75008,now);
        return;
    }
    g_mission.child_received=1;
    if(stack_station(q) && stack_watch.elapsed>=STACK_WAIT_MS) {
        /* OPS confirmation is logged separately from an image observation. */
        if(!stack_centered(q,now)) return;
        memset(&result,0,sizeof(result));result.id=q->id;
        result.received=result.done=result.mechanical=1;result.observed=2;
        mission_accept(&g_mission,&result,now);dispatched=0;return;
    }
    memset(&v,0,sizeof(v));v.batch=q->batch;v.phase=q->phase;
    v.axis=-x;v.yaw=field_heading();
    if(q->action==OBS_ROW) {
        static pi_localization_t l; /* Task04 only; keep full frame off the RTOS stack. */
        pi_link_get_localization(&l);
        if(!l.valid || l.age_ms>400U || now-l.last_rx_tick>400U-l.age_ms ||
           (int32_t)(l.last_rx_tick-l.age_ms-g_mission.submitted)<=0 ||
           !collect_row(q,&l,&v)) {sample.mask=0;return;}
        seq=l.seq;
    } else {
        pi_target_t target;pi_link_get_control_target(&target);
        if(coarse && !c_search_ready(q,&target,now)) return;
        if(!target.valid || target.task!=task || target.task_generation!=expected_generation ||
           target.color!=(base_view(q)?q->color:0) ||
           (int32_t)(target.last_rx_tick-target.age_ms-xy_wait_at)<=0) {
            sample.mask=0;
            if(stack_station(q)) stack_search(q,now);
            if(now-xy_wait_at>1000U) selector_set=0;
            return;
        }
        v.mask=(uint8_t)(1U<<q->slot);v.point[q->slot].dx=target.dx;v.point[q->slot].dy=target.dy;
        if(!slot_consistent(q,&v)) {sample.mask=0;return;}
        if(stack_station(q)) {
            stack_watch.step="TARGET";
            if(stack_watch.leg && view_ops.id) (void)view_release(now);
            if(g_mission.state!=M_RUNNING) return;
        }
        seq=target.seq;
    }
    if(q->action==OBS_ROW && !stable_view(&v,seq,now)) return;
    if(q->action==OBS_ROW) {
        /* Give a complete triple priority over a fleeting partial view. */
        if(v.mask!=7 && now-g_mission.submitted<1000U) return;
        survey=v;
    }
    /* A search moved away from the taught point: hold the found position. */
    if(coarse && c_search.leg && !view_ops.id) {
        view_ops.id=ops_nav_hold_at(g_ops_pose.x_m,g_ops_pose.y_m,start_yaw+q->yaw_deg);
        view_ops.at=now;
        if(!view_ops.id) {fault(ME_REQUEST,0x73005,now);return;}
    }
    memset(&result,0,sizeof(result));result.id=q->id;
    result.received=result.done=result.mechanical=result.observed=1;
    mission_accept(&g_mission,&result,now);dispatched=0;
}
/* A single BLOCK session spans the batch. Do not restart vision when a
 * different colour occupies the station: its departure proves a new dwell. */
static uint32_t raw_session_id;
static uint8_t raw_block_session(const mission_request_t *q,uint32_t now) {
    if(!need_align || align_finished || raw_session_id==q->id) return 1;
    if(expected_pi_task!=PI_TASK_BLOCK && !request_pi(PI_TASK_BLOCK)) return 0;
    raw_aim.valid=raw_aim.empty=0;raw_session_id=q->id;xy_wait_at=now;
    return 1;
}
static void raw_observe(const mission_request_t *q,uint32_t now) {
    static pi_localization_t loc;
    raw_aim_t v={0};
    uint32_t best=UINT32_MAX;
    uint8_t tie=0;
    if(!work_hold) {
        work_hold=ops_nav_hold_at(g_ops_pose.x_m,g_ops_pose.y_m,g_ops_pose.yaw_deg);
        if(!work_hold) fault(ME_REQUEST,0x73005,now);
        return;
    }
    pi_link_get_localization(&loc);
    v.capture=loc.last_rx_tick-loc.age_ms;
    v.request=q->id;v.seq=loc.seq;
    if(g_ops_nav.ack_id==work_hold && g_ops_nav.state==OPS_NAV_HOLDING &&
       loc.valid && task_active(PI_TASK_BLOCK) && (int32_t)(v.capture-xy_wait_at)>0 &&
       (int32_t)(now-v.capture)<=350) {
        for(uint8_t i=0;i<loc.block_count;i++) {
            const pi_block_t *b=&loc.blocks[i];
            if(!b->color || b->color>6U) continue;
            uint32_t d=pi_grip_distance_sq(b->dx,b->dy);
            if(d==best) tie=1;
            if(d>=best) continue;
            best=d;tie=0;v.color=b->color;
            v.dx=b->dx-PI_GRIP_DX;v.dy=b->dy-PI_GRIP_DY;
        }
        v.empty=(uint8_t)(loc.block_count==0U);
        v.valid=(uint8_t)(v.color && !tie);
    }
    taskENTER_CRITICAL();raw_aim=v;taskEXIT_CRITICAL();
}

static void alignment_poll(uint32_t now) {
    pi_target_t target;const mission_request_t *q=&g_mission.request;

    if(!need_align || align_finished || !pi_bound) return;
    if(stack_station(q)) {
        stack_sample(q,now);
        if(stack_watch.elapsed>=STACK_WAIT_MS) {stack_finish_memory(q,now);return;}
        stack_watch.step=work_hold?"XY HOLD":xy_started?"XY ALIGN":"WAIT TARGET";
    }
    if(q->action==PICK_RAW) {raw_observe(q,now);return;}
    /* The XY runtime submits STOP. Wait for that exact stop before enabling
     * OPS position hold. Keep this hold through the matching transfer pair. */
    if(xy_stop) {
        if(g_ops_goal.request_id!=xy_stop) {fault(ME_REQUEST,0x73003,now);return;}
        if(g_ops_nav.ack_id!=xy_stop) return;
        if(g_ops_nav.state!=OPS_NAV_STOPPED) {fault(ME_NAV,0x73004,now);return;}
        xy_stop=0;
        hold_at=now;
        if(station_xy(q)) {
            c_guard.tracking=0;
            field_pose(&c_guard.hold_x,&c_guard.hold_y);
            work_hold=ops_nav_hold_at(g_ops_pose.x_m,g_ops_pose.y_m,start_yaw+q->yaw_deg);
            c_guard.hold_id=work_hold;
        } else work_hold=ops_nav_hold_at(g_ops_pose.x_m,g_ops_pose.y_m,g_ops_pose.yaw_deg);
        if(!work_hold) fault(ME_REQUEST,0x73005,now);
        return;
    }
    if(work_hold) {
        if(g_ops_nav.ack_id!=work_hold || g_ops_nav.state!=OPS_NAV_HOLDING) {
            return;
        }
        if(station_xy(q) &&
           fabsf(remainderf(field_heading()-q->yaw_deg,360.f))>cfg()->start_yaw_tolerance_deg) return;
        /* Last empty-hand check before the view can be occluded. */
        if((numbered_ring(q) && pi_link_c_ring_paused()) || pi_link_block_paused()) return;
        pi_link_get_alignment_target(&target,1U);
        if(target.valid && (int32_t)(target.last_rx_tick-target.age_ms-hold_at)<=0) return;
        if(!target.valid || target.task_generation!=expected_generation || target.task!=expected_pi_task ||
           target.color!=(numbered_ring(q)?0:q->color) || abs(target.dx)>=NAV_VISUAL_LIMIT_PX ||
           abs(target.dy)>=NAV_VISUAL_LIMIT_PX) {
            (void)ops_nav_stop();work_hold=0;align_finished=2;return;
        }
        if(stack_station(q)) stack_watch.step="XY OK";
        align_finished=1;return;
    }
    if(!selector_set) reset_selector(q);
    if(!xy_started) {
        pi_link_get_control_target(&target);
        if(numbered_ring(q) && !c_search_ready(q,&target,now)) return;
        if(!target.valid || target.task!=expected_pi_task || target.task_generation!=expected_generation ||
           target.color!=(numbered_ring(q)?0:q->color) ||
           (int32_t)(target.last_rx_tick-target.age_ms-xy_wait_at)<=0) {
            if(now-xy_wait_at>1000U) reset_selector(q);
            return;
        }
        if(q->action==ALIGN_SLOT) {
            row_view_t v;float x,y;
            memset(&v,0,sizeof(v));field_pose(&x,&y);
            v.axis=-x;v.yaw=field_heading();
            v.point[q->slot].dx=target.dx;v.point[q->slot].dy=target.dy;
            if(!slot_consistent(q,&v)) {return;}
        }
        if(station_xy(q)) {
            if(!view_release(now)) return;
            /* Reacquiring the target at a new position must not move the origin. */
            if(!c_guard.origin_valid) {
                field_pose(&c_guard.start_x,&c_guard.start_y);
                c_guard.origin_valid=1;c_guard.offset=0.f;
            }
            c_guard.tracking=1;
            xy_id=visual_xy_runtime_start_yaw(now,start_yaw+q->yaw_deg);
        } else xy_id=visual_xy_runtime_start(now);
        if(!xy_id) {fault(ME_REQUEST,0x73001,now);return;}
        xy_started=1;return;
    }
    /* A lock can also disappear during the XY pose-ready dwell. */
    if(g_visual_xy.state==VISUAL_XY_WAIT_LINK) {
        pi_link_get_control_target(&target);
        if(!target.valid && !(numbered_ring(q) && pi_link_c_ring_paused()) && !pi_link_block_paused()) {
            visual_xy_runtime_cancel();align_finished=2;return;
        }
    }
    visual_xy_test_poll(now,1);
    if(g_visual_xy.runtime_request!=xy_id) {fault(ME_REQUEST,0x73002,now);return;}
    if(g_visual_xy.state==VISUAL_XY_REACHED) {
        xy_stop=g_ops_goal.request_id;visual_xy_runtime_cancel();return;
    }
    if(g_visual_xy.state>=VISUAL_XY_STOPPED) {
        /* Only before contact may we reacquire this same target.
         * All link/OPS/actuator failures are latched by the global gates. */
        if(g_visual_xy.reason==8U && pi_link_heartbeat_online() && g_ops_pose.valid) {
            visual_xy_runtime_cancel();align_finished=2;return;
        }
        fault(ME_TARGET,0x73000U+g_visual_xy.reason,now);
    }
}
static void publish_raw_view(const mission_request_t *q) {
    raw_view_t v={0};
    raw_aim_t a;
    taskENTER_CRITICAL();a=raw_aim;taskEXIT_CRITICAL();
    v.request=q->id;v.want=q->color;
    if(a.request==q->id && a.valid) {
        v.seen=a.color;v.match_ok=(a.color==q->color);v.dx=a.dx;v.dy=a.dy;
    }
    v.stage=!pi_bound?"WAIT PI":(!v.seen && !(a.request==q->id && a.empty))?
            "WAIT FRAME":raw_stage?raw_stage:"WAIT ARM";
    taskENTER_CRITICAL();raw_view=v;taskEXIT_CRITICAL();
}
static uint8_t raw_entry(const mission_request_t *q) {
    return q->kind==MC_NAV && q->phase==P_RAW && q->slot==CP_R;
}
static inline uint8_t arm_window(const mission_request_t *q,uint32_t now,uint32_t error) {
    if(q->action==ARM_VIEW && (q->phase==P_C_PLACE || q->phase==P_T_PLACE))
        return view_check(q,now);
    if(action_window(q)) return 1;
    fault(ME_NAV,error,now);return 0;
}
#include "station_recovery.inc"
static comm_sample_t comm_sample(uint32_t now,uint8_t ready) {
    comm_sample_t s={0};
    uint32_t tick;
    s.stage=comm_stage(&g_mission);s.batch=g_mission.batch;
    s.ready=ready;s.automatic=g_control_mode==CONTROL_MODE_AUTO;
    s.pose=g_ops_pose.valid;s.ops_age=g_ops_pose.age_ms;
    s.jump=g_ops_nav.state==OPS_NAV_POSE_JUMP;s.ops_rx=g_ops_nav.rx_errors;
    taskENTER_CRITICAL();
    tick=task06_tick;
    s.pi_age=pi_link_heartbeat_age_ms();s.online=pi_link_heartbeat_online();
    s.pi_rx=g_pi_rx_errors;s.can=g_chassis_can_tx_drop_count;s.gm=g_6020_tx_drop_count;
    s.bus_off=g_can_bus_off_count;s.oneshot=g_can_command_drops;
    s.addr=g_can_drop_addr;s.cmd=g_can_drop_cmd;
    taskEXIT_CRITICAL();
    s.late=(int32_t)(now-tick)>0?now-tick:0U;
    return s;
}
void competition_poll(uint32_t now,uint8_t chassis_ready) {
    mission_request_t q;mission_result_t r;pi_task_info_t info;uint8_t ready;
    task04_tick=now;
    if(terminal()) return;
    if(g_competition_stop) {fault(ME_ABORT,0,now);return;}
    if(arm_fault) {fault(ME_ARM,arm_fault,now);return;}
    if(g_mission.state==M_WAIT_READY) {
        uint8_t ops=g_ops_pose.valid,pi=pi_link_heartbeat_online(),arm=arm_ready;
        uint8_t gm=gm6020_get_feedback(0,0);
        ready=(uint8_t)(chassis_ready && ops && pi && arm && gm && !peer_late(now,task06_tick));
        startup_sample(now,chassis_ready,ops,pi,gm,arm,
            ready && stable?now-stable_at:0U,ready && stable?g_ops_pose.frames-stable_frames:0U);
        if(!ready) {stable=0;return;}
        if(!stable) {stable=1;stable_at=now;stable_frames=g_ops_pose.frames;return;}
        if(now-stable_at<200U || g_ops_pose.frames-stable_frames<2U) return;
        capture_start();
        comm_base=comm_sample(now,chassis_ready);
        mission_ready(&g_mission,now);
    }
    {
        comm_sample_t sample_now=comm_sample(now,chassis_ready);
        uint32_t code=comm_check(now,&sample_now);
        if(arm_fault) {fault(ME_ARM,arm_fault,now);return;}
        if(code) {
            sample_now.code=code;
            comm_failure=sample_now;
            fault(ME_LINK,code,now);return;
        }
    }
    if(competition_limit_reached(now-g_mission.started,cfg()->match_limit_ms)) {fault(ME_TIMEOUT,0x74004,now);return;}
    if(road_limit_exceeded()) {fault(ME_NAV,0x7400E,now);return;}
    pi_link_get_task_info(&info);
    if(qr_task_sent && !qr_locked && task_fault()) {fault(ME_LINK,0x72002,now);return;}
    if(expected_pi_task) {
        if(pi_bound && (info.generation!=expected_generation || info.state!=PI_TASK_ACTIVE || info.active_task!=expected_pi_task)) {
            fault(ME_REQUEST,0x7400C,now);return;
        }
        if(!pi_bound && info.state==PI_TASK_ACTIVE && info.active_task==expected_pi_task) {
            expected_generation=info.generation;pi_bound=1;
        }
    }
    if(recovery.align_request || recovery.nav.code) {
        if(recovery_service(now)) return;
    }
    if(!view_service(now)) return;
    if(work_hold && (g_ops_goal.request_id!=work_hold ||
       (g_ops_nav.ack_id==work_hold && g_ops_nav.state!=OPS_NAV_RUNNING && g_ops_nav.state!=OPS_NAV_HOLDING))) {
        fault(ME_NAV,0x73006,now);return;
    }
    if(recovery.arm.code && !recovery.skip_color) return;
    if(recovery.reissue || (!dispatched && mission_next(&g_mission,now,&q))) {
        if(recovery.reissue) {q=g_mission.request;recovery.reissue=0;}
        dispatched=1;nav_id=0;xy_started=0;
        waiting_for_raw=0;request_watch_at=now;
        if(q.kind==MC_ARM && q.action==PICK_RAW) {
            raw_session_id=0;raw_aim.valid=raw_aim.empty=0;
        }
        if(!recall_stop(&q)) {fault(ME_INVENTORY,0x74010,now);return;}
        g_mission.request.x=q.x;g_mission.request.y=q.y;
        if(q.kind==MC_OBSERVE && q.action==OBS_SLOT && base_view(&q)) stack_begin(&q,now);
        else if(q.action!=ALIGN_SLOT) stack_watch.active=0;
        if(q.kind!=MC_ARM || q.action!=ALIGN_SLOT) selector_set=0;
        if(q.kind==MC_ARM && station_xy(&q)) {
            memset(&c_guard,0,sizeof(c_guard));
            c_guard.phase=q.phase;c_guard.batch=q.batch;c_guard.item=q.item;
            field_pose(&c_guard.start_x,&c_guard.start_y);
        }
        if(q.kind==MC_NAV || q.kind==MC_TURN) {
            float x,y;field_pose(&x,&y);
            if(!route_axis(&q,x,y)) {fault(ME_CONFIG,0x74005,now);return;}
            if(q.kind==MC_NAV && q.phase==P_SCAN && q.slot==CP_E2 && !qr_prewarm(now)) return;
            if(q.kind==MC_TURN) {
                if(!turn_window(&q,g_mission.picks,x,y)) {fault(ME_NAV,0x7400F,now);return;}
                nav_id=ops_nav_rotate_in_place(remainderf(q.yaw_deg-field_heading(),360.0f));
            } else if(station_goal(&q)) nav_id=station_hold(&q);
            else if(q.slot==CP_S2 && q.phase==P_HOME) nav_id=ops_nav_move_to(start_x,start_y,start_yaw);
            /* All route points use normal OPS braking. Only scan_poll uses the QR search cap. */
            else nav_id=move_field(q.x,q.y,q.yaw_deg);
            if(!nav_id) {fault(ME_REQUEST,0x74006,now);return;}
            if(raw_entry(&q)) {
                /* Task06 prepares the arm under this same navigation ID. */
                mission_request_t prep=q;
                if(!request_pi(PI_TASK_BLOCK)) {fault(ME_REQUEST,0x74009,now);return;}
                prep.action=ARM_VIEW;
                taskENTER_CRITICAL();arm_box=prep;taskEXIT_CRITICAL();
            }
        } else if(q.kind==MC_OBSERVE) {
            uint8_t task=base_view(&q)?PI_TASK_BLOCK:PI_TASK_RING;
            sample.mask=0;
            if(q.action==OBS_ROW) survey.mask=0;
            if(numbered_ring(&q)) memset(&c_search,0,sizeof(c_search));
            if(expected_pi_task!=task && !request_pi(task)) {fault(ME_REQUEST,0x75005,now);return;}
        } else if(q.kind==MC_ARM) {
            need_align=align_finished=align_released=0;
            if((q.action==TAKE || q.action==STOW || q.action==PLACE_C ||
                q.action==PLACE_T || q.action==STACK_T) && !work_hold) {
                fault(ME_NAV,0x73007,now);return;
            }
            if(!arm_window(&q,now,0x74007)) return;
            if(q.action==PICK_C && !view_ops.id) {
                /* First reverse pickup is in place, without a navigation leg. */
                view_ops.id=station_hold(&q);view_ops.at=now;
                if(!view_ops.id) {fault(ME_REQUEST,0x73005,now);return;}
            }
            taskENTER_CRITICAL();arm_box=q;taskEXIT_CRITICAL();
        }
    }
    if(terminal()) {
        if(g_mission.state==M_FAILED) fault(g_mission.error,g_mission.raw_error,now);else stop_all();
        return;
    }
    if(!g_mission.awaiting) return;
    q=g_mission.request;
    /* The turntable may need an entire revolution. Motion has its own watchdog. */
    waiting_for_raw=(uint8_t)(q.kind==MC_ARM && q.action==PICK_RAW && arm_received_id==q.id &&
        need_align && !align_finished && pi_bound && task_active(PI_TASK_BLOCK));
    if(waiting_for_raw) request_watch_at=now;
    if(q.kind!=MC_QR && now-request_watch_at>=(q.kind==MC_ARM?cfg()->raw_wait_ms+12U*cfg()->action_timeout_ms:30000U)) {
        fault(ME_TIMEOUT,0x7400B,now);return;
    }
    if(q.kind==MC_NAV || q.kind==MC_TURN) {
        if(raw_entry(&q)) {
            taskENTER_CRITICAL();r=arm_result;taskEXIT_CRITICAL();
            if(r.id==q.id && r.raw_error) {fault(ME_ARM,r.raw_error,now);return;}
            if(task_fault()) {fault(ME_LINK,0x7400A,now);return;}
        }
        if(nav_id && nav_done(now)) {
            if(raw_entry(&q) && (!pi_bound || r.id!=q.id || !r.done || !r.mechanical)) return;
            if(q.kind==MC_NAV && q.phase==P_HOME && q.slot==CP_S2 && !whole_vehicle_home()) fault(ME_NAV,0x7400D,now);
            else accepted(now,0,1,0);
        }
    }
    else if(q.kind==MC_QR) scan_poll(now);
    else if(q.kind==MC_OBSERVE) {
        if(q.action==OBS_SLOT && !selector_set && pi_bound) reset_selector(&q);
        observe_poll(&q,now);
    }
    else {
        if(!arm_window(&q,now,0x74008)) return;
        if(q.action==PICK_RAW) {
            if(task_fault()) {fault(ME_LINK,0x7400A,now);return;}
            if(need_align && !raw_block_session(&q,now)) {fault(ME_REQUEST,0x74009,now);return;}
        } else if(q.action==PICK_C || q.action==ALIGN_SLOT) {
            uint8_t wanted=numbered_ring(&q)?PI_TASK_RING:PI_TASK_BLOCK;
            if(expected_pi_task!=wanted && !request_pi(wanted)) {fault(ME_REQUEST,0x74009,now);return;}
            if(task_fault()) {fault(ME_LINK,0x7400A,now);return;}
        }
        if(align_released==2U) {
            if(station_xy(&q)) {c_guard.tracking=0;c_guard.hold_id=0;}
            xy_started=0;reset_selector(&q);
            taskENTER_CRITICAL();align_released=0;align_finished=0;taskEXIT_CRITICAL();
        }
        if(q.action!=PICK_RAW || raw_session_id==q.id) alignment_poll(now);
        if(q.action==PICK_RAW && need_align && raw_session_id==q.id) publish_raw_view(&q);
        taskENTER_CRITICAL();r=arm_result;taskEXIT_CRITICAL();
        if(arm_received_id==q.id) g_mission.child_received=1;
        if(r.id==q.id && r.done) {
            if(q.phase==P_HOME && q.action==ARM_STOW && !whole_vehicle_home()) {fault(ME_NAV,0x7400D,now);return;}
            if(work_hold && ((q.action==STOW && (q.phase!=P_RAW || q.item==2U)) || q.action==PLACE_C || q.action==PLACE_T || q.action==STACK_T)) {
                (void)ops_nav_stop();work_hold=0;
            }
            accepted(now,r.raw_error,r.mechanical,r.material);
            if(g_mission.state==M_RUNNING && r.mechanical && !r.raw_error) remember_stop(&q);
        }
    }
}
uint8_t competition_drive_permitted(uint32_t now) {
    if(g_mission.state!=M_RUNNING || peer_late(now,task06_tick) || !pi_link_heartbeat_online()) return 0;
    if(recovery.arm.code || recovery.align_request) return 0;
    if(recovery.nav.code) return recovery.safe && recovery.moving &&
        g_ops_goal.request_id==recovery.goal && g_ops_nav.ack_id==recovery.goal &&
        g_ops_nav.state==OPS_NAV_RUNNING;
    if(view_ops.stop) return 0;
    if(stack_watch.active && stack_watch.memory && need_align && !align_finished &&
       !g_visual_y.hold_ready) return 0;
    if(view_ops.id) return (uint8_t)(g_ops_pose.valid && g_ops_goal.request_id==view_ops.id &&
        g_ops_nav.ack_id==view_ops.id && (g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_HOLDING));
    if((numbered_ring(&g_mission.request) && g_mission.request.action==ALIGN_SLOT &&
        pi_link_c_ring_paused()) || (need_align && !align_finished && pi_link_block_paused())) return 0;
    if(work_hold) return (uint8_t)(g_ops_goal.request_id==work_hold && g_ops_nav.ack_id==work_hold &&
        (g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_HOLDING));
    if(c_search.id && !c_search.stopping && g_ops_goal.request_id==c_search.id &&
       numbered_ring(&g_mission.request) && (g_mission.request.action==OBS_SLOT ||
       (g_mission.request.action==ALIGN_SLOT && need_align && !align_finished && !xy_started))) return 1;
    if(g_mission.request.kind==MC_NAV || g_mission.request.kind==MC_TURN || (g_mission.request.kind==MC_QR && nav_id)) return 1;
    return (uint8_t)(need_align && !align_finished && visual_xy_test_drive_permitted(now));
}

/* Arm action child FSM. Feedback queries are polling only.
 * Task06 owns both raw reach and closed-loop supervision at the car slots.
 * Only empty-hand pickups and ALIGN_SLOT can request XY. */
typedef enum { A_IDLE,A_CLEAR=2,A_ROTATE,A_ALIGN=5,A_LOWER,
               A_GRIP=8,A_RAISE,A_STOWED=12,A_BACK_WORK=15,
               A_HOME_OPEN=18,A_HOME_ZERO,A_RACK_RETURN,A_HOME_RACK,A_PREP_RAW,A_RESTORE_RAW } arm_state_t; /* Retain OLED IDs after removing retreat states. */
static arm_state_t ast;
/* Task06 freezes the clearance move before STOP can alter feedback. */
static struct {
    float start,goal,position,peak;
    int rpm10;
    uint32_t frames,drops;
    uint16_t en,fd;
    uint8_t issued;
} clear_diag;
/* Task06 publishes the last home sample before arm_finish clears ast and
 * stops the PID. CMD is the controller output, not an acknowledgement. */
typedef struct {
    uint32_t elapsed;
    int16_t rpm,cmd;
    uint16_t angle10,peak;
    int lift_rpm10;
    uint8_t stage,zero;
} home_view_t;
static volatile home_view_t home_view;
static int16_t home_cmd;
static void home_sample(uint32_t elapsed,const moto_info_t *gm,float rpm,uint8_t zero) {
    home_view_t v;
    v.stage=(uint8_t)ast;v.elapsed=elapsed;v.zero=zero;
    v.angle10=(uint16_t)(((uint32_t)gm->rotor_angle*3600U+4096U)/8192U);
    v.rpm=gm->rotor_speed;v.lift_rpm10=(int)roundf(rpm*10.0f);
    if(home_view.stage!=v.stage) {
        v.peak=0;home_cmd=0;
    } else {
        v.peak=home_view.peak;
    }
    v.cmd=home_cmd;
    if(abs(v.cmd)>v.peak) v.peak=(uint16_t)abs(v.cmd);
    taskENTER_CRITICAL();home_view=v;taskEXIT_CRITICAL();
}
static mission_request_t aq;
static uint32_t arm_started,phase_started,pose_frames,axis_epoch,axis_errors,gm_epoch;
static uint32_t last_poll,settled_at;
static uint8_t id5_written;
static uint8_t poll_rpm;
static uint8_t entered,settling,initialized;
static uint8_t idle_pose;
static float idle_lift,idle_angle;
static float target_axis,home_mark;
static id6_relative_t lift_ref; /* Task06 owns the initial ID5 encoder reference. */
static const competition_pose_t *ap;
static competition_car_path_t car_path;
static uint8_t car_action(void) {return (uint8_t)(aq.action==STOW || aq.action==TAKE);}
static uint8_t picking(void) {return (uint8_t)(aq.action==PICK_RAW || aq.action==PICK_C || aq.action==TAKE);}
static uint8_t homing(void) {return (uint8_t)(aq.action==ARM_HOME || aq.action==ARM_STOW);}
static uint8_t pose_index(void) {
    switch(aq.action) {
    case PICK_RAW:return AP_RAW;
    case STOW:case TAKE:return AP_CAR;
    case PICK_C:case PLACE_C:case PLACE_T:return AP_GROUND;
    case STACK_T:return AP_STACK;
    case ARM_SCAN:return AP_QR;
    default:return AP_HOME;
    }
}
static uint8_t stop_lift(void) {
    uint32_t before;
    uint8_t ok;
    id5_written=1;
    vTaskSuspendAll();
    before=g_chassis_can_tx_drop_count;
    X_V2_Stop_Now(5U,false);
    ok=before==g_chassis_can_tx_drop_count;
    if(!ok) arm_fault=0x81018U;
    (void)xTaskResumeAll();
    return ok;
}
static void arm_stop(void);
#include "raw_pick.inc"
static void arm_stop(void) {
    rack_abort();
    visual_y_align_release();gimbal_stop();
    if(initialized) {
        (void)stop_lift();
        initialized=0;
    }
}
static void arm_finish(uint32_t error,uint8_t raised) {
    mission_result_t r;memset(&r,0,sizeof(r));r.id=aq.id;r.raw_error=error;r.done=1;r.mechanical=(uint8_t)!error;r.material=0; /* action-only ledger */
    r.received=1;
    if(!error) {

        if(aq.action==PICK_RAW) dwell.armed=0;
        idle_pose=1;
        idle_lift=raised?ap->carry_lift_deg:ap->contact_lift_deg;
        idle_angle=(aq.action==PICK_RAW || ast==A_RESTORE_RAW)?rack.yaw:COMP_WORK_DEG;
    }
    if(error && rack.active && error>=0x81030U && error<=R_NOT_REACHED) rack_snapshot(error);
    if(error) arm_stop();
    taskENTER_CRITICAL();arm_result=r;taskEXIT_CRITICAL();ast=A_IDLE;
}
static uint32_t arm_phase_timeout(arm_state_t state) {
    if(state==A_ROTATE || state==A_BACK_WORK)
        return CPI_COMP_GM_ROTATE_TIMEOUT_MS;
    return cfg()->action_timeout_ms;
}
static void phase(arm_state_t s,uint32_t now) {ast=s;arm_last_stage=(uint8_t)s;entered=settling=0;phase_started=now;}
static void move_lift(float target,uint32_t now) {
    axis_feedback_t a;float delta;uint8_t ok;
    if(!fresh_axis(&a,0,&now)) {arm_finish(0x81001U,0);return;}
    if(!lift_ref.valid) {arm_finish(0x81016,0);return;}
    target+=lift_ref.zero;
    target_axis=target;delta=target-a.pos;pose_frames=a.frames;
    if(ast==A_CLEAR) {
        memset(&clear_diag,0,sizeof(clear_diag));
        clear_diag.start=a.pos;
        clear_diag.goal=target-lift_ref.zero;
        move_reply=ID5_NO_REPLY;
    }
    /* Already at the mark: wait for new feedback, avoid zero-length moves. */
    if(delta==0.0f && fabsf(a.rpm)<=2.0f) return;
    vTaskSuspendAll();
    if(ast==A_CLEAR) {
        clear_diag.issued=1;
        clear_diag.drops=g_chassis_can_tx_drop_count;
    }
    id5_written=1;
    ok=id5_move_once(delta,800U);
    if(!ok) arm_fault=0x81018U;
    if(ast==A_CLEAR) clear_diag.drops=g_chassis_can_tx_drop_count-clear_diag.drops;
    (void)xTaskResumeAll();
    if(!ok) arm_finish(arm_fault,0);
}
static uint8_t lift_reached(uint32_t now) {
    axis_feedback_t a;
    if(!fresh_axis(&a,0,&now)) return 0;
    return (uint8_t)(a.frames!=pose_frames && axis_at_goal(a.pos-target_axis,&a,phase_started));
}
static uint8_t settled(uint8_t ok,uint32_t now) {
    if(!ok) {settling=0;return 0;}
    if(!settling) {settling=1;settled_at=now;return 0;}
    return (uint8_t)(now-settled_at>=200U);
}
void competition_arm_init(void) {
    id5_rejected=0;
    enable_reply=move_reply=ID5_NO_REPLY;
    home_view.stage=0;home_cmd=0;
    lift_ref.valid=0U;
    poll_rpm=id5_written=0;last_poll=HAL_GetTick()-10U;
    ast=A_IDLE;aq.id=0;task06_tick=HAL_GetTick();arm_ready=0;initialized=idle_pose=0;arm_fault=0;
    rack_fd_wait=0;rack_fd_reply=0;
    memset((void *)&rack_diag,0,sizeof(rack_diag));
    memset(&rack,0,sizeof(rack));raw_stage=NULL;raw_reach10=0;
    visual_y_align_init();
}
/* Periodic reads yield to a write. GM still runs on every Task06 cycle. */
void competition_arm_query_id5(uint32_t now) {
    if(id5_written || arm_fault || arm_cancel || peer_late(now,task04_tick) || competition_config_error()) return;
    if(rack.active) {
        vTaskSuspendAll();
        rack_query(now);
        (void)xTaskResumeAll();
    }
    if(now-last_poll<((initialized && ast==A_IDLE)?20U:10U)) return;
    last_poll=now;
    vTaskSuspendAll();
    X_V2_Read_Sys_Params(5U,poll_rpm?S_VEL:S_CPOS);
    (void)xTaskResumeAll();
    poll_rpm^=1U;
}
/* Slot transfers keep the observation extension. A_RESTORE_RAW must be
 * free to return to the memorized pickup reach after the turn back. */
#define SLOT_DRIFT_DEG 2.f
#define SLOT_LOWER_DEG 1.f
#define SLOT_LOWER_RPM 2.f
static uint8_t slot_active(void) {
    return car_action() && ast!=A_IDLE && ast!=A_RESTORE_RAW;
}
static uint8_t slot_reach_ready(uint32_t now,const moto_info_t *gm) {
    axis_feedback_t a;
    float goal=rack.zero-RACK_OBSERVE_DEG;
    uint8_t lowering=ast==A_LOWER && !entered;
    if(!rack.active || (rack.state!=R_PARK && rack.state!=R_MOVE)) {
        arm_finish(0x8103A,0);return 0;
    }
    if(rack.state==R_MOVE) {
        /* Reuse the existing FD acknowledgement, motion and timeout checks.
         * Never restart a trajectory while its acknowledgement is pending. */
        int result=rack_step(now,gm);
        if(result<0) arm_finish((uint32_t)-result,0);
        return 0;
    }
    if(!fresh_axis(&a,1,&now)) {arm_finish(rack_loss(&a,now),0);return 0;}
    if(rack_stall.pending || rack_drive(rack_flags)) return 0;
    /* Require both channels to have updated since the turn settled. */
    if(lowering && ((int32_t)(a.pos_tick-phase_started)<=0 ||
                    (int32_t)(a.vel_tick-phase_started)<=0)) return 0;
    if(fabsf(a.pos-goal)>(lowering?SLOT_LOWER_DEG:SLOT_DRIFT_DEG) || rack.goal!=goal) {
        (void)rack_position(goal);
        return 0;
    }
    return !lowering || (fabsf(a.rpm)<=SLOT_LOWER_RPM &&
                         gimbal_is_target_reached(gm->rotor_angle,gm->rotor_speed));
}
int16_t competition_arm_poll(uint32_t now) {
    mission_request_t box;axis_feedback_t lift;moto_info_t gm;uint32_t epoch;uint8_t valid;
    int16_t voltage=0;uint8_t was_entered=entered;
    id5_written=0;
    task06_tick=now;
    if(arm_cancel || peer_late(now,task04_tick)) {
        if(ast!=A_IDLE || initialized) {
            if(!arm_cancel && !arm_fault) arm_fault=0x81015U;
            arm_stop();initialized=0;ast=A_IDLE;
        }
        arm_ready=0;
        return 0;
    }
    if(competition_config_error()) return 0;
    if(id5_rejected && !arm_fault) {
        arm_fault=0x81019U;arm_ready=0;
        arm_stop();initialized=0;ast=A_IDLE;
        return 0;
    }
    valid=(uint8_t)(fresh_axis(&lift,0,&now) && gm6020_get_feedback(&gm,&epoch));
    arm_ready=valid;
    if(initialized && (!valid || epoch!=gm_epoch || lift.epoch!=axis_epoch || lift.errors!=axis_errors)) {
        arm_fault=0x81011;arm_stop();initialized=0;return 0;
    }
    if(arm_fault) return 0;
    if(rack.active) {
        int code=rack_bad(now);
        if(code==R_STALL || recovery.arm.code==R_STALL) {
            code=stall_recovery(code,now);
            if(!code && recovery.arm.code==R_STALL) {
                /* Maintain the GM service while Task04 holds the chassis at zero. */
                if(ast==A_ALIGN && aq.action!=PICK_RAW && !align_finished && !recovery.nav.code) {
                    uint8_t status=visual_y_chassis_hold(&voltage);
                    if(status>=2U) {arm_finish(0x81020U+status,0);return 0;}
                    return voltage;
                }
                return initialized?gimbal_update(gm.rotor_angle,gm.rotor_speed):0;
            }
        }
        if(code) {
            rack_snapshot((uint32_t)code);
            arm_fault=(uint32_t)code;arm_stop();ast=A_IDLE;return 0;
        }
    }
    /* Never advance a transfer or replay a gripper command during recovery. */
    if(recovery.nav.code || recovery.align_request) {
        uint8_t clear=initialized && valid && lift_ref.valid &&
            (fabsf(id6_relative_deg(&lift_ref,lift.pos)-cfg()->clearance_lift_deg)<=2.f ||
             (ast==A_IDLE && g_mission.arm_stowed && idle_pose &&
              fabsf(id6_relative_deg(&lift_ref,lift.pos)-idle_lift)<=2.f)) &&
            fabsf(lift.rpm)<=2.f && !rack_stall.pending && rack.state==R_PARK &&
            ((ast==A_IDLE && idle_pose &&
              fabsf(remainderf(gm.rotor_angle*(360.f/8192.f)-idle_angle,360.f))<=CPI_COMP_GM_ARRIVAL_DEG) ||
             ast==A_ALIGN || ast==A_ROTATE || ast==A_BACK_WORK || ast==A_RAISE ||
             ast==A_CLEAR || (ast==A_LOWER && !entered));
        if((ast==A_LOWER && entered) || ast==A_GRIP) {
            /* A previously posted descent cannot be paused by suppressing new writes. */
            recovery.safe=0;arm_stop();ast=A_IDLE;idle_pose=0;
            return 0;
        }
        recovery.safe=clear;
        if(recovery.nav.code && ast==A_ALIGN && aq.action!=PICK_RAW)
            phase_started=now;
        return initialized?gimbal_update(gm.rotor_angle,gm.rotor_speed):0;
    }
    if(initialized && idle_pose && ast==A_IDLE && valid) {
        float dz=id6_relative_deg(&lift_ref,lift.pos)-idle_lift;
        float da=remainderf(gm.rotor_angle*(360.f/8192.f)-idle_angle,360.f);
        if(fabsf(dz)>2.f || fabsf(da)>CPI_COMP_GM_ARRIVAL_DEG || recovery.arm.code==0x81013U) {
            if(idle_lift!=cfg()->clearance_lift_deg || fabsf(dz)>10.f || fabsf(da)>8.f ||
               !arm_retry(0x81013U,now,2000U)) {
                arm_fault=0x81013;arm_stop();idle_pose=0;return 0;
            }
            if(fabsf(dz)>2.f && !recovery.sent && fabsf(lift.rpm)<=2.f) {
                recovery.sent=1;move_lift(idle_lift,now);
                if(arm_fault || arm_result.raw_error) {arm_fault=0x81018U;return 0;}
            }
            if(fabsf(dz)<=2.f && fabsf(lift.rpm)<=2.f &&
               fabsf(da)<=CPI_COMP_GM_ARRIVAL_DEG && gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed)) {
                if(!recovery.good) recovery.good=now;
                if(now-recovery.good>=200U) retry_done(&recovery.arm,now);
            } else recovery.good=0;
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        }
    }
    taskENTER_CRITICAL();box=arm_box;taskEXIT_CRITICAL();
    if(ast==A_IDLE && box.id && box.id!=aq.id) {
        if(!valid) return 0; /* bounded globally by ready/action deadline */
        dwell.armed=0; /* Never reuse a change from another arm request. */
        aq=box;ap=&cfg()->poses[pose_index()];arm_started=now;
        if(car_action()) {
            if(aq.slot>=3U) {arm_finish(0x81014,0);return 0;}
            car_path=competition_car_path(aq.slot);
        }
        uint8_t stack_ready=idle_pose && aq.phase==P_T_PLACE && aq.batch==1U &&
            aq.action==ALIGN_SLOT && lift_ref.valid && idle_angle==COMP_WORK_DEG &&
            idle_lift==cfg()->clearance_lift_deg &&
            fabsf(id6_relative_deg(&lift_ref,lift.pos)-idle_lift)<=2.f && fabsf(lift.rpm)<=2.f &&
            fabsf(remainderf(gm.rotor_angle*(360.f/8192.f)-COMP_WORK_DEG,360.f))<=CPI_COMP_GM_ARRIVAL_DEG &&
            gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed);
        idle_pose=0;
        arm_received_id=aq.id;
        gm_epoch=epoch;axis_epoch=lift.epoch;axis_errors=lift.errors;
        /* Only the first request can acquire the marked ID5 zero. */
        if((aq.action==ARM_HOME && (initialized || lift_ref.valid)) ||
           (aq.action!=ARM_HOME && !initialized)) {
            arm_finish(0x81010,0);return 0;
        }
        if(aq.action==ARM_VIEW && aq.kind==MC_NAV && aq.phase==P_RAW && aq.slot==CP_R) {
            if(!rack.active || rack.state!=R_PARK) {arm_finish(0x8103A,0);return 0;}
            rack.calibrated=0;rack.batch=aq.batch;rack.yaw=COMP_WORK_DEG;
            phase(A_PREP_RAW,now);
            move_lift(cfg()->clearance_lift_deg,now);
            if(ast==A_IDLE) return 0;
            /* Count from the end of the ID5 write. Keep polling safety and GM. */
            rack.prep_at=HAL_GetTick();rack.pending=1;
        } else if(aq.action==PICK_RAW) {
            if(!rack.active || rack.state!=R_PARK || rack.batch!=aq.batch ||
               rack.calibrated!=(aq.item!=0U) ||
               fabsf(lift.pos-lift_ref.zero-cfg()->clearance_lift_deg)>2.f) {
                arm_finish(0x8103A,0);return 0;
            }
            rack_watch(now);
            phase(A_ALIGN,now);need_align=1;
        } else if(stack_ready) {
            phase(A_ALIGN,now);need_align=1;
        } else phase(aq.action==ARM_HOME?A_HOME_OPEN:A_CLEAR,now);
        was_entered=0;
    }
    if(ast==A_IDLE) {
        if(idle_pose && initialized) {
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        }
        return 0;
    }
    if(!valid || epoch!=gm_epoch || lift.epoch!=axis_epoch || lift.errors!=axis_errors) {arm_finish(0x81011,0);return 0;}
    if(aq.action==ARM_HOME) home_sample(now-phase_started,&gm,lift.rpm,lift_ref.valid);
    if(ast==A_CLEAR && was_entered) {
        float travel=fabsf(lift.pos-clear_diag.start);
        if(travel>clear_diag.peak) clear_diag.peak=travel;
        clear_diag.position=lift.pos-lift_ref.zero;
        clear_diag.rpm10=(int)roundf(lift.rpm*10.0f);
        clear_diag.frames=lift.frames-pose_frames;
        clear_diag.en=enable_reply;
        clear_diag.fd=move_reply;
    }
    if(ast==A_ALIGN && aq.action==PICK_RAW && waiting_for_raw && !align_finished)
        arm_started=phase_started=now;
    if((ast!=A_ALIGN && now-phase_started>=arm_phase_timeout(ast)) ||
       now-arm_started>=cfg()->raw_wait_ms+12U*cfg()->action_timeout_ms) {
        arm_finish(0x81012U,0);return 0;
    }
    /* The marked height must remain unchanged through the empty-hand turn.
     * home_mark is only a drift guard, not the ID5 software origin. */
    if(ast==A_HOME_OPEN && !was_entered) {
        entered=1;home_mark=lift.pos;
        if(!SG90_StartAtAngle(cfg()->grip_open_deg)) arm_finish(0x81017,0);
        return 0;
    }
    if(aq.action==ARM_HOME && fabsf(lift.pos-home_mark)>2.0f) {
        arm_finish(0x81016,0);return 0;
    }
    if(ast==A_HOME_OPEN) {
        if(now-phase_started<cfg()->grip_settle_ms) return 0;
        phase(A_ROTATE,now);
        return 0;
    }
    if(ast==A_HOME_ZERO) {
        int status;
        /* Keep the same 210 degree PID target and output on every tick,
         * including the ID5 enable, observation and handoff ticks. */
        voltage=gimbal_update(gm.rotor_angle,gm.rotor_speed);
        home_cmd=voltage;
        if(!settled(gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed),now))
            return voltage;
        if(!initialized) {
            if(fabsf(lift.rpm)>2.0f || (int32_t)(lift.pos_tick-phase_started)<=0 ||
               (int32_t)(lift.vel_tick-phase_started)<=0) return voltage;
            id5_written=1;
            vTaskSuspendAll();valid=id5_enable_once();
            if(!valid) arm_fault=0x81018U;
            (void)xTaskResumeAll();
            initialized=1;
            if(!valid) {arm_finish(arm_fault,0);return 0;}
            id6_relative_begin(&lift_ref,lift.pos,HAL_GetTick());
            return voltage;
        }
        status=id6_relative_step(&lift_ref,lift.pos,lift.rpm,lift.pos_tick,lift.vel_tick);
        if(status<0) {arm_finish(0x81016,0);return 0;}
        if(status>0) {
            phase(A_HOME_RACK,now);
            rack_begin(now);
        }
        return voltage;
    }
    if(slot_active() && !slot_reach_ready(now,&gm)) {
        /* Hold the current GM target and do not advance the arm or resend ID5. */
        return ast==A_IDLE?0:gimbal_update(gm.rotor_angle,gm.rotor_speed);
    }
    if(ast==A_HOME_RACK || ast==A_PREP_RAW || ast==A_RESTORE_RAW ||
       (aq.action==PICK_RAW && (ast==A_ALIGN || ast==A_RACK_RETURN))) {
        int result;
        uint32_t drops=g_chassis_can_tx_drop_count;
        if(ast==A_PREP_RAW && rack.pending) {
            if(HAL_GetTick()-rack.prep_at>=R_TX_GAP_MS) {
                rack.pending=0;
                if(!rack_position(rack.zero-RACK_OBSERVE_DEG)) return 0;
                rack_snapshot(0);
            }
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        }
        vTaskSuspendAll();
        result=rack.state==R_PARK?1:rack_step(now,&gm);
        (void)xTaskResumeAll();
        if(drops!=g_chassis_can_tx_drop_count) result=-0x81035;
        if((result==-0x81039 || result==-0x81025) && rack.state==R_TRACK &&
           aq.action==PICK_RAW && !rack.calibrated && raw_retry((uint32_t)-result,now,&gm))
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        if(!result && (ast==A_HOME_RACK || rack.state==R_MOVE)) rack_snapshot(0);
        if(result<0) {arm_finish((uint32_t)-result,0);return 0;}
        if(result>0) {
            if(ast==A_HOME_RACK) {home_view.stage=0;arm_finish(0,0);}
            else if(ast==A_PREP_RAW) {
                if(settled(lift_reached(now),now) && gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed))
                    arm_finish(0,1);
            } else if(ast==A_RACK_RETURN || ast==A_RESTORE_RAW) arm_finish(0,1);
            else {
                need_align=0;align_finished=align_released=1;
                /* Issue ID5 once on the qualifying frame, retaining the yaw target. */
                phase(A_LOWER,now);entered=1;
                move_lift(ap->contact_lift_deg,now);
            }
        }
        return gimbal_update(gm.rotor_angle,gm.rotor_speed);
    }
    if(ast==A_ALIGN) {
        /* 81023 belongs exclusively to GM hold preparation status 3. */
        if(!align_finished && now-phase_started>=cfg()->raw_wait_ms) {
            recovery.align_request=0x81025U;
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        }
        if(!align_finished) {
            uint8_t status=visual_y_chassis_hold(&voltage);
            if(status==3U) {
                visual_y_align_release();gimbal_goto_angle(COMP_WORK_DEG);
                recovery.align_request=0x81023U;return 0;
            }
            if(status>=2U) {arm_finish(0x81020U+status,0);return 0;}
            return voltage;
        }
        /* STOP consumed/release on the actuator owner before any next angle. */
        if(align_released) return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        visual_y_align_release();
        gimbal_goto_angle(COMP_WORK_DEG);
        need_align=0;
        if(align_finished==1U) {
            align_released=1;
            if(aq.action==ALIGN_SLOT) arm_finish(0,1);
            else phase(A_LOWER,now);
        } else {phase(A_ALIGN,now);need_align=1;align_released=2;}
        return gimbal_update(gm.rotor_angle,gm.rotor_speed);
    }
    if(!was_entered) {
        entered=1;
        switch(ast) {
        case A_CLEAR:move_lift(cfg()->clearance_lift_deg,now);break;
        case A_ROTATE:
            if(car_action()) {
                if(car_path.via_zero) gimbal_goto_via_zero(car_path.slot_deg,1U);
                else gimbal_goto_angle(car_path.slot_deg);
            } else if(aq.action==ARM_HOME) {
                float deg=(float)gm.rotor_angle*360.0f/8192.0f;
                if(deg<=competition_car_path(2U).slot_deg+CPI_COMP_GM_ARRIVAL_DEG)
                    gimbal_goto_via_zero(COMP_WORK_DEG,0U);
                else gimbal_goto_angle(COMP_WORK_DEG);
            }
            break;
        case A_BACK_WORK: {
            float yaw=restore_raw()?rack.yaw:COMP_WORK_DEG;
            if(car_path.via_zero) gimbal_goto_via_zero(yaw,0U);
            else gimbal_goto_angle(yaw);
            break;
        }
        case A_LOWER:move_lift(ap->contact_lift_deg,now);break;
        case A_GRIP:SG90_SetAngle(picking()?cfg()->grip_close_deg:cfg()->grip_open_deg);phase_started=now;break;
        case A_RAISE:move_lift(ap->carry_lift_deg,now);break;
        case A_STOWED:SG90_SetAngle(cfg()->grip_open_deg);phase_started=now;break;
        default:break;
        }
        voltage=ast==A_IDLE?0:gimbal_update(gm.rotor_angle,gm.rotor_speed);
        if(aq.action==ARM_HOME) home_cmd=voltage;
        return voltage;
    }
    voltage=gimbal_update(gm.rotor_angle,gm.rotor_speed);
    if(aq.action==ARM_HOME) home_cmd=voltage;
    if(ast==A_CLEAR && settled(lift_reached(now),now))
        phase(A_ROTATE,now);
    else if(ast==A_BACK_WORK && settled(gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed),now)) {
        if(restore_raw()) {
            /* Rotate at the observation extension before restoring the saved reach. */
            phase(A_RESTORE_RAW,now);
            if(!rack_position(rack.locked)) return 0;
            rack_snapshot(0);
        } else arm_finish(0,1);
    }
    else if(ast==A_ROTATE && (aq.action==PICK_RAW ?
            gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed) :
            settled(gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed),now))) {
        if(aq.action==ARM_HOME) {
            /* Carry the completed 210 degree settling interval into ZERO. */
            phase(A_HOME_ZERO,now);
            settling=1;
        }
        else if(aq.action==ARM_VIEW) arm_finish(0,1);
        else if(aq.action==PICK_C || aq.action==ALIGN_SLOT) {
            phase(A_ALIGN,now);need_align=1;
        } else phase(A_LOWER,now);
    } else if(ast==A_LOWER && settled(lift_reached(now),now)) {
        phase((homing()||aq.action==ARM_SCAN)?A_STOWED:A_GRIP,now);
        /* Raw vision ended at A_ALIGN. Close once on settled ID5 feedback,
         * just like the standalone lift test, even if the claw hides the block. */
        if(aq.action==PICK_RAW) {
            entered=1;
            SG90_SetAngle(cfg()->grip_close_deg);
            phase_started=HAL_GetTick();
        }
    }
    else if(ast==A_GRIP && now-phase_started>=cfg()->grip_settle_ms) {
        if(aq.action==PICK_RAW) {
            int32_t wait=(int32_t)cfg()->grip_settle_ms;
            if((int32_t)(lift.pos_tick-phase_started)<wait || (int32_t)(lift.vel_tick-phase_started)<wait) return voltage;
            if(!axis_at_goal(lift.pos-target_axis,&lift,phase_started)) {
                /* At contact wait for settling only. Never push deeper. */
                if(fabsf(lift.pos-target_axis)<=10.f && arm_retry(0x81013U,now,500U)) return voltage;
                arm_finish(0x81013,0);return 0;
            }
            if(recovery.arm.code==0x81013U) retry_done(&recovery.arm,now);
        }
        phase(A_RAISE,now);
    }
    else if(ast==A_RAISE && settled(lift_reached(now),now)) {
        if(aq.action==PICK_RAW) {
            phase(A_RACK_RETURN,now);
            if(!rack_position(rack.zero-RACK_OBSERVE_DEG)) return 0;
            rack_snapshot(0);
        } else if(car_action()) phase(A_BACK_WORK,now);
        else arm_finish(0,1);
    }
    else if(ast==A_STOWED && now-phase_started>=cfg()->grip_settle_ms) {
        arm_finish(0,0);
    }
    return voltage;
}
static void station_offset_line(char row[22]) {
    snprintf(row,22,"OPS:%ldmm RET:%lu",lroundf(c_guard.offset*1000.f),(unsigned long)c_guard.returns);
}
uint8_t competition_format_oled(char rows[8][22]) {
    rack_diag_t diag;
    if(g_mission.state==M_FAILED && g_mission.error==ME_LINK && comm_oled(rows,g_mission.raw_error)) return 1;
    if(g_mission.state==M_RUNNING && recovery_oled(rows,HAL_GetTick())) {
        if(!recovery.arm.code && recovery.nav.last==0x74008U && c_guard.returns &&
           (c_guard.returning || (!recovery.nav.code && c_guard.xy_resume))) {
            snprintf(rows[2],22,"XY RETURN #%lu",(unsigned long)c_guard.returns);
            snprintf(rows[3],22,"TRIP:%ld/%ldmm",lroundf(window_fault.offset*1000.f),lroundf(STATION_XY_RETURN_M*1000.f));
            snprintf(rows[4],22,"%s",!c_guard.returning?(c_guard.tracking?"REALIGN":"REACQUIRE"):
                     recovery.moving?"RETURN TO STATION":!recovery.safe?"WAIT SAFE HEIGHT":"WAIT STOP ACK");
            if(c_guard.returning) snprintf(rows[5],22,"TO GO:%ldmm",lroundf(c_guard.offset*1000.f));
            else station_offset_line(rows[5]);
        }
        return 1;
    }
    if(g_mission.state==M_RUNNING && g_mission.request.action==PICK_C && c_guard.tracking) {
        memset(rows,0,8U*22U);snprintf(rows[0],22,"C PICK XY");station_offset_line(rows[1]);return 1;
    }
    if(g_mission.state==M_RUNNING && stack_watch.active) {
        stack_watch_t t;
        taskENTER_CRITICAL();t=stack_watch;taskEXIT_CRITICAL();
        memset(rows,0,8U*22U);
        snprintf(rows[0],22,"T STACK B2 SLOT:%u",t.slot+1U);
        snprintf(rows[1],22,"WANT:%u SEEN:%u",t.color,t.seen);
        if(t.valid) snprintf(rows[2],22,"DX:%d DY:%d",t.dx,t.dy);
        else snprintf(rows[2],22,"DX:-- DY:--");
        snprintf(rows[3],22,"%s",t.gap && !t.memory?"EMPTY HOLD":t.step?t.step:"WAIT BLOCK");
        snprintf(rows[4],22,"WAIT:%lu/3000ms",(unsigned long)t.elapsed);
        snprintf(rows[5],22,"MEM X:%ld Y:%ld",lroundf(t.x*1000.f),lroundf(t.y*1000.f));
        if(c_guard.tracking && g_mission.request.action==ALIGN_SLOT) station_offset_line(rows[6]);
        else snprintf(rows[6],22,"SEARCH:%u ARM:%u",t.leg,(unsigned)arm_last_stage);
        snprintf(rows[7],22,"MODE:%s",t.memory?"OPS MEMORY":"VISION");
        return 1;
    }
    taskENTER_CRITICAL();diag=rack_diag;taskEXIT_CRITICAL();
    if(g_mission.state==M_RUNNING && slot_active() && rack.active && !arm_fault) {
        axis_feedback_t a;
        float reach;
        unsigned flags;
        const char *mode;
        taskENTER_CRITICAL();
        a=feedback[1];reach=rack.zero-a.pos;flags=rack_last_flags&255U;
        mode=rack_stall.pending?"ST PENDING":rack.state==R_MOVE?"CORRECT":
            (ast==A_LOWER && !entered)?"CHECK":"HOLD";
        diag.stall_ms=rack_stall.span;
        taskEXIT_CRITICAL();
        snprintf(rows[0],22,"ID6 SLOT %s",mode);
        snprintf(rows[1],22,"%s %d DEG ARM:%u",aq.action==TAKE?"TAKE":"STOW",
                 (int)lroundf(car_path.slot_deg),(unsigned)ast);
        snprintf(rows[2],22,"EXT x0.1 DEG");
        snprintf(rows[3],22,"GOAL:%ld POS:%ld",lroundf(RACK_OBSERVE_DEG*10.f),lroundf(reach*10.f));
        snprintf(rows[4],22,"D:%+ld RPMx10:%+ld",lroundf((reach-RACK_OBSERVE_DEG)*10.f),lroundf(a.rpm*10.f));
        snprintf(rows[5],22,"3A:%02X EN:%u ST:%u P:%u",flags,flags&1U,(flags>>2)&1U,(flags>>3)&1U);
        snprintf(rows[6],22,"ST:%lums ACK:%02X",(unsigned long)diag.stall_ms,(unsigned)(rack_fd_reply&255U));
        snprintf(rows[7],22,"DOWN:1 DEG / 2 RPM");
        return 1;
    }
    if((diag.code && g_mission.state==M_FAILED && g_mission.raw_error==diag.code) ||
       (diag.state && !diag.code && g_mission.state==M_RUNNING &&
        (ast==A_HOME_RACK || (diag.state==R_MOVE && rack.state==R_MOVE)))) {
        rack_display(rows,&diag);return 1;
    }
    /* Keep existing ring/XY pages, except while a stall warning is live. */
    if(g_mission.state==M_RUNNING && rack_station_park() && rack.active &&
       (rack_stall.pending || (g_mission.request.kind==MC_ARM &&
        (g_mission.request.action==TAKE || g_mission.request.action==STOW ||
         g_mission.request.action==PLACE_C || g_mission.request.action==PLACE_T ||
         g_mission.request.action==STACK_T)))) {
        axis_feedback_t a;
        taskENTER_CRITICAL();
        a=feedback[1];diag.flags=rack_last_flags;diag.stall_ms=rack_stall.span;
        diag.status_age=HAL_GetTick()-rack_status_at;
        taskEXIT_CRITICAL();
        diag.code=0;diag.filtered=1;
        diag.pos10=(int)roundf(a.pos*10.f);diag.rpm10=(int)roundf(a.rpm*10.f);
        diag.err10=(int)roundf((a.pos-rack.goal)*10.f);
        rack_park_display(rows,&diag);return 1;
    }
    uint8_t failed_view=(g_mission.state==M_FAILED && g_mission.raw_error>=VIEW_X &&
                         g_mission.raw_error<=VIEW_ARM);
    if(failed_view || (g_mission.state==M_RUNNING && g_mission.awaiting &&
       (g_mission.request.phase==P_C_PLACE || g_mission.request.phase==P_T_PLACE) &&
       (g_mission.request.action==ARM_VIEW ||
        (g_mission.request.action==OBS_SLOT && !numbered_ring(&g_mission.request))))) {
        view_diag_t d;
        taskENTER_CRITICAL();d=view_diag;taskEXIT_CRITICAL();
        snprintf(rows[0],22,"%c VIEW %u %s",g_mission.request.phase==P_T_PLACE?'T':'C',
                 g_mission.request.slot+1U,d.why?d.why:"OPS");
        snprintf(rows[1],22,"X:%ld Y:%ld mm",lroundf(d.x*1000.f),lroundf(d.y*1000.f));
        snprintf(rows[2],22,"DX:%+ld /%ld mm",lroundf(d.dx*1000.f),lroundf(d.lx*1000.f));
        snprintf(rows[3],22,"DY:%+ld /%ld mm",lroundf(d.dy*1000.f),lroundf(d.ly*1000.f));
        snprintf(rows[4],22,"YAW:%ld D:%+ld",lroundf(d.yaw*10.f),lroundf(d.da*10.f));
        snprintf(rows[5],22,"LIMIT:%ld x0.1 DEG",lroundf(d.la*10.f));
        snprintf(rows[6],22,"B:%u ITEM:%u ARM:%u",g_mission.batch+1U,g_mission.item+1U,(unsigned)arm_last_stage);
        snprintf(rows[7],22,"ERR:%u RAW:%08lX",(unsigned)g_mission.error,(unsigned long)g_mission.raw_error);
        return 1;
    }
    uint8_t failed_ring=(uint8_t)(g_mission.state==M_FAILED && numbered_ring(&g_mission.request) &&
        ((g_mission.raw_error>=0x75003U && g_mission.raw_error<=0x75008U) ||
         g_mission.raw_error==0x81023U || g_mission.raw_error==0x81025U));
    if(g_mission.state==M_FAILED && (g_mission.raw_error==0x74007U || g_mission.raw_error==0x74008U)) {
        snprintf(rows[0],22,"OPS:%s",window_fault.reason?window_fault.reason:"ACTION");
        snprintf(rows[1],22,"ERR:7 RAW:%08lX",(unsigned long)g_mission.raw_error);
        snprintf(rows[2],22,"X:%ld Y:%ld mm",lroundf(window_fault.x*1000.f),lroundf(window_fault.y*1000.f));
        snprintf(rows[3],22,"DX:%+ld DY:%+ld mm",lroundf(window_fault.dx*1000.f),lroundf(window_fault.dy*1000.f));
        snprintf(rows[4],22,"YAW:%ld ERR:%+ld",lroundf(window_fault.yaw*10.f),lroundf(window_fault.heading_error*10.f));
        snprintf(rows[5],22,"ANGLE UNIT:0.1 DEG");
        snprintf(rows[6],22,"OFFSET:%ld mm",lroundf(window_fault.offset*1000.f));
        snprintf(rows[7],22,"B:%u ITEM:%u ARM:%u",g_mission.batch+1U,g_mission.item+1U,(unsigned)arm_last_stage);
        return 1;
    }
    if(failed_ring || (g_mission.state==M_RUNNING && g_mission.awaiting &&
       numbered_ring(&g_mission.request) &&
       (g_mission.request.action==OBS_SLOT || g_mission.request.action==ALIGN_SLOT))) {
        pi_c_ring_debug_t v;
        c_search_t s;
        taskENTER_CRITICAL();s=c_search;taskEXIT_CRITICAL();
        pi_link_get_c_ring_debug(&v);
        if(v.slot!=g_mission.request.slot) memset(&v,0,sizeof(v));
        snprintf(rows[0],22,"%c RING  WANT:%u",g_mission.request.phase==P_T_PLACE?'T':'C',g_mission.request.slot+1U);
        snprintf(rows[1],22,"SEEN:%u ID:%u LOCK:%c",v.count,v.single_id,v.locked?'Y':'N');
        if(v.has_point) snprintf(rows[2],22,"DX:%+d DY:%+d",v.dx,v.dy);
        else snprintf(rows[2],22,"DX:-- DY:--");
        snprintf(rows[3],22,"WHY:%s",failed_ring && g_mission.raw_error==0x81023U?"GM HOLD TIMEOUT":
                 failed_ring && g_mission.raw_error==0x81025U?"ALIGN TIMEOUT":v.reason?v.reason:"WAIT FRAME");
        snprintf(rows[4],22,"SEARCH:%s R:%u/2",s.stopping?"BRAKE":s.direction>0?(g_mission.request.phase==P_T_PLACE?"-X":"+Y"):s.direction<0?(g_mission.request.phase==P_T_PLACE?"+X":"-Y"):"IDLE",
                 s.leg>4U?2U:1U);
        snprintf(rows[5],22,"%c:%+dmm XY:%s",g_mission.request.phase==P_T_PLACE?'X':'Y',g_mission.request.phase==P_T_PLACE?-s.offset_mm:s.offset_mm,failed_ring?"STOP":v.empty?"PAUSE":xy_started?"RUN":"WAIT");
        if(!failed_ring && g_mission.request.action==OBS_SLOT && (HAL_GetTick()/750U)%2U) {
            view_diag_t d;
            taskENTER_CRITICAL();d=view_diag;taskEXIT_CRITICAL();
            snprintf(rows[6],22,"mm%+ld,%+ld A%+ld/10",lroundf(d.dx*1000.f),lroundf(d.dy*1000.f),lroundf(d.da*10.f));
        } else if(v.empty) snprintf(rows[6],22,"GAP:%lu/%ums",(unsigned long)(HAL_GetTick()-v.empty_at),PI_C_RING_EMPTY_MS);
        else if(v.last_loss) snprintf(rows[6],22,"LAST:%s",v.last_loss);
        else if(v.tick) snprintf(rows[6],22,"AGE:%lums",(unsigned long)(HAL_GetTick()-v.tick));
        else snprintf(rows[6],22,"AGE:--");
        if(!failed_ring && c_guard.tracking && g_mission.request.action==ALIGN_SLOT) station_offset_line(rows[7]);
        else snprintf(rows[7],22,"ERR:%u RAW:%08lX",(unsigned)g_mission.error,(unsigned long)g_mission.raw_error);
        return 1;
    }
    if(g_mission.state==M_RUNNING && ast==A_ALIGN && g_mission.request.action==PICK_RAW) {
        static const char *const colors[]={"--","RED","YELLOW","BLUE","GREEN","BLACK","LIGHT BLUE"};
        raw_view_t v;
        taskENTER_CRITICAL();v=raw_view;taskEXIT_CRITICAL();
        if(v.stage && v.request==g_mission.request.id) {
            snprintf(rows[0],22,"RAW ALIGN  ARM:5");
            snprintf(rows[1],22,"WANT: %s",colors[v.want<=6?v.want:0]);
            snprintf(rows[2],22,"SEEN: %s",colors[v.seen<=6?v.seen:0]);
            if(v.seen) snprintf(rows[3],22,"DX:%d DY:%d",(int)v.dx,(int)v.dy);
            else snprintf(rows[3],22,"DX:-- DY:--");
            snprintf(rows[4],22,"MATCH:%s LAST:%s",v.match_ok?"YES":v.seen?"NO":"--",v.last?v.last:"--");
            snprintf(rows[5],22,"ARM: %s",v.stage);
            snprintf(rows[6],22,"M6:%d %.11s",raw_reach10,raw_stage?raw_stage:"--");
            snprintf(rows[7],22,"B:%u ITEM:%u ERR:0",g_mission.batch+1U,g_mission.item+1U);
            return 1;
        }
    }
    if(g_mission.state==M_FAILED && g_mission.raw_error==0x81018U) {
        snprintf(rows[0],22,"ID5 CAN TX FAILED");
        snprintf(rows[1],22,"ERR:8 RAW:00081018");
        snprintf(rows[2],22,"CMD:%02X ID:%03lX",(unsigned)g_id5_tx.last_failed_cmd,(unsigned long)g_id5_tx.last_failed_id);
        snprintf(rows[3],22,"ARM:%u",(unsigned)arm_last_stage);
        snprintf(rows[4],22,"ARB:%lu",(unsigned long)g_id5_tx.arbitration);
        snprintf(rows[5],22,"ERROR:%lu",(unsigned long)g_id5_tx.error);
        snprintf(rows[6],22,"TIMEOUT:%lu",(unsigned long)g_id5_tx.timeout);
        snprintf(rows[7],22,"UNKNOWN:%lu",(unsigned long)g_id5_tx.unknown);
        return 1;
    }
    if(g_mission.state==M_FAILED && g_mission.raw_error==0x81019U) {
        snprintf(rows[0],22,"ID5 REPLY ERROR");
        snprintf(rows[1],22,"ERR:8 RAW:00081019");
        snprintf(rows[2],22,"CMD:%02X STATUS:%02X",(unsigned)(id5_rejected>>8),(unsigned)(id5_rejected&255U));
        snprintf(rows[3],22,"ARM:%u",(unsigned)arm_last_stage);
        for(int i=4;i<7;i++) rows[i][0]=0;
        snprintf(rows[7],22,"FAULT LATCHED RESET");
        return 1;
    }
    if(g_mission.state==M_FAILED && g_mission.raw_error==0x81012U && arm_last_stage==A_CLEAR) {
        char en[4]="--",fd[4]="--";
        if(clear_diag.en<ID5_NO_REPLY) snprintf(en,sizeof(en),"%02X",(unsigned)clear_diag.en);
        if(clear_diag.fd<ID5_NO_REPLY) snprintf(fd,sizeof(fd),"%02X",(unsigned)clear_diag.fd);
        snprintf(rows[0],22,"ID5 ARM:2 REQ:%lu",(unsigned long)g_mission.request.id);
        snprintf(rows[1],22,"ERR:8 RAW:00081012");
        snprintf(rows[2],22,"F3:%s FD:%s CALL:%u",en,fd,(unsigned)clear_diag.issued);
        snprintf(rows[3],22,"TXDROP:%lu RX:%lu",(unsigned long)clear_diag.drops,(unsigned long)clear_diag.frames);
        snprintf(rows[4],22,"GOAL x10:%ld",lroundf(clear_diag.goal*10.0f));
        snprintf(rows[5],22,"POS  x10:%ld",lroundf(clear_diag.position*10.0f));
        snprintf(rows[6],22,"PEAK x10:%ld",lroundf(clear_diag.peak*10.0f));
        snprintf(rows[7],22,"RPM x10:%d LOCK",clear_diag.rpm10);
        return 1;
    }
    if(home_view.stage && (g_mission.state==M_RUNNING ||
       (g_mission.state==M_FAILED && g_mission.raw_error==0x81012U))) {
        home_view_t v;
        const char *stage;
        taskENTER_CRITICAL();v=home_view;taskEXIT_CRITICAL();
        stage=v.stage==A_HOME_OPEN?"OPEN":v.stage==A_HOME_ZERO?"ID5 ZERO":"GM TO 210";
        snprintf(rows[0],22,"HOME %s",stage);
        if(g_mission.state==M_FAILED) snprintf(rows[1],22,"ERR:8 RAW:00081012");
        else snprintf(rows[1],22,"INIT - DRIVE OFF");
        snprintf(rows[2],22,"STEP:%u %lums",(unsigned)v.stage,(unsigned long)v.elapsed);
        if(v.stage==A_ROTATE) {
            gm_tx_stats_t tx;
            uint32_t drops;
            taskENTER_CRITICAL();
            tx=g_gm_tx;drops=tx.unknown+g_6020_tx_drop_count;
            taskEXIT_CRITICAL();
            snprintf(rows[3],22,"T%u A%u E%u D%u",
                     (unsigned)(tx.ok>9999?9999:tx.ok),(unsigned)(tx.arbitration>9999?9999:tx.arbitration),
                     (unsigned)(tx.error>999?999:tx.error),(unsigned)(drops>999?999:drops));
        } else snprintf(rows[3],22,"ID5 RPMx10:%d",v.lift_rpm10);
        snprintf(rows[4],22,"ZERO:%u GM RPM:%d",(unsigned)v.zero,(int)v.rpm);
        if(v.stage==A_HOME_OPEN) {
            snprintf(rows[5],22,"GM %u.%u -> --",v.angle10/10U,v.angle10%10U);
        } else {
            unsigned target10=(unsigned)(COMP_WORK_DEG*10.0f+0.5f);
            snprintf(rows[5],22,"GM %u.%u -> %u.%u",v.angle10/10U,v.angle10%10U,target10/10U,target10%10U);
        }
        snprintf(rows[6],22,"CMD:%d MAX:%u",(int)v.cmd,(unsigned)v.peak);
        snprintf(rows[7],22,"%s",g_mission.state==M_FAILED?"FAULT LATCHED RESET":"WAIT HOME");
        return 1;
    }
    if(g_mission.state==M_FAILED && g_mission.raw_error==0x7400EU) {
        static const char *const edge[]={"X-","X+","Y-","Y+"};
        snprintf(rows[0],22,"S2 ROAD LIMIT");
        snprintf(rows[1],22,"ERR:7 RAW:0007400E");
        snprintf(rows[2],22,"X %ld mm",(long)road_failure.x_mm);
        snprintf(rows[3],22,"Y %ld mm",(long)road_failure.y_mm);
        snprintf(rows[4],22,"YAW %ld x0.1deg",(long)road_failure.yaw_tenths);
        snprintf(rows[5],22,"R%u %s OVER %ldmm",road_failure.rect+1U,edge[road_failure.side],(long)road_failure.over_mm);
        snprintf(rows[6],22,"REQ:%lu B%u I%u P%u",(unsigned long)g_mission.request.id,
                 g_mission.batch+1U,g_mission.item+1U,(unsigned)g_mission.phase);
        snprintf(rows[7],22,"PICK:%u DROP:%u",g_mission.picks,g_mission.places);
        return 1;
    }
    if(g_mission.state==M_WAIT_READY) {
        static const char *const labels[]={"CHASSIS","OPS9","PI UART","ID5 POS","ID5 RPM","GM6020","ARM"};
        startup_view_t v;
        uint8_t i;
        taskENTER_CRITICAL();v=startup_view;taskEXIT_CRITICAL();
        snprintf(rows[0],22,"S2 CHECK %ums F%u/2",(unsigned)v.stable_ms,(unsigned)v.frames);
        for(i=0;i<7;i++) {
            unsigned bit=1U<<i;
            const char *status=(v.ok&bit)?"OK":(v.seen&bit)?"LOST":"WAIT";
            uint32_t age=i==3U?v.pos_age:i==4U?v.vel_age:UINT32_MAX;
            if(age==UINT32_MAX) snprintf(rows[i+1],22,"%-8s %s",labels[i],status);
            else snprintf(rows[i+1],22,"%-8s %s %lums",labels[i],status,
                          (unsigned long)(age>99999U?99999U:age));
        }
        return 1;
    }
    snprintf(rows[0],22,"%s",g_mission.code[0]?g_mission.code:"S2 WAIT TASK CODE");
    snprintf(rows[1],22,"STATE:%u PHASE:%u",(unsigned)g_mission.state,(unsigned)g_mission.phase);
    snprintf(rows[2],22,"B:%u ITEM:%u ARM:%u",g_mission.batch+1U,g_mission.item+1U,(unsigned)(g_mission.state==M_FAILED?arm_last_stage:ast));
    snprintf(rows[3],22,"ACT PICK:%u PUT:%u",g_mission.picks,g_mission.places);
    snprintf(rows[4],22,"ERR:%u RAW:%08lX",(unsigned)g_mission.error,(unsigned long)g_mission.raw_error);
    snprintf(rows[5],22,"REQ:%lu LOG:%u",(unsigned long)g_mission.request.id,g_mission.log_count);
    snprintf(rows[6],22,"%s",g_mission.state==M_FAILED?"FAULT LATCHED RESET":g_mission.state==M_COMPLETE?"S2 ROUTE DONE LOCKED":"UNVERIFIED TEACH S2");
    snprintf(rows[7],22,"%s","CARGO UNVERIFIED");
    return 0;
}
