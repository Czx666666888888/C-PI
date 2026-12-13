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
 * No blind timed completion for SG90: camera evidence is mandatory. */
typedef struct {
    float pos, rpm;
    uint32_t pos_tick,vel_tick,frames,epoch,errors;
    uint8_t pos_seen,vel_seen;
#if CPI_AXIS_POSITION_TEST
    uint8_t pos_payload[5],vel_payload[3];
#endif
} axis_feedback_t;
static volatile axis_feedback_t feedback[2]; /* motor5 lift, motor6 reach */
static volatile mission_request_t arm_box;
static volatile mission_result_t arm_result;
static volatile uint32_t task04_tick,task06_tick;
static volatile uint32_t arm_fault;
static volatile uint32_t arm_received_id;
static volatile uint8_t arm_cancel,need_align,align_finished,align_released,arm_ready;
volatile uint32_t g_competition_stop;
volatile competition_fault_t g_competition_fault;
static volatile uint8_t arm_last_stage;
static uint8_t dispatched,qr_step,qr_locked,qr_task_sent,xy_started;
static uint32_t nav_id,stable_at,stable_frames,qr_at,xy_wait_at,source_stable_at;
static uint32_t xy_id,expected_generation;
static uint8_t expected_pi_task,pi_bound;
static uint16_t stable_seq;
static int16_t stable_dx,stable_dy;
static uint8_t stable,source_stable,selector_set;
static float start_x,start_y,start_yaw;
static char locked_code[16];
static uint32_t pi_errors,ops_errors,can_errors;
static uint16_t gm_errors;

static const competition_config_t *cfg(void) {return &g_competition_config;}
static uint8_t fresh_axis(axis_feedback_t *a,uint8_t index,uint32_t now) {
    taskENTER_CRITICAL();*a=feedback[index];taskEXIT_CRITICAL();
    return (uint8_t)(a->pos_seen && a->vel_seen && now-a->pos_tick<100U && now-a->vel_tick<100U);
}
void competition_can_feedback(CAN_HandleTypeDef *can,const CAN_RxHeaderTypeDef *h,const uint8_t d[8]) {
#if CPI_COMPETITION_ENABLE || CPI_AXIS_POSITION_TEST
    uint8_t index;uint32_t mag,now=HAL_GetTick();volatile axis_feedback_t *a;
    if(can->Instance!=CAN1 || h->IDE!=CAN_ID_EXT || h->RTR!=CAN_RTR_DATA ||
       (h->ExtId!=0x500U && h->ExtId!=0x600U)) return;
    index=(uint8_t)((h->ExtId>>8)-5U);a=&feedback[index];
#if CPI_AXIS_POSITION_TEST
    if(h->DLC==3U && d[0]==0xFDU && d[2]==0x6BU) {
        if(d[1]!=0x02U && d[1]!=0x9FU) a->errors++;
        return; /* Receipt alone never completes motion. */
    }
#endif
    if(h->DLC==3U && (d[0]==0xF3U || d[0]==0xF6U || d[0]==0xFEU) && d[2]==0x6BU) {
        if(d[1]!=2U) a->errors++;return;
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
    X_V2_Traj_Pos_Control(AXIS_ADDR,delta<0?1U:0U,AXIS_ACC,AXIS_ACC,
                          AXIS_RPM,fabsf(delta),2U,false);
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
    if(!(fabsf(g_axis_test.target_deg)>0.0f && fabsf(g_axis_test.target_deg)<ID5_UNSET &&
         AXIS_RPM>0.0f && AXIS_RPM<=1000.0f && AXIS_ACC>0U && AXIS_ACC<=800U && AXIS_MOVE_MS>0U)) {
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
        X_V2_En_Control(AXIS_ADDR,true,false);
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
        if(fabsf(rel-goal)<=2.0f && fabsf(f.rpm)<=2.0f &&
           (int32_t)(f.pos_tick-axis_at)>0 && (int32_t)(f.vel_tick-axis_at)>0) {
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
static void fault(mission_error_t e,uint32_t raw,uint32_t now) {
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
static uint32_t move_field(float x,float y,float yaw) {
    float ox,oy;competition_field_to_ops(x,y,&ox,&oy);
    return ops_nav_move_to(ox,oy,yaw);
}
static uint32_t move_field_slow(float x,float y,float yaw) {
    float ox,oy;competition_field_to_ops(x,y,&ox,&oy);
    return ops_nav_move_to_limited(ox,oy,yaw,cfg()->work_speed_mps,30000U);
}
static uint8_t nav_done(uint32_t now) {
    if(g_ops_goal.request_id!=nav_id) {fault(ME_REQUEST,0x71001,now);return 0;}
    if(g_ops_nav.ack_id!=nav_id) return 0;
    g_mission.child_received=1;
    if(g_ops_nav.state==OPS_NAV_RUNNING || g_ops_nav.state==OPS_NAV_ARMING) return 0;
    if(g_ops_nav.state!=OPS_NAV_REACHED) {fault(ME_NAV,g_ops_nav.state,now);return 0;}
    return 1;
}
static void field_pose(float *x,float *y) {
    float a=cfg()->field_yaw_deg*.0174532925199433f,dx=g_ops_pose.x_m-cfg()->origin_x,dy=g_ops_pose.y_m-cfg()->origin_y;
    *x=cosf(a)*dx-sinf(a)*dy;*y=sinf(a)*dx+cosf(a)*dy;
}
static uint8_t whole_vehicle_home(void) {
    float x,y,a=(g_ops_pose.yaw_deg-cfg()->field_yaw_deg)*.0174532925199433f,co=cosf(a),si=sinf(a);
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
    float x,y,a=(g_ops_pose.yaw_deg-cfg()->field_yaw_deg)*.0174532925199433f,co=cosf(a),si=sinf(a);
    float xmin=1000,xmax=-1000,ymin=1000,ymax=-1000;uint8_t i;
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
        if(xmin>=r.xmin+.002f && xmax<=r.xmax-.002f && ymin>=r.ymin+.002f && ymax<=r.ymax-.002f) return 1;
    }
    return 0; /* conservative: the whole bounding box must fit one taught rectangle */
}
static uint8_t action_window(const mission_request_t *q) {
    competition_point_t p;float x,y;uint8_t point;
    if(q->action==ARM_HOME || q->action==ARM_STOW) return 1;
    point=q->phase==P_SCAN?CP_Q:q->phase==P_RAW?CP_R:q->phase==P_T_PLACE?(uint8_t)(CP_T1+(q->action==TAKE?
      (q->batch?g_mission.store_slot_by_color[q->color]-1U:g_mission.cslots[0][q->item]):q->slot)):
      (uint8_t)(CP_C1+g_mission.cslots[q->batch][q->item]);
    if(point>=CP_COUNT) return 0;
    p=cfg()->points[point];field_pose(&x,&y);
    return (uint8_t)(fabsf(x-p.x)<=.02f && fabsf(y-p.y)<=(q->phase==P_RAW?.025f:.02f));
}
void competition_init(uint32_t now) {
    mission_init(&g_mission,now);task04_tick=now;dispatched=0;stable=0;
    arm_cancel=0;g_competition_stop=0;qr_task_sent=expected_pi_task=pi_bound=0;
    if(competition_config_error()) fault(ME_CONFIG,competition_config_error(),now);
}
static void scan_poll(uint32_t now) {
    pi_qr_result_t qr;
    if(!qr_task_sent) {
        if(!request_pi(PI_TASK_QR)) {fault(ME_REQUEST,0x72001,now);return;}
        qr_task_sent=1;qr_at=now;qr_step=0;qr_locked=0;return;
    }
    if(task_fault()) {fault(ME_LINK,0x72002,now);return;}
    if(!task_active(PI_TASK_QR)) return;
    g_mission.child_received=1;
    if(!qr_locked) {
        pi_link_get_qr(&qr);
        if(qr.valid && qr.length==15U && now-qr.last_rx_tick+qr.age_ms<=400U &&
           (int32_t)(qr.last_rx_tick-qr.age_ms-qr_at)>0 && mission_parse_code(&g_mission,qr.text,qr.length)) {
            memcpy(locked_code,qr.text,15);locked_code[15]=0;qr_locked=1;
            /* Finish this same leg before going back to Q. No queued overwrite. */
        }
    }
    if(nav_id) {if(!nav_done(now)) return;nav_id=0;qr_at=now;}
    if(qr_locked) {
        float x,y;field_pose(&x,&y);
        if(fabsf(x-cfg()->points[CP_Q].x)>.005f || fabsf(y-cfg()->points[CP_Q].y)>.005f) {
            nav_id=move_field_slow(cfg()->points[CP_Q].x,cfg()->points[CP_Q].y,cfg()->chassis_yaw_deg);
            if(!nav_id) fault(ME_REQUEST,0x72003,now);return;
        }
        accepted(now,0,1,1);return;
    }
    if(now-qr_at>=1500U) {
        float x;
        if(qr_step>=3U) {fault(ME_TARGET,0x72004,now);return;}
        x=qr_step==0U?-.95f:qr_step==1U?-1.15f:cfg()->points[CP_Q].x;
        qr_step++;nav_id=move_field_slow(x,cfg()->points[CP_Q].y,cfg()->chassis_yaw_deg);
        if(!nav_id) fault(ME_REQUEST,0x72005,now);
    }
}
static uint8_t ring_action(uint8_t action) {
    return (uint8_t)(action==PLACE_C || action==PLACE_T);
}
static void reset_selector(const mission_request_t *q) {
    pi_selection_t s=q->action==PICK_RAW?cfg()->raw_window:cfg()->regrasp_window;
    competition_roi_t h=cfg()->poses[AP_STACK].post_hand;
    pi_selection_t hand={1,0,0,0,0,0,0};
    hand.min_dx=h.xmin;hand.max_dx=h.xmax;hand.min_dy=h.ymin;hand.max_dy=h.ymax;
    if(ring_action(q->action) || (q->action==OBS_SLOT && !(q->phase==P_T_PLACE && q->batch))) {
        const mission_stock_t *row=q->phase==P_C_PLACE?g_mission.c:g_mission.bottom;
        uint8_t i,empty_mask=0;
        for(i=0;i<3;i++) if(row[i].known && !row[i].color) empty_mask|=(uint8_t)(1U<<i);
        pi_link_select_ring(&s,q->slot,empty_mask);
    } else {
        s.color=q->color;
        pi_link_select_station(&s,q->action==STACK_T?&hand:NULL);
    }
    selector_set=1;source_stable=0;xy_wait_at=HAL_GetTick();
}
/* Task04 only. Compare observations only with the same folded camera pose.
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
static uint8_t in_aperture(pi_ring_t p) {
    const pi_selection_t *s=&cfg()->regrasp_window;
    return (uint8_t)(p.dx>=s->min_dx && p.dx<=s->max_dx && p.dy>=s->min_dy && p.dy<=s->max_dy);
}
static uint8_t collect_row(const mission_request_t *q,const pi_localization_t *l,row_view_t *v) {
    uint8_t i,j;
    if(base_view(q)) {
        /* The second N visit has occupied bases, possibly no visible ink. */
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
            if((v->mask&(1U<<i)) && (v->mask&(1U<<j)) && v->point[i].dx<=v->point[j].dx) return 0;
        if(v->mask==7 && !pi_link_order_row(v->point)) return 0;
        return v->mask!=0;
    }
    if(l->ring_count==3) {
        memcpy(v->point,l->rings,sizeof(v->point));
        if(!pi_link_order_row(v->point)) return 0;
        v->mask=7;return 1;
    }
    /* At W/N partial visibility can anchor slot 2 only if its taught
     * aperture is unique. Do not manufacture unseen side positions. */
    if(!l->ring_count || l->ring_count>2) return 0;
    for(i=0;i<l->ring_count;i++) if(in_aperture(l->rings[i])) {
        if(v->mask) return 0;
        v->mask=2;v->point[1]=l->rings[i];
    }
    if(v->mask && l->ring_count==2) {
        for(i=0;i<2;i++) if(!in_aperture(l->rings[i])) {
            if(l->rings[i].dx==v->point[1].dx) return 0;
            j=l->rings[i].dx<v->point[1].dx?0U:2U;
            v->point[j]=l->rings[i];v->mask|=(uint8_t)(1U<<j);
        }
    }
    return v->mask!=0;
}
static uint8_t survey_consistent(const mission_request_t *q,const row_view_t *v) {
    uint8_t a=0,b=2,t=(uint8_t)(q->phase==P_T_PLACE);
    const competition_point_t *p=&cfg()->points[t?CP_T1:CP_C1];
    float span,pitch,dx,dy,k;
    if(!survey.mask || survey.mask>7U || survey.batch!=q->batch || survey.phase!=q->phase ||
       fabsf(remainderf(v->yaw-survey.yaw,360.0f))>cfg()->start_yaw_tolerance_deg) return 0;
    while(!(survey.mask&(1U<<a))) ++a;
    while(!(survey.mask&(1U<<b))) --b;
    /* One anchor cannot calibrate pixel scale. Use only a fresh station
     * lock from the taught aperture and inventory in that case. */
    if(a==b) return (uint8_t)(q->slot!=a ||
        (abs(v->point[a].dx-survey.point[a].dx)<=cfg()->regrasp_window.continuity_px &&
         abs(v->point[a].dy-survey.point[a].dy)<=cfg()->regrasp_window.continuity_px));
    span=t?p[a].x-p[b].x:p[b].y-p[a].y;
    if(span<=0) return 0;
    pitch=(float)(survey.point[b].dx-survey.point[a].dx)/(b-a);
    k=((t?p[a].x-p[q->slot].x:p[q->slot].y-p[a].y)-(v->axis-survey.axis))/span;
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
static void observe_poll(const mission_request_t *q,uint32_t now) {
    float x,y;
    row_view_t v;
    uint16_t seq;
    mission_result_t result;
    uint8_t task=base_view(q)?PI_TASK_BLOCK:PI_TASK_RING;
    field_pose(&x,&y);
    if(!g_mission.arm_stowed || !g_mission.hand.known || g_mission.hand.color ||
       fabsf(x-q->x)>.02f || fabsf(y-q->y)>.02f ||
       fabsf(remainderf(g_ops_pose.yaw_deg-q->yaw_deg,360.0f))>cfg()->start_yaw_tolerance_deg) {
        fault(ME_NAV,0x75001,now);return;
    }
    if(now-g_mission.submitted>=cfg()->action_timeout_ms) {
        fault(ME_TARGET,q->action==OBS_ROW?0x75002:0x75003,now);return;
    }
    if(task_fault()) {fault(ME_LINK,0x75004,now);return;}
    if(!pi_bound || !task_active(task)) return;
    g_mission.child_received=1;
    memset(&v,0,sizeof(v));v.batch=q->batch;v.phase=q->phase;
    v.axis=q->phase==P_T_PLACE?-x:y;v.yaw=g_ops_pose.yaw_deg;
    if(q->action==OBS_ROW) {
        static pi_localization_t l; /* Task04 only; keep full frame off the RTOS stack. */
        pi_link_get_localization(&l);
        if(!l.valid || l.age_ms>400U || now-l.last_rx_tick>400U-l.age_ms ||
           (int32_t)(l.last_rx_tick-l.age_ms-g_mission.submitted)<=0 ||
           !collect_row(q,&l,&v)) {sample.mask=0;return;}
        seq=l.seq;
    } else {
        pi_target_t target;pi_link_get_control_target(&target);
        if(!target.valid || target.task!=task || target.task_generation!=expected_generation ||
           target.color!=(base_view(q)?q->color:0) ||
           (int32_t)(target.last_rx_tick-target.age_ms-xy_wait_at)<=0) {
            sample.mask=0;
            if(now-xy_wait_at>1000U) selector_set=0;
            return;
        }
        v.mask=(uint8_t)(1U<<q->slot);v.point[q->slot].dx=target.dx;v.point[q->slot].dy=target.dy;
        if(!survey_consistent(q,&v)) {sample.mask=0;return;}
        seq=target.seq;
    }
    if(!stable_view(&v,seq,now)) return;
    if(q->action==OBS_ROW) {
        /* Give a complete triple priority over a fleeting partial view. */
        if(v.mask!=7 && now-g_mission.submitted<1000U) return;
        survey=v;
    }
    memset(&result,0,sizeof(result));result.id=q->id;
    result.received=result.done=result.mechanical=result.observed=1;
    mission_accept(&g_mission,&result,now);dispatched=0;
}
static void alignment_poll(uint32_t now) {
    pi_target_t target;const mission_request_t *q=&g_mission.request;
    if(!need_align || align_finished || !pi_bound) return;
    if(!selector_set) reset_selector(q);
    if(!xy_started) {
        pi_link_get_control_target(&target);
        if(!target.valid || target.task!=expected_pi_task || target.task_generation!=expected_generation ||
           target.color!=(ring_action(q->action)?0:q->color) ||
           (int32_t)(target.last_rx_tick-target.age_ms-xy_wait_at)<=0) {
            source_stable=0;
            /* No target in a new raw visit means WAIT, never skip that colour.
             * A failed lock can be retired and reacquired while still ungrasped. */
            if(now-xy_wait_at>1000U) reset_selector(q);
            return;
        }
        if(!source_stable) {source_stable=1;source_stable_at=now;stable_seq=target.seq;stable_dx=target.dx;stable_dy=target.dy;return;}
        if(abs((int)target.dx-stable_dx)>3 || abs((int)target.dy-stable_dy)>3) {
            source_stable=0;return;
        }
        if(now-source_stable_at<300U || target.seq==stable_seq) return; /* turntable dwell, not blind chase */
        xy_id=visual_xy_runtime_start(now);
        if(!xy_id) {fault(ME_REQUEST,0x73001,now);return;}
        xy_started=1;return;
    }
    /* A lock can also disappear during the XY pose-ready dwell. */
    if(g_visual_xy.state==VISUAL_XY_WAIT_LINK) {
        pi_link_get_control_target(&target);
        if(!target.valid) {visual_xy_runtime_cancel();align_finished=2;return;}
    }
    visual_xy_test_poll(now,1);
    if(g_visual_xy.runtime_request!=xy_id) {fault(ME_REQUEST,0x73002,now);return;}
    if(g_visual_xy.state==VISUAL_XY_REACHED) {
        visual_xy_runtime_cancel();align_finished=1;return;
    }
    if(g_visual_xy.state>=VISUAL_XY_STOPPED) {
        /* Only before contact may we retract and reacquire this same target.
         * All link/OPS/actuator failures are latched by the global gates. */
        if((g_visual_xy.reason==8U || g_visual_xy.reason==100U+VISUAL_Y_TARGET_LOST) &&
           pi_link_heartbeat_online() && g_ops_pose.valid &&
           g_visual_y.state<=VISUAL_Y_TARGET_LOST) {
            visual_xy_runtime_cancel();align_finished=2;return;
        }
        fault(ME_TARGET,0x73000U+g_visual_xy.reason,now);
    }
}
void competition_poll(uint32_t now,uint8_t chassis_ready) {
    mission_request_t q;mission_result_t r;pi_task_info_t info;uint8_t ready;
    task04_tick=now;
    if(terminal()) return;
    if(g_competition_stop) {fault(ME_ABORT,0,now);return;}
    if(g_mission.state==M_WAIT_READY) {
        if(now-g_mission.started>=10000U) {fault(ME_TIMEOUT,0x74001,now);return;}
        ready=(uint8_t)(chassis_ready && g_ops_pose.valid && pi_link_heartbeat_online() && arm_ready && gm6020_get_feedback(0,0));
        if(!ready) {stable=0;return;}
        if(!stable) {stable=1;stable_at=now;stable_frames=g_ops_pose.frames;return;}
        if(now-stable_at<200U || g_ops_pose.frames-stable_frames<2U) return;
        competition_field_to_ops(cfg()->points[CP_S2].x,cfg()->points[CP_S2].y,&start_x,&start_y);
        if(hypotf(g_ops_pose.x_m-start_x,g_ops_pose.y_m-start_y)>cfg()->start_tolerance_m ||
           fabsf(remainderf(g_ops_pose.yaw_deg-cfg()->chassis_yaw_deg,360.0f))>cfg()->start_yaw_tolerance_deg || !whole_vehicle_home()) {
            fault(ME_CONFIG,0x74002,now);return;
        }
        start_x=g_ops_pose.x_m;start_y=g_ops_pose.y_m;start_yaw=g_ops_pose.yaw_deg;
        pi_errors=g_pi_rx_errors;ops_errors=g_ops_nav.rx_errors;can_errors=g_chassis_can_tx_drop_count;gm_errors=g_6020_tx_drop_count;
        mission_ready(&g_mission,now);
    }
    if(!chassis_ready || !g_ops_pose.valid || !pi_link_heartbeat_online() || g_control_mode!=CONTROL_MODE_AUTO ||
       g_pi_rx_errors!=pi_errors || g_ops_nav.rx_errors!=ops_errors ||
       g_chassis_can_tx_drop_count!=can_errors || g_6020_tx_drop_count!=gm_errors || arm_fault || now-task06_tick>=50U) {
        fault(arm_fault?ME_ARM:ME_LINK,arm_fault?arm_fault:0x74003U,now);return;
    }
    if(now-g_mission.started>=cfg()->match_limit_ms) {fault(ME_TIMEOUT,0x74004,now);return;}
    if(!vehicle_legal()) {fault(ME_NAV,0x7400E,now);return;}
    pi_link_get_task_info(&info);
    if(expected_pi_task) {
        if(pi_bound && (info.generation!=expected_generation || info.state!=PI_TASK_ACTIVE || info.active_task!=expected_pi_task)) {
            fault(ME_REQUEST,0x7400C,now);return;
        }
        if(!pi_bound && info.state==PI_TASK_ACTIVE && info.active_task==expected_pi_task) {
            expected_generation=info.generation;pi_bound=1;
        }
    }
    if(!dispatched && mission_next(&g_mission,now,&q)) {
        dispatched=1;nav_id=0;selector_set=xy_started=0;
        if(q.kind==MC_NAV || q.kind==MC_TURN) {
            /* Exactly one field axis, including taught points; reject diagonals. */
            float x,y;field_pose(&x,&y);
            if(fabsf(x-q.x)>.02f && fabsf(y-q.y)>.02f) {fault(ME_CONFIG,0x74005,now);return;}
            if(q.kind==MC_TURN) {
                if(fabsf(x-cfg()->points[CP_J].x)>.01f || fabsf(y-cfg()->points[CP_J].y)>.01f) {fault(ME_NAV,0x7400F,now);return;}
                nav_id=ops_nav_rotate_in_place(remainderf(q.yaw_deg-g_ops_pose.yaw_deg,360.0f));
            } else if(q.slot==CP_S2 && q.phase==P_HOME) nav_id=ops_nav_move_to(start_x,start_y,start_yaw);
            else if(q.slot==CP_R || q.slot==CP_RLINE) nav_id=move_field_slow(q.x,q.y,q.yaw_deg);
            else nav_id=move_field(q.x,q.y,q.yaw_deg);
            if(!nav_id) fault(ME_REQUEST,0x74006,now);
        } else if(q.kind==MC_OBSERVE) {
            uint8_t task=base_view(&q)?PI_TASK_BLOCK:PI_TASK_RING;
            sample.mask=0;
            if(q.action==OBS_ROW) survey.mask=0;
            if(expected_pi_task!=task && !request_pi(task)) {fault(ME_REQUEST,0x75005,now);return;}
        } else if(q.kind==MC_ARM) {
            need_align=align_finished=align_released=0;
            if(!action_window(&q)) {fault(ME_NAV,0x74007,now);return;}
            taskENTER_CRITICAL();arm_box=q;taskEXIT_CRITICAL();
        }
    }
    if(terminal()) {
        if(g_mission.state==M_FAILED) fault(g_mission.error,g_mission.raw_error,now);else stop_all();
        return;
    }
    if(!g_mission.awaiting) return;
    q=g_mission.request;
    if(now-g_mission.submitted>=(q.kind==MC_ARM?cfg()->raw_wait_ms+12U*cfg()->action_timeout_ms:30000U)) {
        fault(ME_TIMEOUT,0x7400B,now);return;
    }
    if(q.kind==MC_NAV || q.kind==MC_TURN) {
        if(nav_id && nav_done(now)) {
            if(q.kind==MC_NAV && q.phase==P_HOME && q.slot==CP_S2 && !whole_vehicle_home()) fault(ME_NAV,0x7400D,now);
            else accepted(now,0,1,1);
        }
    }
    else if(q.kind==MC_QR) scan_poll(now);
    else if(q.kind==MC_OBSERVE) {
        if(q.action==OBS_SLOT && !selector_set && pi_bound) reset_selector(&q);
        observe_poll(&q,now);
    }
    else {
        if(!action_window(&q)) {fault(ME_NAV,0x74008,now);return;}
        if(q.action!=ARM_HOME && q.action!=ARM_STOW && q.action!=ARM_SCAN) {
            /* RING has no block data. After Task06 stops ID6, switch back
             * once for fresh hand/destination proof before lowering. */
            uint8_t wanted=ring_action(q.action) && align_released!=1U?PI_TASK_RING:PI_TASK_BLOCK;
            if(expected_pi_task!=wanted && !request_pi(wanted)) {fault(ME_REQUEST,0x74009,now);return;}
            if(task_fault()) {fault(ME_LINK,0x7400A,now);return;}
        }
        if(align_released==2U) {
            xy_started=0;reset_selector(&q);
            taskENTER_CRITICAL();align_released=0;align_finished=0;taskEXIT_CRITICAL();
        }
        alignment_poll(now);
        taskENTER_CRITICAL();r=arm_result;taskEXIT_CRITICAL();
        if(arm_received_id==q.id) g_mission.child_received=1;
        if(r.id==q.id && r.done) {
            if(q.phase==P_HOME && q.action==ARM_STOW && !whole_vehicle_home()) {fault(ME_NAV,0x7400D,now);return;}
            if(r.raw_error==0x81030U || r.raw_error==0x81031U || r.raw_error==0x81032U) {
                g_mission.child_mechanical=r.mechanical;fault(ME_UNCONFIRMED,r.raw_error,now);
            } else accepted(now,r.raw_error,r.mechanical,r.material);
        }
    }
}
uint8_t competition_drive_permitted(uint32_t now) {
    if(g_mission.state!=M_RUNNING || now-task06_tick>=50U || !pi_link_heartbeat_online()) return 0;
    if(g_mission.request.kind==MC_NAV || g_mission.request.kind==MC_TURN || (g_mission.request.kind==MC_QR && nav_id)) return 1;
    return (uint8_t)(need_align && !align_finished && visual_xy_test_drive_permitted(now));
}

/* Arm action child FSM. Every motor setpoint is sent once on state entry;
 * feedback queries are polling only. ID6 is reach; motor5 is lift.
 * All external transfers use the same XY core then relinquish 210deg ownership before
 * any station/car pose can arm the GM6020 controller. */
typedef enum { A_IDLE,A_RETRACT,A_CLEAR,A_ROTATE,A_EXTEND,A_ALIGN,A_LOWER,
               A_BEFORE,A_GRIP,A_RAISE,A_RETURN,A_AFTER,A_STOWED,A_OUT_ZERO,A_BACK_ZERO,A_BACK_WORK,A_REZERO,A_VERIFY_HOLD } arm_state_t;
static arm_state_t ast;
static mission_request_t aq;
static uint32_t arm_started,phase_started,pose_frames[2],axis_epoch[2],axis_errors[2],gm_epoch;
static uint32_t proof_at,last_poll,settled_at;
static uint16_t proof_seq;
static int16_t proof_dx,proof_dy;
static uint8_t entered,settling,proof_stable,initialized;
static uint8_t idle_pose;
static float idle_lift,idle_reach,idle_angle;
static float target_axis;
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
static void arm_stop(void) {
    visual_y_align_release();gimbal_stop();
    if(initialized) {
        vTaskSuspendAll();X_V2_Stop_Now(5U,false);(void)xTaskResumeAll();
        vTaskSuspendAll();X_V2_Stop_Now(6U,false);(void)xTaskResumeAll();
    }
}
static void arm_finish(uint32_t error,uint8_t mat) {
    mission_result_t r;memset(&r,0,sizeof(r));r.id=aq.id;r.raw_error=error;r.done=1;r.mechanical=(uint8_t)!error;r.material=mat;
    r.received=1;
    if(ast==A_AFTER) r.mechanical=1;
    if(!error) {
        idle_pose=1;
        idle_reach=aq.action==ARM_SCAN?ap->extend_deg:cfg()->retract_deg;
        idle_lift=mat?ap->carry_lift_deg:ap->contact_lift_deg;
        idle_angle=COMP_WORK_DEG;
    }
    if(error) arm_stop();
    taskENTER_CRITICAL();arm_result=r;taskEXIT_CRITICAL();ast=A_IDLE;
}
static void phase(arm_state_t s,uint32_t now) {ast=s;arm_last_stage=(uint8_t)s;entered=settling=proof_stable=0;phase_started=now;}
static uint8_t in_roi(competition_roi_t r,int16_t x,int16_t y) {return (uint8_t)(x>=r.xmin&&x<=r.xmax&&y>=r.ymin&&y<=r.ymax);}
/* 0=unknown, 1=empty, 2=one expected-colour object, 3=wrong/ambiguous. */
static uint8_t view(competition_roi_t roi,const pi_localization_t *l) {
    uint8_t i,count=0,good=0;
    if(!roi.valid || !l->valid) return 0;
    for(i=0;i<l->block_count;i++) if(in_roi(roi,l->blocks[i].dx,l->blocks[i].dy)) {count++;good=(uint8_t)(l->blocks[i].color==aq.color);}
    return !count?1U:count==1U&&good?2U:3U;
}
static uint8_t proof(uint32_t now,uint8_t after) {
    pi_localization_t l;pi_target_t t;uint8_t h,s,ok;pi_link_get_localization(&l);
    if(!l.valid || l.age_ms>400U || now-l.last_rx_tick>400U-l.age_ms ||
       (int32_t)(l.last_rx_tick-l.age_ms-phase_started)<=0) {proof_stable=0;return 0;}
    h=view(after?ap->post_hand:ap->hand,&l);s=view(after?ap->post_surface:ap->surface,&l);
    ok=(uint8_t)(picking()?(after?(h==2U&&s==1U):(h==1U&&s==2U)):
                                  (after?(h==1U&&s==2U):(h==2U&&s==1U)));
    if(aq.action==STACK_T) ok=(uint8_t)(ok && view(after?ap->post_base:ap->base,&l)==2U);
    if(!after && (aq.action==PICK_RAW || aq.action==PICK_C)) {
        pi_link_get_control_target(&t);
        ok=(uint8_t)(ok && t.valid && t.color==aq.color &&
          (!proof_stable || (abs(t.dx-proof_dx)<=3 && abs(t.dy-proof_dy)<=3)));
    }
    if(!ok) {proof_stable=0;return 0;}
    if(!proof_stable) {
        proof_stable=1;proof_at=now;proof_seq=l.seq;
        if(!after && (aq.action==PICK_RAW || aq.action==PICK_C)) {proof_dx=t.dx;proof_dy=t.dy;}
        return 0;
    }
    return (uint8_t)(now-proof_at>=(!after&&aq.action==PICK_RAW?300U:200U) && l.seq!=proof_seq);
}
static void move_axis(uint8_t index,float target,uint32_t now) {
    axis_feedback_t a;float delta;uint8_t addr=(uint8_t)(5U+index);
    if(!fresh_axis(&a,index,now)) {arm_finish(0x81001U+index,0);return;}
    if(index==0U) {
        if(!lift_ref.valid) {arm_finish(0x81016,0);return;}
        target+=lift_ref.zero;
    }
    target_axis=target;delta=target-a.pos;pose_frames[index]=a.frames;
    /* Already at the mark: wait for new feedback, avoid zero-length moves. */
    if(delta==0.0f && fabsf(a.rpm)<=2.0f) return;
    /* Preserve existing driver and limits. New taught targets, same ID6 20RPM;
     * lift uses the existing 300RPM/800RPMps driver envelope. */
    vTaskSuspendAll();
    X_V2_Traj_Pos_Control(addr,delta<0?1U:0U,index?100U:800U,index?100U:800U,
                           index?20.0f:300.0f,fabsf(delta),2U,false);
    (void)xTaskResumeAll();
}
static uint8_t axis_reached(uint8_t index,uint32_t now) {
    axis_feedback_t a;
    if(!fresh_axis(&a,index,now)) return 0;
    return (uint8_t)(a.frames!=pose_frames[index] && (int32_t)(a.pos_tick-phase_started)>0 &&
       (int32_t)(a.vel_tick-phase_started)>0 && fabsf(a.pos-target_axis)<=2.0f && fabsf(a.rpm)<=2.0f);
}
static uint8_t settled(uint8_t ok,uint32_t now) {
    if(!ok) {settling=0;return 0;}
    if(!settling) {settling=1;settled_at=now;return 0;}
    return (uint8_t)(now-settled_at>=200U);
}
void competition_arm_init(void) {
    lift_ref.valid=0U;
    ast=A_IDLE;aq.id=0;task06_tick=HAL_GetTick();arm_ready=0;initialized=idle_pose=0;arm_fault=0;
    visual_y_align_init();
}
int16_t competition_arm_poll(uint32_t now) {
    mission_request_t box;axis_feedback_t f[2];moto_info_t gm;uint32_t epoch;uint8_t i,valid;
    int16_t voltage=0;uint8_t was_entered=entered;
    task06_tick=now;
    if(arm_cancel || now-task04_tick>=50U) {
        if(ast!=A_IDLE || initialized) {arm_stop();initialized=0;ast=A_IDLE;}
        return 0;
    }
    if(competition_config_error()) return 0;
    if(now-last_poll>=20U) {
        last_poll=now;
        for(i=5;i<=6;i++) {
            vTaskSuspendAll();X_V2_Read_Sys_Params(i,S_CPOS);(void)xTaskResumeAll();
            vTaskSuspendAll();X_V2_Read_Sys_Params(i,S_VEL);(void)xTaskResumeAll();
        }
    }
    valid=(uint8_t)(fresh_axis(&f[0],0,now) && fresh_axis(&f[1],1,now) && gm6020_get_feedback(&gm,&epoch));
    arm_ready=valid;
    if(initialized && (!valid || epoch!=gm_epoch || f[0].epoch!=axis_epoch[0] || f[1].epoch!=axis_epoch[1] ||
       f[0].errors!=axis_errors[0] || f[1].errors!=axis_errors[1])) {
        arm_fault=0x81011;arm_stop();initialized=0;return 0;
    }
    if(arm_fault) return 0;
    taskENTER_CRITICAL();box=arm_box;taskEXIT_CRITICAL();
    if(ast==A_IDLE && box.id && box.id!=aq.id) {
        if(!valid) return 0; /* bounded globally by ready/action deadline */
        aq=box;ap=&cfg()->poses[pose_index()];arm_started=now;
        if(car_action()) {
            if(aq.slot>=3U) {arm_finish(0x81014,0);return 0;}
            car_path=competition_car_path(aq.slot);
        }
        idle_pose=0;
        arm_received_id=aq.id;
        gm_epoch=epoch;for(i=0;i<2;i++) {axis_epoch[i]=f[i].epoch;axis_errors[i]=f[i].errors;}
        if(!initialized) {
            /* Only the initial ARM_HOME can acquire the lift reference. */
            if(aq.action!=ARM_HOME || lift_ref.valid || fabsf(f[0].rpm)>2.0f ||
               fabsf(f[1].pos-cfg()->retract_deg)>2 ||
               fabsf(remainderf((float)gm.rotor_angle*360.0f/8192.0f-COMP_WORK_DEG,360.0f))>2.0f) {
                arm_finish(0x81010,0);return 0;
            }
            vTaskSuspendAll();X_V2_En_Control(5U,true,false);(void)xTaskResumeAll();
            id6_relative_begin(&lift_ref,f[0].pos,now);
            vTaskSuspendAll();X_V2_En_Control(6U,true,false);(void)xTaskResumeAll();initialized=1;
        }
        /* Start in blue: verify the taught folded pose; do not unfold/lift to
         * a station clearance pose before the vehicle has left the start. */
        phase(aq.action==ARM_HOME?A_ROTATE:A_RETRACT,now);was_entered=0;
    }
    if(ast==A_IDLE) {
        if(idle_pose && initialized) {
            if(fabsf(id6_relative_deg(&lift_ref,f[0].pos)-idle_lift)>2.0f || fabsf(f[1].pos-idle_reach)>2.0f ||
               fabsf(remainderf((float)gm.rotor_angle*360.0f/8192.0f-idle_angle,360.0f))>2.0f) {
                arm_fault=0x81013;arm_stop();idle_pose=0;return 0;
            }
            return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        }
        return 0;
    }
    if(!valid || epoch!=gm_epoch || f[0].epoch!=axis_epoch[0] || f[1].epoch!=axis_epoch[1] ||
       f[0].errors!=axis_errors[0] || f[1].errors!=axis_errors[1]) {arm_finish(0x81011,0);return 0;}
    if((ast!=A_ALIGN && now-phase_started>=cfg()->action_timeout_ms) ||
       now-arm_started>=cfg()->raw_wait_ms+12U*cfg()->action_timeout_ms) {
        arm_finish(ast==A_BEFORE?0x81030U:ast==A_AFTER?0x81031U:ast==A_VERIFY_HOLD?0x81032U:0x81012U,0);return 0;
    }
    if(aq.action==ARM_HOME) {
        int status=id6_relative_step(&lift_ref,f[0].pos,f[0].rpm,f[0].pos_tick,f[0].vel_tick);
        if(status<0 || (status>0 && (fabsf(id6_relative_deg(&lift_ref,f[0].pos))>2.0f ||
                                     fabsf(f[0].rpm)>2.0f))) {
            arm_finish(0x81016,0);return 0;
        }
    }
    if(!homing() && aq.action!=ARM_SCAN &&
       !task_active(ring_action(aq.action) && ast!=A_VERIFY_HOLD && !align_released?PI_TASK_RING:PI_TASK_BLOCK))
        return gimbal_update(gm.rotor_angle,gm.rotor_speed);
    if(ast==A_ALIGN) {
        int16_t prepared=0;
        if(now-phase_started>=cfg()->raw_wait_ms) {arm_finish(0x81023,0);return 0;}
        if(!align_finished) {
            uint8_t status=0,owned;
            if(!g_visual_y.hold_owned) status=visual_y_align_prepare_hold(&prepared);
            if(status>=2U) {arm_finish(0x81020U+status,0);return 0;}
            owned=visual_y_align_step(now,visual_xy_test_y_permitted(now),&voltage);
            return owned?voltage:prepared;
        }
        /* STOP consumed/release on the actuator owner before any next angle. */
        if(align_released) return gimbal_update(gm.rotor_angle,gm.rotor_speed);
        visual_y_align_release();
        gimbal_goto_angle(COMP_WORK_DEG);
        need_align=0;
        if(align_finished==1U) {
            phase(picking()?A_LOWER:A_VERIFY_HOLD,now);
            align_released=1;
        } else phase(A_REZERO,now);
        return gimbal_update(gm.rotor_angle,gm.rotor_speed);
    }
    if(!was_entered) {
        entered=1;
        switch(ast) {
        case A_REZERO:case A_RETRACT:case A_RETURN:move_axis(1,cfg()->retract_deg,now);break;
        case A_CLEAR:move_axis(0,cfg()->clearance_lift_deg,now);break;
        /* Both legs use the original shortest-path PID. 60 -> 0 -> 210
         * gives -60 then -150, never the direct +150 shortcut. */
        case A_OUT_ZERO:case A_BACK_ZERO:gimbal_goto_zero();break;
        case A_ROTATE:
            if(car_action()) gimbal_goto_angle(car_path.slot_deg);
            else if(aq.action==ARM_HOME) gimbal_goto_angle(COMP_WORK_DEG);
            break;
        case A_BACK_WORK:gimbal_goto_angle(COMP_WORK_DEG);break;
        case A_EXTEND:move_axis(1,ap->extend_deg,now);break;
        case A_LOWER:move_axis(0,ap->contact_lift_deg,now);break;
        case A_GRIP:SG90_SetAngle(picking()?cfg()->grip_close_deg:cfg()->grip_open_deg);break;
        case A_RAISE:move_axis(0,ap->carry_lift_deg,now);break;
        case A_STOWED:SG90_SetAngle(cfg()->grip_open_deg);break;
        default:break;
        }
        return ast==A_IDLE?0:gimbal_update(gm.rotor_angle,gm.rotor_speed);
    }
    voltage=gimbal_update(gm.rotor_angle,gm.rotor_speed);
    if(ast==A_RETRACT && settled(axis_reached(1,now),now)) phase(A_CLEAR,now);
    else if(ast==A_CLEAR && settled(axis_reached(0,now),now))
        phase(car_action() && car_path.via_zero?A_OUT_ZERO:A_ROTATE,now);
    else if((ast==A_OUT_ZERO || ast==A_BACK_ZERO || ast==A_BACK_WORK) &&
            settled(gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed),now)) {
        if(ast==A_BACK_WORK) arm_finish(0,1);
        else phase(ast==A_OUT_ZERO?A_ROTATE:A_BACK_WORK,now);
    }
    else if(ast==A_ROTATE && settled(gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed),now)) {
        if(aq.action==ARM_HOME) {
            if(lift_ref.valid) phase(A_STOWED,now);
        }
        else if(aq.action==ARM_STOW) phase(A_LOWER,now);
        else if(car_action() || aq.action==ARM_SCAN) phase(A_EXTEND,now);
        else if(fabsf(f[1].pos-cfg()->retract_deg)>2.0f || fabsf(f[1].rpm)>2.0f) {
            arm_finish(0x81015,0);return 0;
        } else {phase(A_ALIGN,now);need_align=1;}
    } else if(ast==A_REZERO && settled(axis_reached(1,now),now)) {
        /* Task04 retires the previous ID and resets the selector only now. */
        phase(A_ALIGN,now);need_align=1;align_released=2;
    } else if(ast==A_VERIFY_HOLD) {
        pi_localization_t l;
        pi_link_get_localization(&l);
        if(!l.valid || l.age_ms>400U || now-l.last_rx_tick>400U-l.age_ms ||
           (int32_t)(l.last_rx_tick-l.age_ms-phase_started)<=0 ||
           view(ap->post_hand,&l)!=2U || fabsf(f[1].rpm)>2.0f) proof_stable=0;
        else if(!proof_stable) {proof_at=now;proof_seq=l.seq;proof_stable=1;}
        else if(now-proof_at>=200U && l.seq!=proof_seq) phase(A_LOWER,now);
    } else if(ast==A_EXTEND && settled(axis_reached(1,now),now)) {
        phase(A_LOWER,now);
    } else if(ast==A_LOWER && settled(axis_reached(0,now),now)) phase((homing()||aq.action==ARM_SCAN)?A_STOWED:A_BEFORE,now);
    else if(ast==A_BEFORE && proof(now,0)) phase(A_GRIP,now);
    else if(ast==A_GRIP && now-phase_started>=cfg()->grip_settle_ms) phase(A_RAISE,now);
    else if(ast==A_RAISE && settled(axis_reached(0,now),now)) phase(A_RETURN,now);
    else if(ast==A_RETURN && settled(axis_reached(1,now),now)) phase(A_AFTER,now);
    else if(ast==A_AFTER && proof(now,1)) {
        /* Verify in the slot view before turning the camera away. */
        if(car_action()) phase(car_path.via_zero?A_BACK_ZERO:A_BACK_WORK,now);
        else arm_finish(0,1);
    }
    else if(ast==A_STOWED && now-phase_started>=cfg()->grip_settle_ms) {
        arm_finish(0,0);
    }
    return voltage;
}
void competition_format_oled(char rows[8][22]) {
    snprintf(rows[0],22,"%s",g_mission.code[0]?g_mission.code:"S2 WAIT TASK CODE");
    snprintf(rows[1],22,"STATE:%u PHASE:%u",(unsigned)g_mission.state,(unsigned)g_mission.phase);
    snprintf(rows[2],22,"B:%u ITEM:%u ARM:%u",g_mission.batch+1U,g_mission.item+1U,(unsigned)ast);
    snprintf(rows[3],22,"PICK:%u PLACE:%u",g_mission.picks,g_mission.places);
    snprintf(rows[4],22,"ERR:%u RAW:%08lX",(unsigned)g_mission.error,(unsigned long)g_mission.raw_error);
    snprintf(rows[5],22,"REQ:%lu LOG:%u",(unsigned long)g_mission.request.id,g_mission.log_count);
    snprintf(rows[6],22,"%s",g_mission.state==M_FAILED?"FAULT LATCHED RESET":g_mission.state==M_COMPLETE?"S2 COMPLETE LOCKED":"UNVERIFIED TEACH S2");
    snprintf(rows[7],22,"%s",g_mission.error==ME_UNCONFIRMED?"MATERIAL UNKNOWN":"FIELD COUNT ONLY");
}
