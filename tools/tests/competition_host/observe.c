/* Actual Task04 observation poll, synthetic camera and field coordinates. */
#include "competition.h"
#include "robot_control_config.h"
#include "competition_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
static competition_config_t settings;
static const competition_config_t *cfg(void) {return &settings;}
#include "ops_navigation.h"
#include "visual_xy_test.h"
volatile ops_nav_pose_t g_ops_pose;
static float start_yaw;
volatile ops_nav_command_t g_ops_goal;
volatile ops_nav_debug_t g_ops_nav;
volatile visual_xy_debug_t g_visual_xy;
static struct {uint8_t hold_ready;} g_visual_y;
static uint32_t xy_stop,work_hold,hold_at,xy_id;


static uint8_t need_align,align_finished,expected_pi_task,xy_started;
static unsigned submissions,cancels;
static unsigned resets,lost,filter_wait;
uint8_t pi_link_raw_lock_lost(void) {return lost;}
static void reset_selector(const mission_request_t *q) {
    assert(q->action==PICK_RAW && !xy_started && lost);lost=0;resets++;
}
uint32_t ops_nav_hold_at(float x,float y,float yaw) {
    assert(x==g_ops_pose.x_m && y==g_ops_pose.y_m);
    assert(yaw==(g_mission.request.action==PICK_RAW?g_ops_pose.yaw_deg:start_yaw+g_mission.request.yaw_deg));
    submissions++;return ++g_ops_goal.request_id;
}
uint32_t ops_nav_stop(void) {return ++g_ops_goal.request_id;}
uint32_t visual_xy_runtime_start(uint32_t now) {(void)now;return ++g_visual_xy.runtime_request;}
uint32_t visual_xy_runtime_start_yaw(uint32_t now,float yaw) {
    assert(yaw==start_yaw+g_mission.request.yaw_deg);
    return visual_xy_runtime_start(now);
}
void visual_xy_runtime_cancel(void) {cancels++;}
void visual_xy_test_poll(uint32_t now,uint8_t ready) {(void)now;assert(ready);}
#define pi_link_heartbeat_online() 1
static uint32_t xy_wait_at,expected_generation=4;
static uint8_t pi_bound=1,selector_set,dispatched,active;
static pi_localization_t frame;
static pi_target_t target;
uint8_t pi_link_rearm_empty_raw(const pi_target_t *t) {
    if(!frame.valid || frame.block_count || t->valid) return 0;
    lost=0;return 1;
}
static int task_fault(void) {return 0;}
static int task_active(int t) {return active==t;}
static void fault(mission_error_t e,uint32_t raw,uint32_t now) {mission_fail(&g_mission,e,raw,now);}
uint8_t pi_link_c_ring_locked(void) {return target.valid;}
static pi_c_ring_debug_t diagnostic;
uint8_t pi_link_c_ring_paused(void) {return diagnostic.empty;}
static uint8_t paused;
uint8_t pi_link_block_paused(void) {return paused;}
static float search_x,search_y;
void pi_link_get_c_ring_debug(pi_c_ring_debug_t *v) {*v=diagnostic;}
static void competition_field_to_ops(float x,float y,float *ox,float *oy) {*ox=x;*oy=y;}
uint32_t ops_nav_move_to_limited(float x,float y,float yaw,float speed,uint32_t timeout) {
    assert((g_mission.request.phase==P_T_PLACE?y==g_mission.request.y:x==g_mission.request.x) &&
           yaw==start_yaw+g_mission.request.yaw_deg);
    search_x=x;
    assert(speed==.10f && timeout==4000U);
    search_y=y;g_ops_nav.state=OPS_NAV_RUNNING;
    return g_ops_nav.ack_id=++g_ops_goal.request_id;
}
void pi_link_get_localization(pi_localization_t *l) {*l=frame;}
void pi_link_get_control_target(pi_target_t *t) {*t=target;if(filter_wait)t->valid=0;}
void pi_link_get_raw_target(pi_target_t *t) {*t=target;}
static float view_dx;
static float search_offset;
static void field_pose(float *x,float *y) {*x=g_mission.request.x+view_dx;*y=g_mission.request.y+search_offset;}
static int request_pi(int task);
static uint32_t task06_tick,nav_id;
uint8_t visual_xy_test_drive_permitted(uint32_t now) {
    (void)now;return g_visual_xy.state==VISUAL_XY_RUNNING;
}
#include "observe_actual.inc"

static uint8_t qr_task_sent,qr_step,qr_locked;
static uint32_t qr_at,qr_session_at;
static char locked_code[16];
static pi_qr_result_t qr_frame;
static unsigned qr_requests,qr_moves,qr_completed;
static int arrived;
static unsigned camera_returns,delay_stop,block_requests;
static int request_pi(int task) {
    if(task==PI_TASK_BLOCK) {block_requests++;pi_bound=0;expected_pi_task=task;return 1;}
    if(task==PI_TASK_QR) qr_requests++;
    else {assert(task==PI_TASK_STOP && qr_locked);camera_returns++;}
    if(task!=PI_TASK_STOP || !delay_stop) active=task;
    return 1;
}
void pi_link_get_qr(pi_qr_result_t *qr) {*qr=qr_frame;}
static int nav_done(uint32_t now) {(void)now;return arrived;}
static uint32_t move_field_slow(float x,float y,float yaw) {
    assert(!nav_id && y==settings.points[CP_Q].y && yaw==settings.chassis_yaw_deg);
    g_mission.request.x=x;
    qr_moves++;
    g_ops_nav.state=OPS_NAV_RUNNING;
    return g_ops_nav.ack_id=++g_ops_goal.request_id;
}
static void accepted(uint32_t now,int error,int mechanical,int material) {
    (void)now;assert(!error && mechanical && !material);qr_completed++;
}
#include "scan_actual.inc"
static void scan_tests(void) {
    uint32_t now=100;
    settings=g_competition_config;
    g_mission.state=M_RUNNING;
    g_mission.request.x=settings.points[CP_Q].x;
    g_mission.request.y=settings.points[CP_Q].y;
    assert(qr_prewarm(now) && active==PI_TASK_QR);
    now+=7000; /* Departure and ARM_SCAN do not consume scan dwell time. */
    assert(qr_prewarm(now) && qr_requests==1);
    qr_frame=(pi_qr_result_t){.valid=1,.length=15,.last_rx_tick=99,.text="156+123+516+231"};
    active=0;now+=1800;scan_poll(now);assert(!nav_id);
    qr_frame.last_rx_tick=now;
    active=PI_TASK_QR;scan_poll(++now);assert(!qr_locked && !nav_id);
    qr_frame.last_rx_tick=now+1;qr_frame.age_ms=2;
    scan_poll(++now);assert(!qr_locked && !camera_returns);
    qr_frame.age_ms=0;
    qr_frame.text[14]='0';
    for(unsigned i=0;i<12;i++) {
        now=qr_at+4999;scan_poll(now);assert(!nav_id);
        qr_frame.last_rx_tick=++now;scan_poll(now);
        assert(nav_id && !qr_locked && g_mission.state==M_RUNNING);
        assert(g_mission.request.x==(i%3==2?settings.points[CP_Q].x:settings.qr_search_x[i%3]));
        now+=2500;arrived=1;scan_poll(now);arrived=0;assert(!nav_id);
    }
    assert(now>30000 && qr_requests==1 && qr_moves==12 && !qr_completed);
    now+=4999;scan_poll(now);assert(!nav_id);
    scan_poll(++now);assert(nav_id);
    qr_frame.text[14]='1';qr_frame.last_rx_tick=++now;scan_poll(now);
    assert(qr_locked && qr_moves==13 && !qr_completed && qr_stop && !nav_id);
    assert(camera_returns==1 && active==PI_TASK_STOP);
    memcpy(qr_frame.text,"234+312+423+213",16);
    scan_poll(++now);assert(qr_moves==13 && !qr_completed && qr_stop==g_ops_goal.request_id);
    g_ops_nav.ack_id=qr_stop;g_ops_nav.state=OPS_NAV_STOPPED;
    scan_poll(++now);assert(qr_moves==14 && !qr_completed && !qr_stop);
    arrived=1;
    scan_poll(++now);
    assert(qr_completed==1 && qr_requests==1 && !strcmp(locked_code,"156+123+516+231"));
    assert(g_mission.request.x==settings.points[CP_Q].x);
    nav_id=1;arrived=0;scan_poll(qr_at+30000);
    assert(g_mission.state==M_FAILED && g_mission.raw_error==0x7400B);
    g_mission.state=M_RUNNING;nav_id=0;qr_stop=++g_ops_goal.request_id;
    g_ops_nav.ack_id=qr_stop;g_ops_nav.state=OPS_NAV_LINK_LOST;
    scan_poll(qr_at+10);
    assert(g_mission.state==M_FAILED && g_mission.raw_error==0x72009 && qr_moves==14);
    qr_stop=0;
    g_mission.state=M_RUNNING;g_mission.child_received=qr_task_sent=0;
    assert(qr_prewarm(++now));scan_poll(++now);
    delay_stop=1;
    qr_frame.last_rx_tick=++now;scan_poll(now);
    assert(qr_locked && camera_returns==2 && qr_completed==1);
    active=PI_TASK_STOP;
    qr_frame.last_rx_tick=++now;scan_poll(now);
    assert(qr_locked && qr_completed==2 && qr_moves==14 && !nav_id && camera_returns==2);
    memset(&g_mission,0,sizeof(g_mission));active=nav_id=0;
    puts("PASS QR retries past 30s, one session, fresh valid lock, return to Q, stalled leg timeout");
}

static void begin(uint8_t action,uint8_t phase,uint8_t batch,uint8_t slot,uint32_t at) {
    mission_request_t *q=&g_mission.request;
    g_mission.state=M_RUNNING;g_mission.at_view=g_mission.hand.known=g_mission.awaiting=1;
    g_mission.submitted=xy_wait_at=at;
    memset(&view_ops,0,sizeof(view_ops));search_offset=view_dx=0;
    memset(&c_search,0,sizeof(c_search));
    diagnostic.valid=1;diagnostic.slot=slot;
    q->id++;q->kind=MC_OBSERVE;q->action=action;q->phase=phase;q->batch=batch;q->slot=slot;
    competition_point_t p=settings.points[(phase==P_T_PLACE?CP_T1:CP_C1)+slot];
    q->x=p.x;q->y=p.y;sample.mask=0;dispatched=1;
    active=base_view(q)?PI_TASK_BLOCK:PI_TASK_RING;
    if(action==OBS_ROW) survey.mask=0;
}
static void poll(uint32_t now) {
    frame.last_rx_tick=target.last_rx_tick=now;frame.seq++;target.seq++;
    observe_poll(&g_mission.request,now);
}
static void view_tests(void) {
    mission_request_t *q=&g_mission.request;
    begin(OBS_SLOT,P_T_PLACE,0,1,100);
    q->kind=MC_NAV;q->slot=CP_T2;
    assert(station_goal(q));q->slot=CP_N;assert(!station_goal(q));q->slot=CP_T2;
    g_ops_pose.x_m=q->x;g_ops_pose.y_m=q->y;g_ops_pose.valid=1;
    nav_id=station_hold(q);g_ops_nav.ack_id=nav_id;g_ops_nav.state=OPS_NAV_RUNNING;
    assert(!station_nav_done(101));g_ops_nav.state=OPS_NAV_HOLDING;
    assert(station_nav_done(102) && view_ops.id==nav_id);nav_id=0;
    q->kind=MC_ARM;q->action=ARM_VIEW;q->slot=1;
    task06_tick=102;g_ops_nav.state=OPS_NAV_RUNNING;
    assert(view_service(103) && competition_drive_permitted(103));
    view_dx=.05f;search_offset=-.05f;g_ops_pose.yaw_deg=5;
    assert(view_check(q,104));
    q->kind=MC_OBSERVE;q->action=OBS_SLOT;
    assert(view_check(q,105));
    assert(!view_release(106) && !competition_drive_permitted(106));
    assert(!view_service(107));g_ops_nav.ack_id=view_ops.stop;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(view_service(108) && view_release(108));
    view_dx=.051f;assert(!view_check(q,109) && g_mission.raw_error==VIEW_X);
    g_ops_pose.yaw_deg=0;
    begin(OBS_SLOT,P_C_PLACE,0,1,110);search_offset=-.051f;
    assert(!view_check(q,111) && g_mission.raw_error==VIEW_Y);
    begin(OBS_SLOT,P_T_PLACE,1,1,120);g_ops_pose.yaw_deg=-5.1f;
    assert(!view_check(q,121) && g_mission.raw_error==VIEW_YAW);
    g_ops_pose.yaw_deg=0;begin(OBS_SLOT,P_C_PLACE,0,1,130);g_mission.at_view=0;
    assert(!view_check(q,131) && g_mission.raw_error==VIEW_ARM);
    begin(OBS_SLOT,P_T_PLACE,0,1,140);c_search.leg=1;view_dx=-.15f;
    assert(view_check(q,141));view_dx=-.181f;
    assert(!view_check(q,142) && g_mission.raw_error==VIEW_X);
    begin(OBS_SLOT,P_T_PLACE,0,1,150);
    view_ops.id=++g_ops_goal.request_id;assert(!view_release(151));
    assert(!view_service(651) && g_mission.raw_error==0x75007);
    memset(&view_ops,0,sizeof(view_ops));submissions=0;
    g_ops_goal.request_id=g_ops_nav.ack_id=0;
    puts("PASS station OPS correction, STOP ACK and timeout, 50 mm/5 deg guards, arm and search range");
}
static void raw_frame(uint32_t now,float x,int dx,int dy,unsigned color) {
    g_ops_pose.valid=1;g_ops_pose.rx_tick=now;g_ops_pose.x_m=x;
    frame=(pi_localization_t){.valid=1,.received=1,.seq=now,.last_rx_tick=now,.block_count=1};
    frame.blocks[0]=(pi_block_t){.dx=dx+PI_GRIP_DX,.dy=dy+PI_GRIP_DY,.color=color};
    alignment_poll(now);
}
static void raw_tests(void) {
    g_mission.request=(mission_request_t){.id=9,.kind=MC_ARM,.action=PICK_RAW,.color=5,.item=1};
    {
        mission_request_t q=g_mission.request;
        assert(raw_block_session(&q,10) && !block_requests);
        need_align=1;active=PI_TASK_BLOCK;
        assert(raw_block_session(&q,20) && block_requests==1 && !pi_bound);
        assert(raw_block_session(&q,30) && block_requests==1);
        pi_bound=1;assert(raw_block_session(&q,3510) && block_requests==1);
        q.kind=MC_NAV;q.phase=P_RAW;q.slot=CP_R;assert(raw_entry(&q));
        q.phase=P_C_PLACE;assert(!raw_entry(&q));
    }
    raw_frame(100,0,40,0,1);
    assert(work_hold && !xy_started && !raw_aim.valid);
    g_ops_nav.ack_id=work_hold;g_ops_nav.state=OPS_NAV_HOLDING;
    raw_frame(500,0,40,12,5);
    assert(raw_aim.valid && raw_aim.dx==40 && raw_aim.dy==12);
    raw_frame(520,0,0,0,1);
    assert(raw_aim.valid && raw_aim.color==1);
    publish_raw_view(&g_mission.request);
    assert(raw_view.seen==1 && !raw_view.match_ok);
    frame.block_count=2;frame.blocks[1]=frame.blocks[0];
    alignment_poll(535);assert(!raw_aim.valid && !raw_aim.empty);
    frame.blocks[1].dx+=25;alignment_poll(540);assert(raw_aim.valid && !raw_aim.dx);
    frame.block_count=0;alignment_poll(555);assert(!raw_aim.valid && raw_aim.empty);
    frame.valid=0;alignment_poll(565);assert(!raw_aim.valid && !raw_aim.empty);
    raw_frame(600,0,2,4,5);assert(raw_aim.valid && raw_aim.dy==4);
    alignment_poll(951);assert(!raw_aim.valid && !raw_aim.empty);
    assert(submissions==1);
    frame=(pi_localization_t){0};
    assert(!g_visual_xy.runtime_request && !cancels);
    work_hold=0;
    submissions=0;g_visual_xy.state=VISUAL_XY_OFF;
    xy_started=need_align=align_finished=0;xy_wait_at=0;
    memset(&target,0,sizeof(target));memset(&g_mission,0,sizeof(g_mission));
    puts("PASS single OPS hold, nearest colour, equal distance, empty and stale observations");
}
static void stack_tests(void) {
    mission_request_t *q=&g_mission.request;
    memset(&g_mission,0,sizeof(g_mission));
    memset(&c_guard,0,sizeof(c_guard));
    settings=g_competition_config;g_ops_pose.valid=1;
    g_ops_pose.yaw_deg=start_yaw=0;
    pi_bound=1;expected_pi_task=PI_TASK_BLOCK;work_hold=xy_stop=0;
    xy_started=need_align=align_finished=0;target.valid=0;
    begin(OBS_SLOT,P_T_PLACE,1,0,20000);
    q->color=5;stack_begin(q,20000);
    placed_t[0][0]=(placement_t){.x=q->x,.y=q->y,.valid=1,.color=5};
    g_mission.store_slot_by_color[5]=1;g_mission.colors[1][0]=5;
    frame=(pi_localization_t){.valid=1};
    g_ops_pose.x_m=q->x+.020f;g_ops_pose.y_m=q->y;
    poll(20400);assert(view_ops.id && stack_watch.leg==1);
    g_ops_nav.ack_id=view_ops.id;g_ops_nav.state=OPS_NAV_HOLDING;
    poll(21000);assert(view_ops.stop);
    g_ops_nav.ack_id=view_ops.stop;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(view_service(21010));g_ops_pose.x_m=q->x-.020f;
    poll(21020);assert(stack_watch.leg==2 && view_ops.id);
    poll(21900);assert(view_ops.stop);
    g_ops_nav.ack_id=view_ops.stop;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(view_service(21910));g_ops_pose.x_m=q->x;
    poll(21920);assert(stack_watch.leg==3 && view_ops.id);
    g_ops_nav.ack_id=view_ops.id;g_ops_nav.state=OPS_NAV_HOLDING;
    poll(22999);assert(dispatched && !stack_watch.memory);
    poll(23000);assert(!dispatched && stack_watch.memory && g_mission.log[0].observed==2);
    q->kind=MC_ARM;q->action=ALIGN_SLOT;q->x=q->y=0;
    assert(recall_stop(q) && q->x==placed_t[0][0].x);
    need_align=1;g_visual_y.hold_ready=0;alignment_poll(23010);assert(!align_finished);
    g_visual_y.hold_ready=1;alignment_poll(23020);
    assert(align_finished==1 && work_hold && !view_ops.id && c_guard.hold_id==work_hold);
    /* A late vision attempt must brake and return to the original point. */
    stack_begin(q,24000);xy_started=1;work_hold=align_finished=0;
    alignment_poll(27000);assert(view_ops.stop && !xy_started && !align_finished);
    g_ops_nav.ack_id=view_ops.stop;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(view_service(27005));alignment_poll(27005);assert(view_ops.id && !align_finished);
    g_ops_nav.ack_id=view_ops.id;g_ops_nav.state=OPS_NAV_HOLDING;
    view_dx=.006f;alignment_poll(27010);assert(!align_finished);
    view_dx=0;alignment_poll(27020);assert(align_finished && work_hold);
    placed_t[0][0].color=1;assert(!recall_stop(q));
    puts("PASS stack search, one 3s deadline, hold reuse, STOP ACK, return, colour mismatch");
}
int main(void) {
    scan_tests();
    raw_tests();view_tests();
    settings=g_competition_config;
    const pi_ring_t ambiguous[]={{-90,-20},{30,-20}},far[]={{100,-20}},partial[]={{90,-20},{-30,-20}};
    assert(pi_link_partial_ring(ambiguous,2)==2 && pi_link_partial_ring(far,1)==1);
    assert(pi_link_partial_ring(partial,2)==1);
    begin(OBS_ROW,P_T_PLACE,0,1,100);
    frame.valid=1;frame.ring_count=3;
    frame.rings[0].dx=100;frame.rings[1].dx=-100;
    frame.age_ms=100;poll(150);assert(!sample.mask);
    frame.age_ms=0;poll(200);observe_poll(&g_mission.request,430);
    assert(dispatched && !survey.mask);poll(450);
    assert(!dispatched && survey.mask==7 && survey.point[0].dx==100 && survey.point[2].dx==-100);
    survey.mask=0; /* no W reference */
    begin(OBS_SLOT,P_T_PLACE,0,2,500);
    target=(pi_target_t){.task=PI_TASK_RING,.task_generation=4};
    view_ops.id=g_ops_nav.ack_id=g_ops_goal.request_id=20;g_ops_nav.state=OPS_NAV_HOLDING;
    diagnostic.single_id=1;diagnostic.tick=550;poll(550);poll(800);
    assert(view_ops.stop==21 && !c_search.id && !c_search.leg);
    g_ops_nav.ack_id=21;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(view_service(801));diagnostic.tick=801;poll(801);
    assert(c_search.id && fabsf(search_x-(settings.points[CP_T3].x-.15f))<.0001f);
    target.valid=1;poll(815);assert(c_search.stopping);
    g_ops_nav.ack_id=g_ops_goal.request_id;g_ops_nav.state=OPS_NAV_STOPPED;
    poll(830);assert(!dispatched && !c_search.id);
    begin(OBS_SLOT,P_T_PLACE,0,0,850);
    diagnostic.single_id=3;diagnostic.tick=900;target.valid=0;poll(900);poll(1100);
    assert(c_search.id && fabsf(search_x-(settings.points[CP_T1].x+.15f))<.0001f);
    target.valid=1;poll(1110);assert(c_search.stopping);
    g_ops_nav.ack_id=g_ops_goal.request_id;g_ops_nav.state=OPS_NAV_STOPPED;
    poll(1120);assert(!dispatched && !c_search.id);
    assert(view_ops.id && submissions==2);submissions=0;
    puts("PASS T1 -X, T3 +X, stop before XY without N survey");
    begin(OBS_SLOT,P_C_PLACE,0,2,500);
    target=(pi_target_t){.task=PI_TASK_RING,.valid=0,.task_generation=4,.dx=-185};
    diagnostic.single_id=3;diagnostic.tick=550;poll(550);poll(800);
    assert(dispatched && c_search.id && fabsf(search_y-1.05f)<.0001f);
    target.valid=1;poll(815);assert(dispatched && c_search.stopping);
    g_ops_nav.ack_id=g_ops_goal.request_id;g_ops_nav.state=OPS_NAV_STOPPED;
    poll(830);assert(!dispatched && !c_search.id);
    begin(OBS_SLOT,P_C_PLACE,0,0,850);
    diagnostic.single_id=1;diagnostic.tick=900;target.valid=0;poll(900);poll(1100);
    assert(c_search.id && fabsf(search_y-1.05f)<.0001f);
    poll(1350);assert(g_mission.state==M_FAILED && g_mission.raw_error==0x75008);
    begin(OBS_SLOT,P_C_PLACE,0,1,1400);
    diagnostic.single_id=0;diagnostic.tick=1420;poll(1420);poll(1630);
    assert(c_search.id && c_search.direction>0);
    diagnostic.single_id=3;diagnostic.tick=1650;poll(1650);
    assert(c_search.stopping && !competition_drive_permitted(1650));
    g_ops_nav.ack_id=g_ops_goal.request_id;g_ops_nav.state=OPS_NAV_STOPPED;
    poll(1660);assert(!c_search.id);
    begin(OBS_SLOT,P_C_PLACE,0,1,1500);
    diagnostic.single_id=0;diagnostic.tick=1550;poll(1550);
    for(unsigned i=0;i<8;i++) {
        diagnostic.tick=1800+i*400;poll(diagnostic.tick);
        assert(c_search.id && fabsf(search_y-(1.05f+(i%2?0:i%4?-.15f:.15f)))<.0001f);
        search_offset=search_y-1.05f;
        g_ops_nav.state=OPS_NAV_REACHED;poll(diagnostic.tick+100);
        assert(g_mission.state==M_RUNNING && !c_search.id);
    }
    diagnostic.tick=5000;poll(5000);
    assert(g_mission.state==M_FAILED && g_mission.error==ME_TARGET && g_mission.raw_error==0x75003);
    assert(submissions==1);submissions=0;
    puts("PASS C1 +Y, C3 -Y, STOP before XY, stale stop and two empty sweeps home");
    begin(OBS_SLOT,P_C_PLACE,0,2,800);
    view_ops.id=g_ops_nav.ack_id=g_ops_goal.request_id=60;g_ops_nav.state=OPS_NAV_HOLDING;
    target.valid=1;target.dx=-110;target.dy=-18;poll(850);assert(!dispatched && view_ops.id==60);
    g_mission.request.action=ALIGN_SLOT;
    selector_set=need_align=1;expected_pi_task=PI_TASK_RING;
    target.source_type=7;
    alignment_poll(860);assert(!xy_started && view_ops.stop==61);
    assert(!view_service(861));
    g_ops_nav.ack_id=61;g_ops_nav.state=OPS_NAV_STOPPED;assert(view_service(862));
    alignment_poll(862);assert(xy_started && xy_id && !align_finished && !view_ops.id);
    assert(c_guard.tracking);
    xy_stop=g_ops_nav.ack_id=ops_nav_stop();
    g_ops_nav.state=OPS_NAV_STOPPED;g_ops_pose.yaw_deg=4;
    alignment_poll(870);assert(work_hold && c_guard.hold_id==work_hold && !c_guard.tracking);
    g_ops_nav.ack_id=work_hold;g_ops_nav.state=OPS_NAV_HOLDING;
    target.last_rx_tick=880;target.dx=PI_GRIP_DX;target.dy=PI_GRIP_DY;
    alignment_poll(880);assert(!align_finished);
    g_ops_pose.yaw_deg=1.9f;
    diagnostic.empty=1;target.valid=0;alignment_poll(885);
    assert(!align_finished && work_hold && !competition_drive_permitted(885));
    diagnostic.empty=0;target.valid=1;target.last_rx_tick=890;
    alignment_poll(890);assert(align_finished==1);
    assert(submissions==1);submissions=0;
    g_ops_pose.yaw_deg=0;work_hold=xy_started=need_align=align_finished=0;
    puts("PASS same C ring frame starts XY, holds actual position and requires final yaw");
    begin(OBS_ROW,P_T_PLACE,0,1,1200);
    frame.ring_count=0;poll(1300);poll(2500);assert(dispatched && !survey.mask);
    frame.ring_count=1;frame.rings[0].dx=0;poll(2600);poll(2850);
    assert(!dispatched && survey.mask==2);
    begin(OBS_ROW,P_T_PLACE,1,1,3000);
    frame.ring_count=0;frame.block_count=3;
    g_mission.store_slot_by_color[1]=1;g_mission.store_slot_by_color[5]=2;g_mission.store_slot_by_color[6]=3;
    frame.blocks[0]=(pi_block_t){5,0,0};frame.blocks[1]=(pi_block_t){1,-100,0};
    frame.blocks[2]=(pi_block_t){6,100,0};poll(3100);poll(3350);assert(dispatched);
    frame.blocks[1].dx=100;frame.blocks[2].dx=-100;poll(3400);poll(3650);
    assert(!dispatched && survey.mask==7 && survey.point[0].dx==100 && survey.point[2].dx==-100);
    begin(OBS_SLOT,P_T_PLACE,1,0,3700);g_mission.request.color=1;
    target.dx=target.dy=0;target.task=PI_TASK_BLOCK;target.color=5;poll(3800);poll(4050);assert(dispatched);
    target.color=1;poll(4100);poll(4350);assert(!dispatched);
    /* Use the same bottom lock while still empty. No arm handoff on STOP
     * or hold ACK alone, or on a frame captured before the hold. */
    g_mission.request.action=ALIGN_SLOT;
    selector_set=need_align=1;expected_pi_task=PI_TASK_BLOCK;
    target.source_type=7;target.dx=-30;target.dy=-20;
    alignment_poll(4400);target.seq++;target.last_rx_tick=4750;alignment_poll(4750);
    assert(xy_started && xy_id && !align_finished);
    g_visual_xy.state=VISUAL_XY_REACHED;g_ops_goal.request_id=9;
    alignment_poll(4760);alignment_poll(4770);assert(xy_stop==9 && !work_hold);
    g_ops_nav.ack_id=9;g_ops_nav.state=OPS_NAV_STOPPED;alignment_poll(4780);
    assert(work_hold==10 && submissions==1 && !align_finished);
    g_ops_nav.ack_id=10;g_ops_nav.state=OPS_NAV_RUNNING;alignment_poll(4790);
    g_ops_nav.state=OPS_NAV_HOLDING;alignment_poll(4800);assert(!align_finished);
    target.last_rx_tick=5000;alignment_poll(5000);
    assert(align_finished==1 && submissions==1 && work_hold==10);
    target.valid=0;alignment_poll(5020);assert(align_finished==1 && work_hold==10);
    align_finished=0;alignment_poll(5040);assert(align_finished==2 && !work_hold);
    puts("PASS fresh bottom XY -> matched STOP -> OPS hold -> transfer, lost lock before transfer retries");
    begin(OBS_ROW,P_T_PLACE,1,1,5500);
    frame.block_count=1;frame.blocks[0]=(pi_block_t){1,-140,-20};
    poll(5600);poll(5900);poll(6200);poll(6500);poll(6700);assert(!dispatched && survey.mask==1);
    begin(OBS_SLOT,P_T_PLACE,1,0,6800);g_mission.request.color=1;
    target.valid=1;target.dx=-140;poll(6900);poll(7200);assert(dispatched);
    target.dx=-30;poll(7300);poll(7600);assert(!dispatched);
    begin(OBS_ROW,P_T_PLACE,0,1,7800);frame.block_count=0;poll(17800);
    assert(g_mission.state==M_FAILED && g_mission.raw_error==0x75002);
    puts("PASS empty-hand survey: fresh frames, partial row, direct C lock, T projection, conflicting bases, zero-ring timeout");
    stack_tests();
}
