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
static uint32_t xy_stop,work_hold,hold_at,xy_id,source_stable_at;
static uint16_t stable_seq;
static int16_t stable_dx,stable_dy;
static uint8_t need_align,align_finished,expected_pi_task,xy_started,source_stable;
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
uint8_t pi_link_block_paused(void) {return 0;}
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
static float search_offset;
static void field_pose(float *x,float *y) {*x=g_mission.request.x;*y=g_mission.request.y+search_offset;}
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
static void raw_frame(uint32_t now,float x,int dx,int dy,unsigned color) {
    g_ops_pose.valid=1;g_ops_pose.rx_tick=now;g_ops_pose.x_m=x;
    target=(pi_target_t){.valid=1,.source_type=7,.task=PI_TASK_BLOCK,.task_generation=4,.seq=now,
        .last_rx_tick=now,.dx=dx+PI_GRIP_DX,.dy=dy+PI_GRIP_DY,.color=color};
    alignment_poll(now);
}
static void raw_tests(void) {
    raw_point_t a={{0,0,0,0},0,0,0}, b=a;
    b.pose.x=.005f;b.dx=-12;assert(!raw_moving(&a,&b,10));
    b.dy=11;assert(raw_moving(&a,&b,10));b.dy=0;b.dx=12;assert(raw_moving(&a,&b,10));
    b=a;b.pose.y=-.005f;b.dy=-8;assert(!raw_moving(&a,&b,10));
    b=a;b.pose.yaw=1.5707963f;a.dx=100;b.dy=-100;assert(!raw_moving(&a,&b,10));
    g_mission.request=(mission_request_t){.id=9,.kind=MC_ARM,.action=PICK_RAW,.color=5,.item=1};
    {
        mission_request_t q=g_mission.request;
        assert(raw_block_session(&q,10) && !block_requests);
        need_align=1;active=PI_TASK_BLOCK;
        assert(raw_block_session(&q,20) && block_requests==1 && !pi_bound);
        assert(raw_block_session(&q,30) && block_requests==1);
        pi_bound=1;publish_raw_view(&q);assert(!strcmp(raw_view.stage,"NO LOC"));
        frame.received=1;publish_raw_view(&q);assert(!strcmp(raw_view.stage,"STALE LOC"));
        assert(raw_block_session(&q,2000) && block_requests==1);
        frame.valid=1;publish_raw_view(&q);assert(!strcmp(raw_view.stage,"EMPTY FRAME"));
        assert(raw_block_session(&q,3499) && block_requests==1);
        assert(raw_block_session(&q,3500) && block_requests==2 && !pi_bound);
        pi_bound=1;frame.block_count=1;frame.blocks[0].color=q.color;
        assert(raw_block_session(&q,5500) && block_requests==2);
        frame.blocks[0].color=1;xy_started=1;
        assert(raw_block_session(&q,7500) && block_requests==2);
        xy_started=0;
        assert(raw_block_session(&q,9000) && block_requests==3);
        pi_bound=1;q.id++;
        assert(raw_block_session(&q,9010) && block_requests==4);
        frame=(pi_localization_t){0};pi_bound=1;raw_last=NULL;
        puts("PASS raw BLOCK after lift, empty/colour rescan, no restart during motion, new item");
    }
    expected_pi_task=PI_TASK_BLOCK;selector_set=need_align=1;xy_wait_at=10;
    raw_frame(100,0,40,0,1);raw_frame(450,0,40,0,1);assert(!xy_started);
    active=PI_TASK_BLOCK;
    frame.valid=1;frame.block_count=1;
    frame.blocks[0]=(pi_block_t){.color=1,.dx=PI_GRIP_DX+30,.dy=PI_GRIP_DY};
    publish_raw_view(&g_mission.request);
    assert(!strcmp(raw_view.stage,"WAIT COLOR") && raw_view.dx==30 && !raw_view.match_ok);
    frame.blocks[0].color=5;frame.blocks[0].dx=PI_GRIP_DX+120;
    publish_raw_view(&g_mission.request);
    assert(!strcmp(raw_view.stage,"WAIT FRAME") && !raw_view.match_ok);
    frame.block_count=2;frame.blocks[1]=frame.blocks[0];
    publish_raw_view(&g_mission.request);
    assert(!strcmp(raw_view.stage,"EQUAL DIST") && !raw_view.match_ok);
    frame=(pi_localization_t){0};
    raw_frame(500,0,40,0,5);assert(xy_started && !align_finished);
    raw_frame(700,0,44,0,5);assert(xy_started && !align_finished);
    publish_raw_view(&g_mission.request);
    assert(raw_view.want==5 && raw_view.seen==5 && raw_view.match_ok && raw_view.dx==44);
    raw_frame(800,0,40,0,5);assert(xy_started);
    g_visual_xy.state=VISUAL_XY_RUNNING;
    raw_frame(820,0,40,0,5);raw_frame(900,.004f,32,0,5);assert(!align_finished);
    /* Delayed frame must use its old pose even if the chassis has stopped. */
    g_ops_pose.x_m=.008f;g_ops_pose.rx_tick=950;target.last_rx_tick=950;target.age_ms=50;
    alignment_poll(950);assert(!align_finished);
    g_mission.state=M_RUNNING;
    for(unsigned ms=980;ms<=1160;ms+=20) {
        task06_tick=ms;
        raw_frame(ms,.008f,24,0,5);
        assert(competition_drive_permitted(ms) && xy_id==1 && !cancels);
    }
    assert(!competition_drive_permitted(1210)); /* stale Task06 */
    task06_tick=1200;
    raw_frame(1200,.008f,24,12,5);assert(align_finished==2 && cancels==1);
    assert(g_mission.request.id==9 && g_mission.request.item==1 && !g_mission.picks);
    xy_started=align_finished=source_stable=0;xy_wait_at=1200;g_visual_xy.state=VISUAL_XY_OFF;
    raw_frame(1250,.008f,24,0,2);raw_frame(1350,.008f,24,0,5);raw_frame(1550,.008f,24,0,5);
    assert(xy_started);raw_frame(1650,.008f,24,0,5);assert(xy_started && xy_id==2);
    raw_frame(1700,.008f,24,0,1);assert(align_finished==2 && cancels==2);
    xy_started=align_finished=source_stable=0;xy_wait_at=1700;
    /* Video case: already aligned at -6,+6. Live OPS is valid, but no
     * historical pose falls within 40 ms of the camera capture. */
    raw_count=0;g_ops_pose.rx_tick=1890;
    target=(pi_target_t){.valid=1,.source_type=7,.task=PI_TASK_BLOCK,.task_generation=4,
        .seq=1,.last_rx_tick=1890,.age_ms=100,.dx=PI_GRIP_DX-6,.dy=PI_GRIP_DY+6,.color=5};
    alignment_poll(1890);assert(xy_started && !align_finished);
    g_ops_pose.rx_tick=2050;target.last_rx_tick=2050;target.seq++;
    alignment_poll(2050);assert(!align_finished);
    g_visual_xy.state=VISUAL_XY_REACHED;g_ops_goal.request_id=7;
    raw_frame(2060,.008f,0,0,5);assert(xy_stop==7);
    g_ops_nav.ack_id=7;g_ops_nav.state=OPS_NAV_STOPPED;alignment_poll(2070);
    g_ops_nav.ack_id=8;g_ops_nav.state=OPS_NAV_HOLDING;
    alignment_poll(2080);assert(!source_stable); /* sample before STOP */
    raw_frame(2130,.008f,0,0,5);assert(work_hold==8 && source_stable && !align_finished);
    raw_frame(2260,.008f,0,0,5);assert(work_hold && !align_finished);
    raw_frame(2350,.008f,-6,6,5);assert(!align_finished && source_stable_at==2350);
    g_ops_pose.rx_tick=2499;alignment_poll(2499);assert(raw_watch.last==2350);
    target.age_ms=100;target.last_rx_tick=2599;target.seq++;
    g_ops_pose.rx_tick=2599;raw_count=0;alignment_poll(2599);assert(!align_finished);
    publish_raw_view(&g_mission.request);assert(raw_view.stable_ms==149);
    target.last_rx_tick=2600;alignment_poll(2600);assert(!align_finished); /* same sequence */
    target.seq++;alignment_poll(2600);assert(align_finished==1 && work_hold==8);
    target.valid=0;alignment_poll(2760);assert(align_finished==1 && work_hold==8);
    align_finished=0;raw_frame(2800,.008f,18,0,5);
    assert(!work_hold && align_finished==2 && g_ops_goal.request_id==9);
    xy_started=align_finished=0;filter_wait=1;
    raw_frame(3000,0,-33,-8,5);publish_raw_view(&g_mission.request);
    assert(!xy_started && !resets && raw_view.match_ok && !strcmp(raw_view.stage,"WAIT FRAME"));
    filter_wait=0;raw_frame(3050,0,-33,-8,5);assert(xy_started);
    g_visual_xy.state=VISUAL_XY_WAIT_LINK;
    lost=1;target.valid=0;alignment_poll(3060);alignment_poll(3070);
    assert(!xy_started && !align_finished && resets==1 && !strcmp(raw_last,"LOCK"));
    raw_frame(3100,0,-33,-7,5);assert(xy_started);
    g_visual_xy.state=VISUAL_XY_WAIT_HOLD;publish_raw_view(&g_mission.request);
    assert(!strcmp(raw_view.stage,"WAIT GM HOLD") && !strcmp(raw_view.last,"LOCK"));
    filter_wait=1;raw_frame(3150,0,-33,-8,5);
    assert(!xy_started && !align_finished && resets==1 && !strcmp(raw_last,"FILTER"));
    filter_wait=0;raw_frame(3200,0,-33,-8,5);assert(xy_started);
    g_visual_xy.state=VISUAL_XY_RUNNING;lost=1;target.valid=0;alignment_poll(3210);
    assert(align_finished==2 && resets==1);lost=0;
    /* An empty Pi observation just before the 150 ms threshold must
     * not release the lift, even with zero pixel error on prior frames. */
    align_finished=source_stable=0;hold_at=3220;
    g_ops_nav.state=OPS_NAV_HOLDING;work_hold=g_ops_nav.ack_id=g_ops_goal.request_id;
    raw_frame(3380,0,0,0,5);raw_frame(3529,0,0,0,5);
    assert(work_hold && source_stable && !align_finished && raw_watch.last-source_stable_at==149);
    frame=(pi_localization_t){.received=1,.valid=1};target.valid=0;lost=1;
    target.last_rx_tick=3530;alignment_poll(3530);
    assert(work_hold && source_stable && !align_finished && raw_watch.empty);
    publish_raw_view(&g_mission.request);
    assert(!strcmp(raw_view.stage,"EMPTY PAUSE") && raw_view.stable_ms==149);
    target.last_rx_tick=3620;alignment_poll(3620);assert(!align_finished);
    raw_frame(3680,0,5,-5,5);
    assert(work_hold && !align_finished && !raw_watch.empty && raw_watch.last-source_stable_at==149);
    raw_frame(3681,0,5,-5,5);assert(align_finished==1);
    align_finished=source_stable=0;
    raw_frame(3700,0,0,0,5);raw_frame(3950,0,6,0,5);
    assert(source_stable_at==3950 && !align_finished);
    target.valid=0;target.last_rx_tick=3960;alignment_poll(3960);
    target.last_rx_tick=4100;alignment_poll(4100);
    alignment_poll(4110);assert(work_hold && !align_finished);
    alignment_poll(4111);assert(!work_hold && !source_stable && align_finished==2);
    align_finished=0;work_hold=g_ops_nav.ack_id=g_ops_goal.request_id;
    raw_frame(4200,0,0,0,5);target.valid=0;target.last_rx_tick=4210;alignment_poll(4210);
    raw_frame(4250,0,10,0,5);assert(!work_hold && align_finished==2);
    align_finished=0;work_hold=g_ops_nav.ack_id=g_ops_goal.request_id;
    raw_frame(4300,0,0,0,5);raw_frame(4310,0,0,0,1);assert(!work_hold && align_finished==2);
    align_finished=0;work_hold=g_ops_nav.ack_id=g_ops_goal.request_id;
    raw_frame(4400,0,0,0,5);target.valid=0;target.last_rx_tick=4410;alignment_poll(4410);
    raw_frame(4561,0,0,0,5);assert(!work_hold && align_finished==2);
    align_finished=0;xy_stop=g_ops_nav.ack_id=g_ops_goal.request_id;
    g_ops_nav.state=OPS_NAV_STOPPED;target.valid=0;target.last_rx_tick=4600;
    alignment_poll(4600);assert(work_hold && !xy_stop && raw_watch.empty);
    raw_frame(4660,0,0,0,5);assert(!raw_watch.empty && !source_stable);
    g_ops_nav.ack_id=work_hold;g_ops_nav.state=OPS_NAV_HOLDING;
    raw_frame(4850,0,0,0,5);assert(source_stable && source_stable_at==4850);
    frame.valid=0;target.valid=0;alignment_poll(4860);assert(!work_hold && align_finished==2);
    puts("PASS empty pause at 149ms, 150/151ms, 5/6px, departure, stale and wrong colour");
    submissions=0;g_visual_xy.state=VISUAL_XY_OFF;
    xy_started=need_align=align_finished=source_stable=0;xy_wait_at=0;
    memset(&target,0,sizeof(target));memset(&g_mission,0,sizeof(g_mission));
    puts("PASS raw wait/retry, forward/side/yaw compensation, delayed frames, continuous XY and departure");
}
int main(void) {
    scan_tests();
    raw_tests();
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
    diagnostic.single_id=1;diagnostic.tick=550;poll(550);poll(800);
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
    puts("PASS C1 +Y, C3 -Y, STOP before XY, stale stop and two empty sweeps home");
    begin(OBS_SLOT,P_C_PLACE,0,2,800);
    target.valid=1;target.dx=-110;target.dy=-18;poll(850);assert(!dispatched);
    g_mission.request.action=ALIGN_SLOT;
    selector_set=need_align=1;expected_pi_task=PI_TASK_RING;
    target.source_type=7;
    alignment_poll(860);assert(xy_started && xy_id && !align_finished);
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
}
