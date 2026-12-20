/* Reuse the Task06 CAN and encoder fixture, replace only external Task04 services. */
#define main arm_fixture_main
#include "arm.c"
#undef main
volatile ops_nav_pose_t g_ops_pose;
volatile ops_nav_command_t g_ops_goal;
volatile ops_nav_debug_t g_ops_nav;
static uint32_t work_hold;
static uint32_t xy_stop,hold_at,xy_wait_at,request_watch_at;
static uint8_t selector_set,online=1;
static struct {uint8_t mask;} sample;
static void reset_selector(const mission_request_t *q) {assert(q->kind==MC_OBSERVE);selector_set=1;}
static void field_pose(float *x,float *y) {*x=g_ops_pose.x_m;*y=g_ops_pose.y_m;}
static float field_heading(void) {return g_ops_pose.yaw_deg;}
static void visual_xy_runtime_cancel(void) {xy_started=0;}
uint8_t pi_link_heartbeat_online(void) {return online;}
uint32_t ops_nav_stop(void) {return ++g_ops_goal.request_id;}
static uint32_t station_hold(const mission_request_t *q) {
    assert(recovery.safe && g_ops_nav.state==OPS_NAV_STOPPED);
    g_ops_pose.x_m=q->x;g_ops_pose.y_m=q->y;return ++g_ops_goal.request_id;
}
#include "route_actual.inc"
static void fault(mission_error_t e,uint32_t raw,uint32_t now);
#include "station_recovery.inc"
static void fault(mission_error_t e,uint32_t raw,uint32_t now) {
    if(!retry_station(e,raw,now)) {g_mission.state=M_FAILED;g_mission.raw_error=raw;}
}
static void init_request(uint8_t kind,uint8_t action) {
    memset((void *)&recovery,0,sizeof(recovery));
    memset(&g_mission,0,sizeof(g_mission));
    g_mission.state=M_RUNNING;g_mission.awaiting=1;g_mission.pc=1;
    g_mission.phase=P_C_PLACE;g_mission.request=(mission_request_t){.id=23,.kind=kind,
        .action=action,.phase=P_C_PLACE,.x=.1f,.y=.2f};
    g_ops_pose.valid=1;g_ops_pose.x_m=.16f;g_ops_pose.y_m=.2f;
    g_ops_pose.yaw_deg=0;need_align=align_finished=0;
}
static void resume(mission_error_t e,unsigned code,unsigned t) {
    char rows[8][22];
    fault(e,code,t);
    assert(recovery.nav.code==code && g_mission.state==M_RUNNING);
    assert(recovery_oled(rows,t) && strstr(rows[0],"PAUSE"));
    uint8_t offset=c_guard.returning;
    if(offset) {
        test_clock=t;
        assert(competition_format_oled(rows) && strstr(rows[2],"XY RETURN"));
        assert(strstr(rows[3],"310/250") && strstr(rows[4],"WAIT SAFE"));
    }
    assert(recovery_service(t+20) && !recovery.moving);
    g_ops_nav.ack_id=recovery.goal;g_ops_nav.state=OPS_NAV_STOPPED;
    assert(recovery_service(t+100) && !recovery.moving);
    recovery.safe=1;
    assert(recovery_service(t+120) && recovery.moving);
    if(offset) assert(competition_format_oled(rows) && strstr(rows[4],"RETURN TO STATION"));
    g_ops_nav.ack_id=recovery.goal;g_ops_nav.state=OPS_NAV_HOLDING;
    assert(!recovery_service(t+400) && !recovery.nav.code);
    assert(recovery_oled(rows,t+401) && strstr(rows[0],"RESUME"));
    if(offset) {
        test_clock=t+401;
        assert(competition_format_oled(rows) && strstr(rows[4],"REACQUIRE"));
    }
    assert(g_mission.request.id==23 && g_mission.pc==1 && !g_mission.picks && !g_mission.places);
}
int main(void) {
    settings=g_competition_config;
    for(unsigned c=VIEW_X;c<=VIEW_YAW;c++) {
        init_request(MC_OBSERVE,OBS_SLOT);
        resume(ME_NAV,c,100);assert(selector_set && view_ops.id);
    }
    init_request(MC_OBSERVE,OBS_SLOT);c_search.leg=8;
    resume(ME_TARGET,0x75003,100);assert(!c_search.leg);
    resume(ME_TARGET,0x75003,600);
    fault(ME_TARGET,0x75003,1100);assert(g_mission.state==M_FAILED);
    init_request(MC_NAV,0);g_mission.request.slot=CP_C1;
    c_guard.hold_id=work_hold=4;c_guard.phase=P_C_PLACE;c_guard.item=1;
    c_guard.hold_x=.1f;c_guard.hold_y=.2f;
    resume(ME_CONFIG,0x74005,100);assert(recovery.reissue);
    init_request(MC_ARM,TAKE);work_hold=c_guard.hold_id=5;
    window_fault.reason="HOLD DRIFT";resume(ME_NAV,0x74008,100);
    assert(work_hold && work_hold==c_guard.hold_id && !recovery.reissue);
    window_fault.reason="WRONG ITEM";fault(ME_NAV,0x74008,600);assert(g_mission.state==M_FAILED);
    const unsigned codes[]={0x81023,0x81025,0x73009};
    for(unsigned i=0;i<3;i++) {
        init_request(MC_ARM,ALIGN_SLOT);need_align=1;
        g_mission.program[0]=g_mission.request;g_mission.program[0].kind=MC_OBSERVE;
        g_mission.program[0].action=OBS_SLOT;
        g_mission.request.x=g_mission.request.y=0;
        resume(i==2?ME_TARGET:ME_ARM,codes[i],100);
        assert(align_finished==2 && recovery.x==.1f && recovery.y==.2f);
    }
    init_request(MC_ARM,ALIGN_SLOT);need_align=1;
    g_mission.program[0]=g_mission.request;g_mission.program[0].kind=MC_OBSERVE;
    g_mission.program[0].action=OBS_SLOT;g_mission.request.x=g_mission.request.y=0;
    window_fault.reason="XY OFFSET";window_fault.offset=.31f;
    work_hold=0;request_watch_at=17;
    for(unsigned i=0;i<3;i++) {
        c_guard.tracking=c_guard.origin_valid=xy_started=1;align_finished=0;
        g_ops_pose.x_m=.41f;g_ops_pose.y_m=.2f;
        resume(ME_NAV,0x74008,1000+500*i);
        assert(view_ops.id && !work_hold && align_finished==2 && !selector_set);
        assert(!c_guard.tracking && !c_guard.origin_valid && !c_guard.returning);
        assert(c_guard.returns==i+1 && request_watch_at==17);
    }
    init_request(MC_ARM,PICK_C);need_align=1;
    g_mission.phase=g_mission.request.phase=P_C_PICK;
    c_guard.tracking=xy_started=1;g_ops_pose.x_m=.55f;
    resume(ME_NAV,0x74008,3000);
    assert(align_finished==2 && recovery.x==.1f && recovery.y==.2f);
    init_request(MC_ARM,ALIGN_SLOT);need_align=1;
    g_mission.phase=g_mission.request.phase=P_T_PLACE;
    g_mission.batch=g_mission.request.batch=1;g_mission.colors[1][0]=3;
    g_mission.store_slot_by_color[3]=1;
    placed_t[0][0]=(placement_t){.x=.2f,.y=.22f,.valid=1,.color=3};
    g_mission.program[0]=g_mission.request;g_mission.program[0].kind=MC_OBSERVE;
    g_mission.program[0].action=OBS_SLOT;
    c_guard.tracking=xy_started=stack_watch.active=1;stack_watch.elapsed=3000;
    g_ops_pose.x_m=.58f;
    resume(ME_NAV,0x74008,4000);
    assert(align_finished==2 && recovery.x==.2f && recovery.y==.22f);
    assert(stack_watch.start==4400 && !stack_watch.elapsed && !stack_watch.memory);
    stack_watch.active=0;
    init_request(MC_ARM,PICK_C);need_align=1;g_ops_pose.valid=0;c_guard.tracking=1;
    fault(ME_NAV,0x74008,5000);assert(g_mission.state==M_FAILED && !recovery.moving);
    puts("PASS XY displacement returns to station, fresh observation, no ledger advance");
    init_request(MC_OBSERVE,OBS_SLOT);online=0;
    fault(ME_TARGET,0x75003,100);assert(g_mission.state==M_FAILED);online=1;
    init_request(MC_OBSERVE,OBS_SLOT);
    fault(ME_TARGET,0x75003,100);recovery_service(600);assert(g_mission.state==M_FAILED);
    init_request(MC_ARM,STOW);rack.active=1;rack.state=R_PARK;
    id6_status(100,5);id6_status(200,5);
    assert(!stall_recovery(rack_bad(200),200) && recovery.arm.code==R_STALL);
    id6_status(250,1);assert(!stall_recovery(rack_bad(250),250));
    id6_status(349,1);assert(!stall_recovery(rack_bad(349),349) && recovery.arm.code);
    id6_status(350,1);assert(!stall_recovery(rack_bad(350),350) && !recovery.arm.code && !rack_bad(350));
    id6_status(400,5);id6_status(500,5);assert(!stall_recovery(rack_bad(500),500));
    id6_status(510,13);id6_status(520,1);assert(stall_recovery(rack_bad(520),520)==R_STALL);
    assert(!clears && !closes && !opens);
    init_request(MC_ARM,STOW);rack_flags=0;
    id6_status(600,5);id6_status(700,5);assert(!stall_recovery(rack_bad(700),700));
    id6_status(710,0);assert(stall_recovery(rack_bad(710),710)==R_DISABLED);
    init_request(MC_ARM,STOW);rack_flags=0;
    id6_status(800,5);id6_status(900,5);assert(!stall_recovery(rack_bad(900),900));
    test_clock=1000;assert(stall_recovery(rack_bad(1000),1000)==R_POS_LOST);
    for(unsigned t=1100;t<2900;t+=200) {
        id6_status(t,5);assert(!stall_recovery(rack_bad(t),t));
    }
    id6_status(2900,5);assert(stall_recovery(rack_bad(2900),2900)==R_STALL);
    init_request(MC_ARM,PICK_RAW);aq.id=23;rack.state=R_TRACK;
    moto_info_t gm={0};dwell.following=1;rack.running=1;
    assert(raw_retry(0x81039,3000,&gm) && rack_stops==1);
    raw_aim=(raw_aim_t){23,3010,0,0,1,1,1,0};
    assert(!rack_step(3010,&gm) && recovery.skip_color==1);
    test_clock=3020;feedback[1].pos_tick=feedback[1].vel_tick=3020;
    raw_aim.color=2;raw_aim.capture=3020;
    assert(!rack_step(3020,&gm) && !recovery.skip_color && !recovery.arm.code);
    init_request(MC_ARM,STOW);competition_arm_init();
    lift_ref.valid=initialized=idle_pose=1;gm_epoch=1;idle_angle=angle=210;
    idle_lift=settings.clearance_lift_deg;raw_lift=idle_lift-4.f;arm_box.action=STOW;
    step();assert(recovery.arm.code==0x81013 && lift_moves==1);
    for(int i=0;i<12;i++) step();
    assert(!recovery.arm.code && lift_moves==1 && !closes && !opens);
    init_request(MC_OBSERVE,OBS_SLOT);
    rack.active=1;rack.state=R_PARK;rack_flags=0;
    id6_status(task04_tick,1);
    fault(ME_TARGET,0x75003,task04_tick);
    assert(!recovery.safe);
    raw_lift=idle_lift-30.f;step();assert(!recovery.safe);
    raw_lift=idle_lift;step();assert(recovery.safe && !closes && !opens);
    puts("PASS recovery: bounded station retries, clearance, stop ACK, unchanged ledger, ID6 stall/protect, next color, idle drift");
    return 0;
}
