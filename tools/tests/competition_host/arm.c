/* Task06 state machine with synthetic encoder and moving-camera feedback only. */
#include "competition.h"
#include "ops_navigation.h"
#include "robot_control_config.h"
#include "id6_relative.h"
#include "competition_config.h"
#include <assert.h>
#include <stdbool.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t test_clock;
static uint32_t g_chassis_can_tx_drop_count;
static struct {uint32_t arbitration,error,timeout,unknown,last_failed_id,last_failed_cmd;} g_id5_tx;
typedef struct { unsigned Instance; } CAN_HandleTypeDef;
typedef struct { unsigned IDE,RTR,ExtId,DLC; } CAN_RxHeaderTypeDef;
enum { CAN1=1, CAN_ID_EXT=4, CAN_RTR_DATA=0 };
#define HAL_GetTick() test_clock
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
#define vTaskSuspendAll()
#define xTaskResumeAll() 0
static unsigned stops,closes,opens,enables,rack_stops,rack_moves,rack_speed;
static unsigned clears,reenables;
static struct {uint32_t ok;} g_id6_tx;
static unsigned fd_parts=2;
static float last_rpm;
static unsigned last_dir;
static float rack_pos=12.0f,slot_rpm;
static uint8_t delay_slot_ack;
#define X_V2_Modify_Ctrl_Mode(addr,save,mode) assert((addr)==6 && !(save) && (mode))
#define X_V2_Modify_FOC_mA(addr,save,ma) assert((addr)==6 && !(save) && (ma)==6000)
#define X_V2_Origin_Interrupt(addr) ((void)0)
#define X_V2_Reset_Clog_Pro(addr) do {assert((addr)==6);clears++;} while(0)
#define X_V2_Origin_Modify_Params(addr,sv,mode,dir,rpm,ms,sl,ma,t,pot) assert((addr)==6 && (mode)==2 && !(dir) && (ma)==800)
#define X_V2_Origin_Trigger_Return(addr,mode,sync) assert((addr)==6 && (mode)==2)
#define X_V2_Vel_LC_Control(addr,dir,acc,rpm,sync,ma) do {assert((addr)==6 && (rpm)<=24 && (ma)==6000);last_rpm=(rpm);last_dir=(dir);rack_speed++;} while(0)
#define gimbal_track_angle(a) (angle=(a))

static int pwm_ok=1;
#define X_V2_Stop_Now(addr,...) do {if((addr)==6U) rack_stops++;else stops++;} while(0)
#define X_V2_En_Control(addr,...) do {if((addr)==5U) enables++;else reenables++;} while(0)
enum { S_FLAG=0x3a, S_OFLAG=0x3b, S_CPOS=0x36, S_VEL=0x35 };
static unsigned reads,status_reads;
static void X_V2_Read_Sys_Params(unsigned addr,unsigned query) {
    if(addr==6U) {if(query==S_FLAG) status_reads++;return;}
    assert(addr==5U && query==(reads%2?S_VEL:S_CPOS));
    reads++;
}
static float raw_lift=-242.3f;
static unsigned lift_moves,fail_move;
static void move_fake(unsigned addr,unsigned dir,float deg) {
    assert(addr==5U);lift_moves++;
    if(fail_move) {
        g_chassis_can_tx_drop_count++;
        g_id5_tx.last_failed_id=0x501;g_id5_tx.last_failed_cmd=0xFD;
        return;
    }
    raw_lift+=dir?-deg:deg;
}
#define X_V2_Traj_Pos_Control(addr,dir,acc,dec,rpm,deg,ref,sync) do { if((addr)==6U) { \
    assert((ref)==1U && (acc)==300U && (rpm)==30.f && !(dir)); \
    g_id6_tx.ok+=fd_parts;rack_pos=-(deg);rack_moves++; } else { assert((rpm)==CPI_ID5_TEST_RPM); move_fake(addr,dir,deg); } } while(0)
#define visual_y_align_init()
#define visual_y_align_release()
#define visual_y_chassis_hold(v) (*(v)=42,1)
#define competition_config_error() 0
typedef struct {uint16_t rotor_angle;int16_t rotor_speed;} moto_info_t;
static struct {int hold_owned;} g_visual_y;
static competition_config_t settings;
static const competition_config_t *cfg(void) {return &settings;}
static float angle=210, commands[8];
typedef struct {uint32_t ok,arbitration,error,unknown;} gm_tx_stats_t;
static gm_tx_stats_t g_gm_tx={723,13,2,1};
static uint16_t g_6020_tx_drop_count=3;
static int n, grip, reached=1;
static void gimbal_stop(void) {angle=-1;}
static int directions[8];
static void gimbal_goto_angle(float a) {assert(n<8);directions[n]=0;commands[n++]=angle=a;}
static void gimbal_goto_via_zero(float a,uint8_t increasing) {
    gimbal_goto_angle(a);directions[n-1]=increasing?1:-1;
}
static int gm6020_get_feedback(moto_info_t *m,uint32_t *e) {
    m->rotor_angle=(uint16_t)(angle*8192/360);m->rotor_speed=0;*e=1;return 1;
}
#define gimbal_is_target_reached(a,b) reached
static int gimbal_update(int a,int b) {assert(angle>=0);return 42;}
static uint32_t grip_at;
static void SG90_SetAngle(int a);
static int SG90_StartAtAngle(int a) {
    assert(a==settings.grip_open_deg && !enables && !n);
    opens++;SG90_SetAngle(a);return pwm_ok;
}
static uint8_t xy_started;
#include "arm_actual.inc"
static pi_c_ring_debug_t ring_page={.reason="SLOT ORDER",.count=2,.has_point=1,.dx=-80,.dy=2};
void pi_link_get_c_ring_debug(pi_c_ring_debug_t *v) {
    *v=ring_page;
}
static void poll_and_query(uint32_t now) {
    unsigned before=reads;
    competition_arm_poll(now);
    assert(reads==before);
    competition_arm_query_id5(now);
}
void pi_link_get_raw_target(pi_target_t *t) {
    (void)t;assert(0 && "Task06 must not query vision after alignment");
}
static void SG90_SetAngle(int a) {grip=a;grip_at=task04_tick;if(a==settings.grip_close_deg) closes++;}
static void step(void) {
    task04_tick+=20;test_clock=task04_tick;
    {
        axis_feedback_t a={0};a.pos_seen=a.vel_seen=1;a.frames=a.vel_tick=a.pos_tick=task04_tick;
        a.pos=raw_lift;
        feedback[0]=a;
        a.pos=rack_pos;a.rpm=slot_rpm;feedback[1]=a;
        if(rack.state>=R_MOVE && test_clock-rack_status_at>=80U) {
            CAN_HandleTypeDef bus={CAN1};
            CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600U,3};
            uint8_t d[8]={0x3a,1,0x6b};
            competition_can_feedback(&bus,&h,d);
        }
    }
    if(rack_fd_wait && !rack_fd_reply && !delay_slot_ack) {
        CAN_HandleTypeDef bus={CAN1};
        CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600U,3};
        uint8_t d[8]={0xfd,2,0x6b};
        competition_can_feedback(&bus,&h,d);
    }
    arm_state_t previous=ast;
    int v=competition_arm_poll(task04_tick);
    if((previous==A_GRIP || previous==A_STOWED) && ast!=previous)
        assert(task04_tick-grip_at>=CPI_ID5_GRIP_WAIT_MS);
    assert(!arm_fault);
    if(arm_box.action==ARM_HOME && !n) assert(v==0);
    else assert(v==42);
}
static void see(unsigned color,int dx,int dy,unsigned count) {
    for(unsigned i=0;i<count;i++) {
        raw_aim=(raw_aim_t){aq.id,test_clock+1,dx,dy,1,color,(uint16_t)(test_clock+1),0};
        step();
    }
}
mission_t g_mission;
static void startup_oled_test(void) {
    char rows[8][22];
    g_mission.state=M_RUNNING;g_mission.awaiting=1;
    g_mission.request.phase=P_C_PLACE;g_mission.request.action=OBS_SLOT;
    assert(competition_format_oled(rows) && strstr(rows[0],"WANT:1"));
    assert(strstr(rows[1],"SEEN:2") && strstr(rows[2],"DX:-80 DY:+2"));
    g_mission.state=M_FAILED;g_mission.error=ME_TARGET;g_mission.raw_error=0x75003U;
    assert(competition_format_oled(rows) && strstr(rows[3],"SLOT ORDER"));
    assert(strstr(rows[7],"ERR:9 RAW:00075003"));
    g_mission.error=ME_NAV;g_mission.raw_error=VIEW_Y;
    view_diag=(view_diag_t){.why="Y LIMIT",.dy=-.051f,.ly=.05f,.da=-3.2f,.la=5};
    assert(competition_format_oled(rows) && strstr(rows[0],"Y LIMIT"));
    assert(strstr(rows[3],"DY:-51 /50 mm") && strstr(rows[4],"D:-32") && strstr(rows[7],"00075012"));
    g_mission.error=ME_ARM;g_mission.raw_error=0x81023;
    assert(competition_format_oled(rows) && strstr(rows[3],"GM HOLD TIMEOUT"));
    g_mission.raw_error=0x81025;
    assert(competition_format_oled(rows) && strstr(rows[3],"ALIGN TIMEOUT"));
    g_mission.state=M_RUNNING;c_search.direction=-1;c_search.leg=5;c_search.offset_mm=-72;
    assert(competition_format_oled(rows) && strstr(rows[4],"SEARCH:-Y R:2/2") && strstr(rows[5],"-72mm"));
    memset(&c_search,0,sizeof(c_search));
    test_clock=120;ring_page=(pi_c_ring_debug_t){.empty=1,.empty_at=20,.locked=1,.reason="EMPTY FRAME"};
    assert(competition_format_oled(rows) && strstr(rows[3],"EMPTY FRAME") && strstr(rows[5],"PAUSE"));
    assert(strstr(rows[6],"100/150ms") && strstr(rows[2],"DX:--"));
    ring_page=(pi_c_ring_debug_t){.reason="ID UNKNOWN",.last_loss="CENTER JUMP"};
    assert(competition_format_oled(rows) && strstr(rows[3],"ID UNKNOWN") && strstr(rows[6],"CENTER JUMP"));
    g_mission.state=M_FAILED;g_mission.raw_error=0x74008U;
    window_fault.reason="XY TRAVEL";window_fault.travel=.253f;window_fault.heading_error=-3.2f;
    assert(competition_format_oled(rows) && strstr(rows[0],"XY TRAVEL"));
    assert(strstr(rows[1],"00074008") && strstr(rows[4],"ERR:-32") && strstr(rows[6],"253/250"));
    memset(&g_mission,0,sizeof(g_mission));
    g_mission.state=M_WAIT_READY;
    test_clock=100;startup_sample(100,1,1,1,0,0,0,0);
    assert(competition_format_oled(rows));
    assert(strstr(rows[1],"OK") && strstr(rows[2],"OK") && strstr(rows[3],"OK"));
    assert(strstr(rows[4],"WAIT") && strstr(rows[6],"WAIT"));
    feedback[0].pos_seen=1;feedback[0].pos_tick=199;
    test_clock=200;startup_sample(200,1,0,1,1,0,0,0);
    test_clock=12000;startup_sample(test_clock,1,0,1,1,0,0,0);
    assert(!peer_late(100,101) && !peer_late(20,UINT32_MAX-28) && peer_late(20,UINT32_MAX-29));
    assert(!transport_fault(100,1,1,0,0) && transport_fault(299,1,0,1,0));
    assert(!transport_fault(300,1,0,0,1) && transport_fault(500,0,0,1,0));
    assert(transport_fault(501,1,1,1,0));
    memset((void*)feedback,0,sizeof(feedback));
    assert(competition_format_oled(rows) && strstr(rows[0],"S2 CHECK"));
    assert(strstr(rows[2],"LOST") && strstr(rows[4],"LOST") && strstr(rows[5],"WAIT"));
    assert(strstr(rows[6],"OK") && strstr(rows[7],"WAIT"));
    for(int i=0;i<8;i++) assert(strlen(rows[i])<=21);
    feedback[0].pos_seen=feedback[0].vel_seen=1;
    feedback[0].pos_tick=feedback[0].vel_tick=300;
    test_clock=300;startup_sample(300,1,1,1,1,1,180,1);
    assert(competition_format_oled(rows) && strstr(rows[0],"180ms F1/2"));
    g_mission.state=M_FAILED;g_mission.raw_error=0x7400E;
    road_failure.x_mm=12;road_failure.y_mm=50;road_failure.yaw_tenths=-14;
    road_failure.rect=0;road_failure.side=1;road_failure.over_mm=4;
    assert(competition_format_oled(rows) && strstr(rows[1],"0007400E"));
    assert(strstr(rows[2],"12 mm") && strstr(rows[3],"50 mm") && strstr(rows[4],"-14"));
    assert(strstr(rows[5],"R1 X+ OVER 4mm"));
    for(int i=0;i<8;i++) assert(strlen(rows[i])<=21);
    g_mission.state=M_RUNNING;
    assert(!competition_format_oled(rows) && strstr(rows[0],"WAIT TASK CODE"));
    ast=A_ALIGN;g_mission.request.action=PICK_RAW;g_mission.request.id=12;
    raw_view=(raw_view_t){.request=12,.want=6,.seen=6,.match_ok=1,.dx=-6,.dy=4,
                          .stage="GM X"};
    assert(competition_format_oled(rows) && strstr(rows[0],"ARM:5"));
    assert(strstr(rows[1],"LIGHT BLUE") && strstr(rows[2],"LIGHT BLUE"));
    assert(strstr(rows[3],"DX:-6 DY:4") && strstr(rows[4],"MATCH:YES"));
    assert(strstr(rows[5],"GM X") && strstr(rows[6],"M6:"));
    for(int i=0;i<8;i++) assert(strlen(rows[i])<=21);
    raw_view.last="FILTER";
    assert(competition_format_oled(rows) && strstr(rows[4],"LAST:FILTER"));
    raw_view.seen=0;raw_view.match_ok=0;raw_view.stage="EMPTY FRAME";
    assert(competition_format_oled(rows) && strstr(rows[3],"DX:-- DY:--"));
    g_mission.request.id++;assert(!competition_format_oled(rows));
    ast=A_IDLE;g_mission.request=(mission_request_t){0};
    memset((void*)feedback,0,sizeof(feedback));
    puts("PASS startup OLED live, late readiness, transport debounce, missing/stale feedback, stability, normal pages");
}
static void polling_test(void) {
    char rows[8][22];
    axis_feedback_t a;
    uint32_t stamp=100;
    test_clock=task04_tick=100;
    competition_arm_init();
    poll_and_query(100);
    assert(reads==1 && !arm_ready);
    test_clock=task04_tick=105;poll_and_query(105);assert(reads==1);
    feedback[0].pos_seen=feedback[0].vel_seen=1;
    feedback[0].pos_tick=101;feedback[0].vel_tick=111;
    test_clock=111;task04_tick=110;poll_and_query(110);
    assert(reads==2 && arm_ready);
    assert(fresh_axis(&a,0,&stamp) && stamp==111);
    test_clock=task04_tick=145;poll_and_query(145);assert(reads==3);
    test_clock=task04_tick=155;poll_and_query(155);assert(reads==4);
    feedback[0].pos_tick=210;
    test_clock=210;assert(fresh_axis(&a,0,&stamp));
    test_clock=task04_tick=211;poll_and_query(211);
    assert(!arm_ready && reads==5);
    g_mission.state=M_WAIT_READY;
    startup_sample(211,1,1,1,1,0,0,0);
    assert(competition_format_oled(rows) && strstr(rows[5],"LOST 100ms") && strstr(rows[4],"OK 1ms"));
    memset((void*)feedback,0,sizeof(feedback));reads=0;
    puts("PASS ID5 alternating polls, no burst, ISR tick race, RPM loss at 100ms");
}
static void fd_tests(void) {
    CAN_HandleTypeDef bus={CAN1};
    CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600U,3};
    uint8_t d[8]={0xfd,2,0x6b};
    moto_info_t gm={0};
    char rows[8][22];
    test_clock=100;competition_arm_init();rack.active=1;
    feedback[1]=(axis_feedback_t){.pos_seen=1,.vel_seen=1};
    competition_can_feedback(&bus,&h,d);
    assert(rack_position(-116.5f) && !rack_fd_reply && rack.tx==2);
    d[2]=0;competition_can_feedback(&bus,&h,d);assert(!rack_fd_reply);
    d[2]=0x6b;h.ExtId=0x500;competition_can_feedback(&bus,&h,d);assert(!rack_fd_reply);
    h.ExtId=0x600;
    test_clock=400;feedback[1].vel_tick=feedback[1].pos_tick=test_clock;
    assert(rack_step(test_clock,&gm)==-R_NO_ACK);
    assert(rack_position(-116.5f));d[1]=0;competition_can_feedback(&bus,&h,d);
    d[1]=2;competition_can_feedback(&bus,&h,d);
    assert(rack_bad(test_clock)==R_REJECTED);
    assert(rack_position(-116.5f));competition_can_feedback(&bus,&h,d);
    test_clock=900;feedback[1].vel_tick=feedback[1].pos_tick=test_clock;
    assert(rack_step(test_clock,&gm)==-R_NO_START);
    rack_snapshot(R_NO_START);
    g_mission.state=M_FAILED;g_mission.raw_error=R_NO_START;
    assert(competition_format_oled(rows) && strstr(rows[1],"00081053") && strstr(rows[3],"TX:2/2 ACK:02"));
    assert(strstr(rows[4],"-1165") && strstr(rows[5],"POSx10:0"));
    assert(rack_position(-116.5f));d[1]=0x9f;competition_can_feedback(&bus,&h,d);
    test_clock+=8000;feedback[1].vel_tick=feedback[1].pos_tick=test_clock;
    feedback[1].pos=-32.f;assert(rack_step(test_clock,&gm)==-R_NOT_REACHED);
    assert(rack_position(-32.f));competition_can_feedback(&bus,&h,d);
    test_clock+=20;feedback[1].vel_tick=feedback[1].pos_tick=test_clock;
    assert(rack_step(test_clock,&gm)==1 && !rack_fd_wait);
    fd_parts=1;assert(!rack_position(-116.5f) && arm_fault==R_TX_FAIL && !rack.active);
    assert(rack_diag.tx==1 && rack_diag.code==R_TX_FAIL && !rack_fd_wait);
    fd_parts=2;rack_pos=12.f;rack_moves=rack_stops=0;
    memset((void *)feedback,0,sizeof(feedback));
    puts("PASS ID6 partial TX, absent/rejected ACK, no start, stalled travel, same goal, OLED");
}
/* Sample the real rack FSM using camera timestamps, including a delayed
 * publication and repeated Task06 polls of one empty packet. */
static int sample_stop(uint32_t t,unsigned color,int dx) {
    moto_info_t gm={0};
    test_clock=t+180;
    feedback[1]=(axis_feedback_t){.pos_seen=1,.vel_seen=1,.pos_tick=test_clock,.vel_tick=test_clock};
    raw_aim=(raw_aim_t){.request=aq.id,.capture=t,.seq=(uint16_t)t,.color=color,
                        .valid=color!=0,.empty=!color,.dx=dx,.dy=9};
    return rack_step(test_clock,&gm);
}
static void start_stop_test(void) {
    rack.calibrated=1;rack.locked=0;aq.color=1;reached=1;
    rack_watch(800);
    assert(!sample_stop(900,2,21) && dwell.armed);
    assert(!sample_stop(1032,2,21) && dwell.armed);
    assert(!sample_stop(1164,1,25));
}
static void gap_tests(void) {
    start_stop_test();assert(sample_stop(1296,1,25)==1);
    start_stop_test();assert(!sample_stop(1263,1,25));assert(sample_stop(1264,1,25)==1);
    start_stop_test();assert(sample_stop(1464,1,35)==1);
    start_stop_test();assert(sample_stop(1465,1,25)==1);
    start_stop_test();
    assert(!sample_stop(1296,0,0) && !sample_stop(1396,0,0));
    assert(sample_stop(1446,1,25)==1);
    start_stop_test();
    assert(!sample_stop(1296,0,0) && !sample_stop(1396,0,0));
    assert(!sample_stop(1447,1,25) && dwell.first==1447);
    start_stop_test();assert(!sample_stop(1296,0,0));
    assert(!sample_stop(1428,1,36) && dwell.first==1428);
    start_stop_test();assert(!sample_stop(1296,0,0));
    assert(!sample_stop(1447,0,0) && !dwell.color && !dwell.in_gap);
    start_stop_test();assert(!sample_stop(1296,0,0));
    assert(!sample_stop(1428,2,25) && dwell.armed && !dwell.color && dwell.last==1428);
    rack_watch(800);assert(!sample_stop(900,1,25));
    assert(!sample_stop(1032,0,0) && !sample_stop(1164,1,25) && !dwell.armed);
    assert(!sample_stop(1296,1,25) && !dwell.armed);
    assert(!sample_stop(1296,5,21) && !dwell.armed); /* replayed timestamp */
    assert(!sample_stop(1200,5,21) && !dwell.armed); /* older capture */
    assert(!sample_stop(1400,5,21) && dwell.armed && !strcmp(raw_stage,"WAIT TARGET"));
    for(unsigned t=1500;t<=6000;t+=100) assert(!sample_stop(t,0,0) && dwell.armed);
    assert(!sample_stop(6100,1,20) && !sample_stop(6199,1,30));
    assert(sample_stop(6200,1,30)==1 && dwell.armed);
    rack_watch(6300);assert(!dwell.armed);
    assert(!sample_stop(6400,1,20) && !sample_stop(6500,1,20));
    for(unsigned batch=0;batch<2;batch++) {
        aq.batch=rack.batch=batch;
        aq.item=0;rack_watch(7000);
        assert(!sample_stop(7100,1,25) && !sample_stop(7200,1,25));
        assert(!strcmp(raw_stage,"WAIT CHANGE") && !dwell.armed);
        assert(!sample_stop(7300,5,25) && dwell.armed);
        assert(!sample_stop(7400,1,25) && sample_stop(7500,1,25)==1);
        for(unsigned item=1;item<=2;item++) {
            aq.item=item;rack_watch(8000);
            assert(!dwell.armed && !strcmp(raw_stage,"WAIT TARGET"));
            assert(!sample_stop(7999,1,25) && !dwell.color);
            assert(!sample_stop(8100,1,25) && !strcmp(raw_stage,"STABLE 100"));
            assert(!sample_stop(8200,1,36) && dwell.first==8200);
            assert(!sample_stop(8299,1,26));
            assert(sample_stop(8300,1,26)==1 && !dwell.armed);
        }
    }
    aq.item=aq.batch=rack.batch=0;
    puts("PASS both batches: only first pick requires change, target alone on second and third");
    puts("PASS single other colour, 4.5s empty, 99/100 ms target, latch through descent and new request reset");
    raw_aim=(raw_aim_t){0};memset(&dwell,0,sizeof(dwell));
    memset((void *)feedback,0,sizeof(feedback));
    puts("PASS 132 ms capture, 100 ms stability, 150/151 ms empty grace, 301 ms spacing accepted, drift and rearm");
}
static void rack_fault_tests(void) {
    moto_info_t gm={0};
    unsigned before=rack_stops;
    test_clock=1200;competition_arm_init();
    rack_begin(1200);
    rack.state=R_HOME;rack.rx=1200;
    assert(rack_step(1700,&gm)==-0x81033);
    rack_home=0x108;
    assert(rack_step(1701,&gm)==-0x81032);
    rack.state=R_TRACK;rack.running=1;
    feedback[1]=(axis_feedback_t){.pos_seen=1,.vel_seen=1,.vel_tick=1100,.pos_tick=1200};
    assert(rack_bad(1200)==R_VEL_LOST);
    rack_snapshot(R_VEL_LOST);
    char rows[8][22];
    g_mission.state=M_FAILED;g_mission.raw_error=R_VEL_LOST;
    assert(competition_format_oled(rows));
    g_mission.state=M_RUNNING;g_mission.raw_error=0;
    assert(strstr(rows[1],"00081042") && strstr(rows[2],"VEL TIMEOUT"));
    feedback[1].vel_tick=1200;feedback[1].pos_tick=1100;
    assert(rack_bad(1200)==R_POS_LOST);
    feedback[1].pos_tick=1200;feedback[1].epoch++;
    assert(rack_bad(1200)==R_GAP);
    feedback[1].epoch=0;feedback[1].errors++;
    assert(rack_bad(1200)==R_REPLY);
    feedback[1].errors=0;rack_flags=0x109;
    assert(rack_bad(1200)==R_STALL);
    rack_flags=0x100;assert(rack_bad(1200)==R_DISABLED);
    rack_flags=0x101;rack.state=R_PARK;rack.goal=4;
    rack_status_at=900;assert(rack_bad(1200)==R_STATUS_LOST);
    rack_status_at=1200;
    assert(!rack_bad(1200)); /* No parked-position trip after homing. */
    rack.goal=rack.zero-RACK_OBSERVE_DEG;
    feedback[1].pos=rack.goal+20.f;
    assert(!rack_bad(1200) && rack.goal==rack.zero-RACK_OBSERVE_DEG);
    feedback[1].pos=rack.goal-20.f;
    assert(!rack_bad(1200) && R_STATUS_LOST==0x81048 && R_UNSTABLE==0x81049);
    rack_flags=0x109;assert(rack_bad(1200)==R_STALL);
    rack_flags=0x101;feedback[1].pos=0;
    rack.state=R_LOCK;rack.locked=4;
    assert(!rack_bad(1200)); /* -4 degrees from the remembered position. */
    feedback[1].pos=8.f;assert(!rack_bad(1200));
    rack_flags=0x109;assert(rack_bad(1200)==R_STALL);
    rack_flags=0x101;feedback[1].pos=0;
    clears=reenables=0;
    rack.state=R_CHECK;rack.since=1200;rack_flags=0;
    assert(rack_step(1700,&gm)==-R_STATUS_LOST);
    rack_flags=0x10d;assert(!rack_step(1710,&gm));
    rack_flags=0x10d;assert(rack_step(2210,&gm)==-R_STALL && clears==1);
    rack_flags=0x100;assert(!rack_step(2220,&gm));
    rack_flags=0x100;assert(rack_step(2720,&gm)==-R_DISABLED && reenables==1);
    rack_flags=0x101;assert(!rack_step(2730,&gm));
    assert(rack_step(3730,&gm)==-R_UNSTABLE);
    /* A simultaneous X request must not bypass the inward brake check. */
    test_clock=4000;
    rack.running=0;rack_watch(3990);rack.zero=0;rack.yaw=210;
    feedback[1]=(axis_feedback_t){.pos_seen=1,.vel_seen=1,.vel_tick=4000,.pos_tick=4000,.pos=-12,.rpm=24};
    raw_aim=(raw_aim_t){aq.id,3999,30,-11,1,1,1,0};
    gm.rotor_angle=4778;
    assert(rack_step(4000,&gm)==-0x81039 && !rack_speed);
    raw_aim.valid=0;rack.running=1;
    rack_abort();assert(rack_stops==before+1 && !rack.active);
    rack_stops=0;
    memset((void *)feedback,0,sizeof(feedback));
    puts("PASS ID6 home timeout, home failure, stale speed and abort");
}
static void id6_status(uint32_t now,uint8_t flags) {
    CAN_HandleTypeDef bus={CAN1};
    CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600U,3};
    uint8_t d[8]={0x3a,flags,0x6b};
    test_clock=now;
    feedback[1]=(axis_feedback_t){.pos_seen=1,.vel_seen=1,.pos_tick=now,.vel_tick=now};
    competition_can_feedback(&bus,&h,d);
}
static void station_stall_tests(void) {
    char rows[8][22];
    const uint8_t phases[]={P_C_PLACE,P_C_PICK,P_T_PLACE};
    g_mission.state=M_RUNNING;
    g_mission.request.kind=MC_ARM;g_mission.request.action=PLACE_C;
    rack.active=1;rack.state=R_PARK;
    for(unsigned i=0;i<3;i++) {
        g_mission.phase=phases[i];rack_flags=0;
        id6_status(100,5);assert(!rack_bad(100) && rack_stall.pending);
        id6_status(199,5);assert(!rack_bad(199) && rack_stall.span==99);
        assert(competition_format_oled(rows) && strstr(rows[3],"3A:05 EN:1 ST:1 P:0") && strstr(rows[4],"99ms"));
        id6_status(200,1);assert(!rack_bad(200) && !rack_stall.pending && !rack_stall.span);
        id6_status(210,5);id6_status(250,1);id6_status(270,5);
        assert(!rack_bad(270) && !rack_stall.span);
        id6_status(320,5);assert(!rack_bad(320));
        id6_status(370,5);id6_status(371,1);
        assert(rack_bad(371)==R_STALL && rack_stall.span==100);
        rack_snapshot(R_STALL);g_mission.state=M_FAILED;g_mission.raw_error=R_STALL;
        assert(competition_format_oled(rows));g_mission.state=M_RUNNING;g_mission.raw_error=0;
        assert(strstr(rows[1],"00081044") && strstr(rows[2],"STALL") && strstr(rows[4],"100ms"));
        rack_flags=0;id6_status(400,5);id6_status(405,13);id6_status(410,1);
        assert(rack_bad(410)==R_STALL && !rack_stall.pending);
        rack_snapshot(R_STALL);g_mission.state=M_FAILED;g_mission.raw_error=R_STALL;
        assert(competition_format_oled(rows));g_mission.state=M_RUNNING;g_mission.raw_error=0;
        assert(strstr(rows[2],"PROTECT") && strstr(rows[3],"P:1"));
        rack_flags=0;id6_status(450,5);id6_status(451,4);id6_status(452,1);
        assert(rack_bad(452)==R_DISABLED);
        rack_flags=0;id6_status(500,5);
        test_clock=650;feedback[1].pos_tick=feedback[1].vel_tick=test_clock;
        assert(!rack_bad(test_clock) && !rack_stall.span); /* no repeated poll counts */
        test_clock=800;feedback[1].pos_tick=feedback[1].vel_tick=test_clock;
        assert(rack_bad(test_clock)==R_STATUS_LOST);
    }
    rack_flags=0;id6_status(900,1);status_reads=0;
    for(unsigned t=910;t<=1010;t+=10) rack_query(t);
    assert(status_reads==2);
    rack_flags=0;id6_status(UINT32_MAX-49U,5);id6_status(50,5);
    assert(rack_bad(50)==R_STALL && rack_stall.span==100);
    for(unsigned s=R_MOVE;s<=R_PARK;s++) {
        rack_flags=0;rack.state=s;g_mission.phase=P_RAW;
        id6_status(1000,5);id6_status(1001,1);assert(rack_bad(1001)==R_STALL);
        if(s!=R_PARK) {
            rack_flags=0;g_mission.phase=P_T_PLACE;
            id6_status(1100,5);assert(rack_bad(1100)==R_STALL);
        }
    }
    memset(&g_mission,0,sizeof(g_mission));memset(&rack,0,sizeof(rack));
    memset((void *)&rack_diag,0,sizeof(rack_diag));memset((void *)feedback,0,sizeof(feedback));
    rack_flags=rack_last_flags=0;test_clock=rack_status_at=0;
    puts("PASS ID6 station PARK: fresh 99/100 ms, recovery, protection, disabled, stale, wrap and strict motion");
}
int main(void) {
    station_stall_tests();
    gap_tests();
    fd_tests();
    rack_fault_tests();
    startup_oled_test();
    settings=g_competition_config;polling_test();
    assert(settings.poses[AP_CAR].extend_deg==0);
    assert(settings.retract_deg==0 && settings.poses[AP_HOME].extend_deg==0);
    assert(settings.poses[AP_HOME].contact_lift_deg==0);
    settings.clearance_lift_deg=settings.poses[AP_HOME].carry_lift_deg=720;
    assert(settings.grip_settle_ms==CPI_ID5_GRIP_WAIT_MS);

    settings.poses[AP_CAR]=(competition_pose_t){
        .contact_lift_deg=-180,.carry_lift_deg=720};
    arm_box.id=1;arm_box.action=ARM_HOME;
    pwm_ok=0;angle=145;competition_arm_init();step();
    assert(arm_result.raw_error==0x81017 && !enables && !n && !lift_moves);
    pwm_ok=1;
    const float starts[]={210,145,0,30,60};
    for(unsigned j=0;j<sizeof(starts)/sizeof(*starts);j++) {
        reads=opens=enables=n=0;angle=starts[j];arm_result=(mission_result_t){0};
        competition_arm_init();
        step();
        assert(opens==1 && grip==settings.grip_open_deg && !enables && !n);
        while(task04_tick-grip_at+20<settings.grip_settle_ms) step();
        assert(!enables && !n && !lift_ref.valid);
        step();assert(!enables && !n && !lift_ref.valid);
        reached=0;
        for(int i=0;i<15;i++) step();
        assert(!arm_result.done && n==1 && !enables && !lift_ref.valid);
        reached=1;
        for(int i=0;i<40 && ast!=A_HOME_ZERO;i++) {
            step();assert(!enables && !lift_ref.valid);
        }
        assert(ast==A_HOME_ZERO && angle==210);
        step();assert(enables==1 && !lift_ref.valid);
        for(int i=0;i<9;i++) {step();assert(!arm_result.done && !lift_ref.valid);}
        step();assert(!arm_result.done && lift_ref.valid && ast==A_HOME_RACK);
        CAN_HandleTypeDef bus={CAN1};
        CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600U,3};
        uint8_t d[8]={0x4c,2,0};
        step();step();step();assert(rack.state==R_START);
        competition_can_feedback(&bus,&h,d);assert(!rack_cfg);
        d[2]=0x6b;competition_can_feedback(&bus,&h,d);step();
        assert(rack.state==R_HOME);
        d[0]=0x3b;d[1]=3;competition_can_feedback(&bus,&h,d);step();
        assert(!rack_moves && rack.state==R_HOME);
        d[1]=7;competition_can_feedback(&bus,&h,d);
        d[1]=3;competition_can_feedback(&bus,&h,d);step();
        clears=reenables=0;d[0]=0x3a;
        if(j) {
            d[1]=j==1?4:8;competition_can_feedback(&bus,&h,d);step();
            assert(clears==1 && !arm_result.done && rack.state==R_CHECK);
            d[1]=0;competition_can_feedback(&bus,&h,d);step();
            assert(reenables==1 && !arm_result.done);
        }
        d[1]=1;competition_can_feedback(&bus,&h,d);step();
        assert(rack.state==R_ZERO && !arm_result.done);
        rack_pos=16.f;step();rack_pos=12.f;step();
        assert(rack.samples==1 && !arm_result.done);
        competition_can_feedback(&bus,&h,d);
        for(int k=0;k<4;k++) {step();assert(!arm_result.done && !rack_moves);}
        assert(clears==(j!=0) && reenables==(j!=0));
        step();assert(arm_result.done && rack.state==R_PARK && !rack_moves);
        assert(rack.zero==12.f && rack_pos==12.f);
        assert(ast==A_IDLE);
        competition_arm_query_id5(test_clock);
        competition_arm_query_id5(test_clock+10U);
        assert(reads==1);
        competition_arm_query_id5(test_clock+20U);
        assert(reads==2);
        assert(arm_result.mechanical && angle==210 && lift_ref.valid && !lift_moves);
        assert(enables==1 && opens==1 && !closes && grip==settings.grip_open_deg);
        assert(fabsf(lift_ref.zero+242.3f)<0.01f);
        assert(n==1 && commands[0]==210);
        if(starts[j]==30 || starts[j]==60) assert(directions[0]==-1);
    }
    puts("PASS ARM_HOME open once, dwell, 210 hold before ID5 zero, 60 via 0, PWM failure");
    /* Leave the completed HOME request in the mailbox through a long QR search. */
    for(int i=0;i<1600;i++) step();
    assert(ast==A_IDLE && !lift_moves && !closes && opens==1 && idle_pose && idle_lift==0);
    assert(fabsf(raw_lift-lift_ref.zero)<.01f);
    puts("PASS ID5 remains at HOME zero without motion or grip commands for 32s");
    arm_box.id++;arm_box.kind=MC_NAV;arm_box.action=ARM_VIEW;arm_box.phase=P_RAW;arm_box.slot=CP_R;
    step();assert(ast==A_PREP_RAW && lift_moves==1 && !rack_moves && rack.pending);
    test_clock=task04_tick+9;competition_arm_poll(test_clock);
    assert(!rack_moves && !arm_result.raw_error);
    test_clock=task04_tick+10;competition_arm_poll(test_clock);
    assert(rack_moves==1 && !rack.pending && !need_align && rack_fd_wait && !rack_fd_reply);
    assert(rack_pos==-104.5f && !rack.calibrated);
    for(int i=0;i<40 && arm_result.id!=arm_box.id;i++) step();
    assert(ast==A_IDLE && arm_result.id==arm_box.id && rack.state==R_PARK);
    assert(fabsf(raw_lift-lift_ref.zero-720)<.01f);
    arm_box.kind=MC_ARM;arm_box.phase=P_C_PICK;
    puts("PASS approach to R starts both axes and waits at observation height");
    for(int slot=0;slot<3;slot++) for(int take=0;take<2;take++) {
        n=0;arm_box.id++;arm_box.slot=slot;arm_box.color=1;arm_box.action=take?TAKE:STOW;
        unsigned prior=rack_moves;
        float observe=rack.zero-RACK_OBSERVE_DEG;
        char slot_rows[8][22];
        for(int i=0;i<60 && ast!=A_ROTATE;i++) step();
        assert(ast==A_ROTATE);
        step();assert(entered && !rack_fd_wait);
        rack_pos=observe+2.f;step();assert(rack_moves==prior);
        rack_stall.pending=1;rack_pos=observe+2.1f;feedback[1].pos=rack_pos;
        /* A pending stall suppresses a new position command. */
        assert(!slot_reach_ready(test_clock,&(moto_info_t){0}) && rack_moves==prior);
        rack_stall.pending=0;step();
        assert(rack_moves==prior+1 && rack.state==R_MOVE && rack_pos==observe);
        g_mission.state=M_RUNNING;
        assert(competition_format_oled(slot_rows) && strstr(slot_rows[0],"CORRECT"));
        assert(strstr(slot_rows[3],"GOAL:1165 POS:1144"));
        delay_slot_ack=1;
        for(int k=0;k<4;k++) step();
        assert(ast==A_ROTATE && rack_moves==prior+1 && rack_fd_wait);
        delay_slot_ack=0;
        for(int k=0;k<30 && ast!=A_LOWER;k++) step();
        assert(ast==A_LOWER && !entered && rack.state==R_PARK);
        unsigned before=lift_moves;
        /* A pre-turn feedback pair must not be used for descent. */
        assert(!slot_reach_ready(test_clock,&(moto_info_t){0}) && lift_moves==before);
        rack_pos=observe-1.5f;step();
        assert(!entered && rack_moves==prior+2 && rack_pos==observe && lift_moves==before);
        step();assert(rack.state==R_PARK && !entered);
        rack_pos=observe+1.f;slot_rpm=-2.1f;step();
        assert(!entered && lift_moves==before && rack_moves==prior+2);
        assert(competition_format_oled(slot_rows) && strstr(slot_rows[0],"CHECK"));
        slot_rpm=2.f;step();
        assert(entered && ast==A_LOWER && lift_moves==before+1);
        slot_rpm=0;rack_pos=observe-3.f;step();
        assert(rack_moves==prior+3 && rack_pos==observe && lift_moves==before+1);
        for(int i=0;i<250 && ast!=A_BACK_WORK;i++) step();
        assert(rack_moves==prior+3 && lift_moves==before+2);
        assert(ast==A_BACK_WORK);
        reached=0;
        for(int i=0;i<15;i++) {step();assert(arm_result.id!=arm_box.id);}
        reached=1;
        for(int i=0;i<15 && arm_result.id!=arm_box.id;i++) step();
        assert(arm_result.id==arm_box.id && !arm_result.material && arm_result.mechanical);
        assert(grip==(take?settings.grip_close_deg:settings.grip_open_deg) && angle==210 && ast==A_IDLE);
        assert(n==2 && commands[0]==slot*30 && commands[1]==210);
        assert(directions[0]==(slot?1:0) && directions[1]==(slot?-1:0));
        assert(fabsf(raw_lift+242.3f-720)<0.01f);
        step();assert(angle==210 && n==2);
    }
    const unsigned slot_moves=rack_moves-1U;assert(slot_moves==18U);
    puts("PASS ID6 all slots STOW/TAKE: 2 deg hold, FD ACK, final 1 deg/2 rpm, drift in descent and OLED");
    n=0;arm_box.id++;arm_box.action=ARM_VIEW;
    for(int i=0;i<100 && arm_result.id!=arm_box.id;i++) step();
    assert(arm_result.id==arm_box.id && !need_align && fabsf(raw_lift+242.3f-720)<0.01f);
    const int outside[]={PICK_RAW,PLACE_C,PICK_C,PLACE_T,STACK_T,ALIGN_SLOT};
    for(int j=0;j<6;j++) {
        n=0;arm_box.id++;arm_box.action=outside[j];
        arm_box.phase=j?P_C_PLACE:P_RAW;arm_box.item=0;arm_box.color=1;
        need_align=align_finished=align_released=0;
        int p=outside[j]==PICK_RAW?AP_RAW:outside[j]==STACK_T?AP_STACK:AP_GROUND;
        assert(settings.poses[p].extend_deg==0);
        settings.poses[p]=settings.poses[AP_CAR];
        settings.poses[p].contact_lift_deg=p==AP_RAW?-360:p==AP_GROUND?-720:-540;
        if(arm_box.action==PICK_RAW || arm_box.action==PICK_C || arm_box.action==ALIGN_SLOT) {
            for(int i=0;i<100 && !need_align;i++) step();
            assert(need_align && ast==A_ALIGN && angle==210 && fabsf(raw_lift+242.3f-720)<0.01f);
            if(arm_box.action==PICK_RAW) {
                int saved_closes=closes,saved_moves=lift_moves;
                waiting_for_raw=1;
                for(int i=0;i<8000;i++) step();
                waiting_for_raw=0;
                assert(ast==A_ALIGN && aq.id==arm_box.id && need_align && !align_finished);
                assert(saved_closes==closes && saved_moves==lift_moves);
                puts("PASS raw wait 160s, same request, no lift/grip");
            }
            if(arm_box.action==PICK_RAW) {
                reached=0;
                see(3,30,60,1);
                assert(angle<210.f && rack_speed==1 && last_rpm==24 && !last_dir);
                assert(rack.turning && rack.running && !strcmp(raw_stage,"GM X + ID6 Y"));
                test_clock=task04_tick+9;competition_arm_poll(test_clock);
                assert(rack_speed==1);
                test_clock=task04_tick+10;competition_arm_poll(test_clock);
                assert(rack_speed==2);
                see(3,0,20,1);
                assert(!rack.turning && rack.running && rack_speed==3 && !rack_stops);
                see(3,30,0,1);
                assert(rack.turning && !rack.running && rack_stops==1);
                see(3,30,-20,1);
                assert(rack.turning && rack.running && last_dir && last_rpm==20);
                rack_pos=-113.5f;raw_aim.valid=0;step();
                assert(!rack.running && !rack.turning && rack_stops==2);
                see(1,11,11,1);assert(rack.running && rack.turning);
                see(1,-10,10,1);assert(!rack.running && !rack.turning && !rack.calibrated);
                step();assert(!rack.calibrated && dwell.following==1);
                see(1,0,0,1);assert(!rack.calibrated);
                reached=1;step();assert(!rack.calibrated);
                see(1,10,-10,1);assert(rack.calibrated && !dwell.armed && ast==A_ALIGN);
                puts("PASS first frame parallel XY, 10 ms C6, independent stops, loss and fresh centre");
                assert(rack.locked==-113.5f);
                see(1,0,0,10);assert(ast==A_ALIGN);
                raw_aim.valid=0;step();see(1,0,0,7);assert(ast==A_ALIGN);
                see(5,0,0,1);assert(dwell.armed && ast==A_ALIGN);
                see(1,25,9,1);for(int k=0;k<6;k++) step();assert(ast==A_ALIGN);
                raw_aim=(raw_aim_t){.request=aq.id,.capture=test_clock+1,.empty=1,.seq=88};
                step();assert(ast==A_ALIGN && dwell.in_gap && !strcmp(raw_stage,"EMPTY HOLD"));
                for(int k=0;k<5;k++) step();
                assert(ast==A_ALIGN && dwell.in_gap && dwell.armed);
                unsigned prior=lift_moves;
                see(1,25,9,1);assert(ast==A_LOWER && entered && lift_moves==prior+1 && dwell.armed);
                assert(rack_moves==slot_moves+1 && !need_align);
                puts("PASS calibration resumes, skips first target, tolerates brief gaps and rejects duplicate frames");
            } else {
                step();align_finished=2;step();
                assert(need_align && align_released==2 && ast==A_ALIGN);
                align_released=0;align_finished=1;step();
                assert(align_released==1 && !need_align);
            }
        }
        if(arm_box.action==PICK_RAW) {
            unsigned before=closes,moves=lift_moves,prior_stops=stops;
            assert(rack.state==R_LOCK);
            rack_pos=rack.locked+4.f;
            step();assert(ast==A_LOWER && lift_moves==moves);
            float bottom=raw_lift;
            raw_lift=bottom+5.0f;
            for(int i=0;i<15;i++) step();
            assert(ast==A_LOWER && closes==before);
            raw_lift=bottom;
            for(int i=0;i<10;i++) step();
            assert(ast==A_LOWER && closes==before);
            step();assert(ast==A_GRIP && entered && closes==before+1 && grip==settings.grip_close_deg);
            rack_pos=rack.locked-4.f;
            for(int i=0;i<24;i++) step();
            assert(ast==A_GRIP && lift_moves==moves);
            step();assert(ast==A_RAISE && closes==before+1 && stops==prior_stops);
            step();assert(lift_moves==moves+1 && raw_lift>bottom && !need_align);
            puts("PASS raw pick without vision at +/-4 deg ID6 offset: settled ID5, close once, hold 500 ms, raise once");
        }
        for(int i=0;i<240 && arm_result.id!=arm_box.id;i++) {
            step();
            assert(!need_align);
            if(ast==A_GRIP) assert(fabsf(raw_lift+242.3f-settings.poses[p].contact_lift_deg)<0.01f);
        }
        if(arm_box.action==PICK_RAW) {
            assert(!dwell.armed && rack_moves==slot_moves+2 && rack.state==R_PARK && rack_pos==-104.5f);
            n=0;arm_box.id++;arm_box.action=STOW;arm_box.slot=2;
            float yaw=rack.yaw;
            for(int k=0;k<260 && arm_result.id!=arm_box.id;k++) step();
            assert(rack_moves==slot_moves+3 && angle==yaw && rack_pos==rack.locked && rack.calibrated);
            assert(arm_result.id==arm_box.id);
            step();
            arm_box.id++;arm_box.action=PICK_RAW;arm_box.item=1;arm_box.color=2;
            need_align=align_finished=align_released=0;step();
            unsigned speeds=rack_speed;
            unsigned positions=rack_moves;
            assert(!dwell.armed && ast==A_ALIGN);
            for(int k=0;k<80;k++) see(2,40+(k%8)*3,30,1);
            assert(!dwell.armed && ast==A_ALIGN && angle==yaw && rack_speed==speeds);
            /* Both extremes are near the first frame, but span 11 pixels. */
            see(2,25,9,1);see(2,20,9,4);see(2,31,9,1);assert(ast==A_ALIGN);
            see(2,31,4,4);see(2,31,20,1);assert(ast==A_ALIGN);
            reached=0;rack_pos=rack.locked+2.f;
            see(2,25,9,1);see(2,30,4,4);assert(ast==A_ALIGN);
            see(2,20,14,1);
            reached=1;
            assert(ast==A_LOWER && rack_speed==speeds && rack_moves==positions && angle==yaw);
            puts("PASS fixed pickup: off-centre target alone, per-axis 10 px span, no XY commands");
            for(int k=0;k<260 && arm_result.id!=arm_box.id;k++) step();
            assert(arm_result.id==arm_box.id && rack.state==R_PARK);
            n=0;arm_box.id++;arm_box.action=STOW;arm_box.slot=0;arm_box.item=2;
            for(int k=0;k<260 && arm_result.id!=arm_box.id;k++) step();
            assert(angle==210 && rack_pos==-104.5f);
            arm_box.id++;arm_box.kind=MC_NAV;arm_box.action=ARM_VIEW;arm_box.batch=1;
            arm_box.slot=CP_R;arm_box.item=0;
            for(int k=0;k<40 && arm_result.id!=arm_box.id;k++) step();
            assert(!rack.calibrated && rack.batch==1 && rack.state==R_PARK);
            arm_box.kind=MC_ARM;arm_box.batch=0;arm_box.slot=0;
            puts("PASS restore saved yaw and extension, new stop only, timeout and batch reset");
        }
        assert(arm_result.id==arm_box.id && !arm_result.material && arm_result.mechanical);
    }
    n=0;arm_box.id++;arm_box.action=ARM_STOW;
    for(int i=0;i<200 && arm_result.id!=arm_box.id;i++) step();
    assert(arm_result.id==arm_box.id && arm_result.mechanical && lift_moves);
    step();assert(fabsf(raw_lift+242.3f)<0.01f && fabsf(lift_ref.zero+242.3f)<0.01f);
    puts("PASS Task06 ID5 nonzero boot, five relative heights and return to original mark");
    puts("PASS Task06 raw rack home/track/return, loss/reacquire, empty-hand XY at +720, placement without camera (synthetic)");
    puts("PASS Task06 STOW/TAKE A/B/C; decreasing returns -150/-180/-210 and idle hold (synthetic)");
    for(int j=0;j<3;j++) {
        CAN_HandleTypeDef bus={CAN1};
        CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x500,3};
        uint8_t reply[8]={0xF3,2,0x6B};
        char rows[8][22];
        unsigned before=lift_moves,prev_stops=stops;
        float mark=raw_lift;
        g_mission.state=M_RUNNING;angle=210;
        initialized=1; /* Independent post-home fixture for each fault. */
        arm_box.id++;arm_box.action=ARM_SCAN;
        competition_can_feedback(&bus,&h,reply);
        step();raw_lift=mark; /* Ignore the motion while still reporting fresh feedback. */
        assert(id5_written);
        unsigned old_reads=reads;
        competition_arm_query_id5(test_clock);
        assert(reads==old_reads);
        reply[0]=0xFD;reply[1]=j==2?0:2;
        if(!j) reply[2]=0;
        competition_can_feedback(&bus,&h,reply);
        for(int i=0;i<600 && ast==A_CLEAR;i++) {
            task04_tick+=20;test_clock=task04_tick;
            rack_status_at=test_clock; /* Keep ID6 healthy in the isolated ID5 stall test. */
            feedback[1].pos_tick=feedback[1].vel_tick=test_clock;
            feedback[0].frames++;feedback[0].pos=mark;
            feedback[0].pos_tick=feedback[0].vel_tick=test_clock;
            competition_arm_poll(test_clock);
        }
        if(j==2) {
            assert(arm_fault==0x81019 && ast==A_IDLE && stops==prev_stops+1 && lift_moves==before+1);
            g_mission.state=M_FAILED;g_mission.raw_error=arm_fault;
            assert(competition_format_oled(rows) && strstr(rows[2],"CMD:FD STATUS:00"));
            break;
        }
        assert(arm_result.id==arm_box.id && arm_result.raw_error==0x81012 && ast==A_IDLE);
        assert(lift_moves==before+1 && stops==prev_stops+1 && clear_diag.frames>0);
        g_mission.state=M_FAILED;g_mission.raw_error=arm_result.raw_error;
        reply[1]=0x9F;reply[2]=0x6B;competition_can_feedback(&bus,&h,reply);
        assert(competition_format_oled(rows) && strstr(rows[0],"ARM:2"));
        assert(strstr(rows[2],"F3:02") && strstr(rows[2],!j?"FD:--":"FD:02"));
        assert(strstr(rows[4],"7200") && strstr(rows[5],":0") && strstr(rows[6],":0"));
        for(int k=0;k<8;k++) assert(strlen(rows[k])<=21);
    }
    puts("PASS ID5 ARM:2 invalid/02 stall, immediate reject on 00, write priority, single move, STOP and frozen OLED");
    {
        unsigned before=lift_moves,prior_stops=stops;
        g_mission.state=M_RUNNING;angle=210;competition_arm_init();
        initialized=lift_ref.valid=1;lift_ref.zero=raw_lift;
        axis_errors=feedback[0].errors;
        arm_box.id++;arm_box.action=ARM_SCAN;fail_move=1;
        competition_arm_poll(test_clock);
        assert(arm_fault==0x81018 && lift_moves==before+1 && stops==prior_stops+1);
        char rows[8][22];
        g_mission.state=M_FAILED;g_mission.raw_error=arm_fault;
        assert(competition_format_oled(rows) && strstr(rows[2],"CMD:FD ID:501"));
        competition_arm_poll(test_clock);
        assert(lift_moves==before+1 && stops==prior_stops+1);
        fail_move=0;
    }
    for(int j=0;j<3;j++) {
        char rows[8][22];
        reads=opens=enables=n=0;angle=j==1?60:145;reached=(j==0);
        arm_box.id++;arm_box.action=ARM_HOME;arm_result=(mission_result_t){0};
        g_mission.state=M_RUNNING;competition_arm_init();
        assert(arm_phase_timeout(A_ROTATE)==20000U && arm_phase_timeout(A_BACK_WORK)==20000U);
        assert(arm_phase_timeout(A_LOWER)==10000U && arm_phase_timeout(A_RAISE)==10000U);
        for(int i=0;i<1100 && !arm_result.done;i++) {
            task04_tick+=20;test_clock=task04_tick;
            feedback[0]=(axis_feedback_t){.pos_seen=1,.vel_seen=1,.pos_tick=test_clock,
                .vel_tick=test_clock,.pos=raw_lift,.rpm=j?0:3.5f};
            poll_and_query(test_clock);
            assert(competition_format_oled(rows));
            if(strstr(rows[0],"HOME OPEN")) assert(strstr(rows[5]," -> --"));
            if(j && n && !arm_result.done) angle=90; /* Stalled feedback differs from the goal. */
        }
        assert(ast==A_IDLE && arm_result.raw_error==0x81012 && opens==1);
        assert(test_clock-phase_started==(j?20000U:10000U));
        g_mission.state=M_FAILED;g_mission.raw_error=arm_result.raw_error;
        assert(competition_format_oled(rows) && strstr(rows[1],"00081012"));
        assert(strstr(rows[0],j==0?"ID5 ZERO":"GM TO 210"));
        assert(strstr(rows[5],j==0?"GM 210.0 -> 210.0":"GM 90.0 -> 210.0"));
        assert(strstr(rows[6],"MAX:42"));
        if(j) assert(strstr(rows[3],"T723 A13 E2 D4"));
        if(!j) assert(strstr(rows[3],"35") && !enables && n==1 && commands[0]==210);
        for(int k=0;k<8;k++) assert(strlen(rows[k])<=21);
    }
    puts("PASS latched 81012 OLED: ID5 speed, GM 210 from slot or idle");
}
