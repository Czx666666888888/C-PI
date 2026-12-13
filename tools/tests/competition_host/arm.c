/* Task06 state machine with synthetic encoder and moving-camera feedback only. */
#include "competition.h"
#include "robot_control_config.h"
#include "id6_relative.h"
#include "competition_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define HAL_GetTick() 0
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
#define vTaskSuspendAll()
#define xTaskResumeAll() 0
#define X_V2_Stop_Now(addr,...) assert((addr)==5U)
#define X_V2_En_Control(addr,...) assert((addr)==5U)
#define X_V2_Read_Sys_Params(addr,...) assert((addr)==5U)
static float raw_lift=-242.3f;
static unsigned lift_moves;
static void move_fake(unsigned addr,unsigned dir,float deg) {
    assert(addr==5U);raw_lift+=dir?-deg:deg;lift_moves++;
}
#define X_V2_Traj_Pos_Control(addr,dir,acc,dec,rpm,deg,ref,sync) do { assert((rpm)==CPI_ID5_TEST_RPM); move_fake(addr,dir,deg); } while(0)
#define visual_y_align_init()
#define visual_y_align_release()
#define visual_y_chassis_hold(v) (*(v)=42,1)
static int active_task=PI_TASK_BLOCK;
#define task_active(x) ((x)==active_task)
#define competition_config_error() 0
typedef struct {uint16_t rotor_angle;int16_t rotor_speed;} moto_info_t;
static struct {int hold_owned;} g_visual_y;
static competition_config_t settings;
static const competition_config_t *cfg(void) {return &settings;}
static float angle=210, commands[8];
static int n, grip, reached=1;
static void gimbal_stop(void) {angle=-1;}
static void gimbal_goto_angle(float a) {assert(n<8);commands[n++]=angle=a;}
static void gimbal_goto_zero(void) {gimbal_goto_angle(0);}
static int gm6020_get_feedback(moto_info_t *m,uint32_t *e) {
    m->rotor_angle=(uint16_t)(angle*8192/360);m->rotor_speed=0;*e=1;return 1;
}
#define gimbal_is_target_reached(a,b) reached
static int gimbal_update(int a,int b) {assert(angle>=0);return 42;}
static uint32_t grip_at;
static void SG90_SetAngle(int a);
#include "arm_actual.inc"
static void SG90_SetAngle(int a) {grip=a;grip_at=task04_tick;}
void pi_link_get_localization(pi_localization_t *l) {
    memset(l,0,sizeof *l);l->valid=l->block_count=1;l->seq=l->last_rx_tick=task04_tick;
    l->blocks[0].color=aq.color;
    if(aq.action==STACK_T) {
        l->block_count=2;l->blocks[1].color=aq.color;l->blocks[1].dx=30;
    }
    l->blocks[0].dx=(picking()==(ast==A_AFTER))?10:20;
}
void pi_link_get_control_target(pi_target_t *t) {*t=(pi_target_t){.valid=1,.color=aq.color};}
static void step(void) {
    task04_tick+=20;
    {
        axis_feedback_t a={0};a.pos_seen=a.vel_seen=1;a.frames=a.vel_tick=a.pos_tick=task04_tick;
        a.pos=raw_lift;
        feedback[0]=a;
    }
    arm_state_t previous=ast;
    int v=competition_arm_poll(task04_tick);
    if((previous==A_GRIP || previous==A_STOWED) && ast!=previous)
        assert(task04_tick-grip_at>=CPI_ID5_GRIP_WAIT_MS);
    assert(!arm_fault && v==42);
}
int main(void) {
    settings=g_competition_config;
    assert(settings.poses[AP_CAR].extend_deg==0);
    assert(settings.retract_deg==0 && settings.poses[AP_HOME].extend_deg==0);
    assert(settings.poses[AP_HOME].contact_lift_deg==0);
    settings.clearance_lift_deg=-45;
    assert(settings.grip_settle_ms==CPI_ID5_GRIP_WAIT_MS);

    settings.poses[AP_CAR]=(competition_pose_t){
        .contact_lift_deg=-180,.carry_lift_deg=-45,
        .hand={9,11,-1,1,1},.surface={19,21,-1,1,1},
        .post_hand={9,11,-1,1,1},.post_surface={19,21,-1,1,1}};
    competition_arm_init();
    arm_box.id=1;arm_box.action=ARM_HOME;
    for(int i=0;i<100 && !arm_result.done;i++) step();
    assert(arm_result.mechanical && angle==210 && lift_ref.valid && !lift_moves);
    assert(fabsf(lift_ref.zero+242.3f)<0.01f);
    for(int slot=0;slot<3;slot++) for(int take=0;take<2;take++) {
        n=0;arm_box.id++;arm_box.slot=slot;arm_box.color=1;arm_box.action=take?TAKE:STOW;
        for(int i=0;i<250 && ast!=A_BACK_WORK;i++) step();
        assert(ast==A_BACK_WORK);
        reached=0;
        for(int i=0;i<15;i++) {step();assert(arm_result.id!=arm_box.id);}
        reached=1;
        for(int i=0;i<15 && arm_result.id!=arm_box.id;i++) step();
        assert(arm_result.id==arm_box.id && arm_result.material && arm_result.mechanical);
        assert(grip==(take?settings.grip_close_deg:settings.grip_open_deg) && angle==210 && ast==A_IDLE);
        assert(n==(slot?4:2) && commands[0]==0 && commands[n-1]==210);
        if(slot) assert(commands[1]==slot*30 && commands[2]==0);
        float travel=0;
        for(int i=n/2;i<n;i++) {
            float delta=remainderf(commands[i]-commands[i-1],360);
            assert(delta<0);travel+=delta;
        }
        assert(travel==-150-slot*30);
        assert(fabsf(raw_lift+287.3f)<0.01f);
        step();assert(angle==210 && n==(slot?4:2));
    }
    const int outside[]={PICK_RAW,PLACE_C,PICK_C,PLACE_T,STACK_T};
    for(int j=0;j<5;j++) {
        n=0;arm_box.id++;arm_box.action=outside[j];
        active_task=ring_action(arm_box.action)?PI_TASK_RING:PI_TASK_BLOCK;
        need_align=align_finished=align_released=0;
        int p=outside[j]==PICK_RAW?AP_RAW:outside[j]==STACK_T?AP_STACK:AP_GROUND;
        assert(settings.poses[p].extend_deg==0);
        settings.poses[p]=settings.poses[AP_CAR];
        settings.poses[p].contact_lift_deg=p==AP_RAW?-360:p==AP_GROUND?-720:-540;
        settings.poses[p].base=settings.poses[p].post_base=(competition_roi_t){29,31,-1,1,1};
        for(int i=0;i<100 && !need_align;i++) step();
        assert(need_align && ast==A_ALIGN && angle==210);
        step();align_finished=2;step();
        for(int i=0;i<50 && align_released!=2;i++) step();
        assert(need_align && align_released==2 && ast==A_ALIGN);
        align_released=0;align_finished=1;step();
        assert(align_released==1 && !need_align);
        if(active_task==PI_TASK_RING) {
            for(int i=0;i<20;i++) {step();assert(ast==A_VERIFY_HOLD);}
            active_task=PI_TASK_BLOCK;
        }
        for(int i=0;i<240 && arm_result.id!=arm_box.id;i++) {
            step();
            if(ast==A_GRIP) assert(fabsf(raw_lift+242.3f-settings.poses[p].contact_lift_deg)<0.01f);
        }
        assert(arm_result.id==arm_box.id && arm_result.material && arm_result.mechanical);
    }
    n=0;arm_box.id++;arm_box.action=ARM_STOW;
    for(int i=0;i<200 && arm_result.id!=arm_box.id;i++) step();
    assert(arm_result.id==arm_box.id && arm_result.mechanical && lift_moves);
    step();assert(fabsf(raw_lift+242.3f)<0.01f && fabsf(lift_ref.zero+242.3f)<0.01f);
    puts("PASS Task06 ID5 nonzero boot, five relative heights and return to original mark");
    puts("PASS Task06 fixed reach without ID6, loss/reacquire, RING to BLOCK handoff and stack (synthetic)");
    puts("PASS Task06 STOW/TAKE A/B/C; decreasing returns -150/-180/-210 and idle hold (synthetic)");
}
