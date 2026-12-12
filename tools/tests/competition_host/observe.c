/* Actual Task04 observation poll, synthetic camera and field coordinates. */
#include "competition.h"
#include "competition_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static competition_config_t settings;
static const competition_config_t *cfg(void) {return &settings;}
static struct {float yaw_deg;} g_ops_pose;
static uint32_t xy_wait_at,expected_generation=4;
static uint8_t pi_bound=1,selector_set,dispatched,active;
static pi_localization_t frame;
static pi_target_t target;
static int task_fault(void) {return 0;}
static int task_active(int t) {return active==t;}
static void fault(mission_error_t e,uint32_t raw,uint32_t now) {mission_fail(&g_mission,e,raw,now);}
void pi_link_get_localization(pi_localization_t *l) {*l=frame;}
void pi_link_get_control_target(pi_target_t *t) {*t=target;}
static void field_pose(float *x,float *y) {*x=g_mission.request.x;*y=g_mission.request.y;}
#include "observe_actual.inc"

static void begin(uint8_t action,uint8_t phase,uint8_t batch,uint8_t slot,uint32_t at) {
    mission_request_t *q=&g_mission.request;
    g_mission.state=M_RUNNING;g_mission.arm_stowed=g_mission.hand.known=g_mission.awaiting=1;
    g_mission.submitted=xy_wait_at=at;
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
int main(void) {
    settings=g_competition_config;
    settings.regrasp_window=(pi_selection_t){1,0,-40,40,-60,60,24};
    begin(OBS_ROW,P_C_PLACE,0,1,100);
    frame.valid=1;frame.ring_count=3;
    frame.rings[0].dx=100;frame.rings[1].dx=-100;
    frame.age_ms=100;poll(150);assert(!sample.mask);
    frame.age_ms=0;poll(200);observe_poll(&g_mission.request,430);
    assert(dispatched && !survey.mask);poll(450);
    assert(!dispatched && survey.mask==7 && survey.point[0].dx==-100);
    begin(OBS_SLOT,P_C_PLACE,0,2,500);
    target=(pi_target_t){.task=PI_TASK_RING,.valid=1,.task_generation=4,.dx=-100};
    poll(550);poll(800);assert(dispatched); /* neighbour instead of slot 3 */
    target.dx=0;poll(850);poll(1100);assert(!dispatched);
    begin(OBS_ROW,P_C_PLACE,1,1,1200);
    frame.ring_count=0;poll(1300);poll(2500);assert(dispatched && !survey.mask);
    frame.ring_count=1;frame.rings[0].dx=0;poll(2600);poll(2850);
    assert(!dispatched && survey.mask==2);
    begin(OBS_ROW,P_T_PLACE,1,1,3000);
    frame.ring_count=0;frame.block_count=3;
    g_mission.store_slot_by_color[1]=1;g_mission.store_slot_by_color[5]=2;g_mission.store_slot_by_color[6]=3;
    frame.blocks[0]=(pi_block_t){5,0,0};frame.blocks[1]=(pi_block_t){1,100,0};
    frame.blocks[2]=(pi_block_t){6,-100,0};poll(3100);poll(3350);assert(dispatched);
    frame.blocks[1].dx=-100;frame.blocks[2].dx=100;poll(3400);poll(3650);
    assert(!dispatched && survey.mask==7);
    begin(OBS_SLOT,P_T_PLACE,1,0,3700);g_mission.request.color=1;
    target.task=PI_TASK_BLOCK;target.color=5;poll(3800);poll(4050);assert(dispatched);
    target.color=1;poll(4100);poll(4350);assert(!dispatched);
    begin(OBS_ROW,P_C_PLACE,1,1,4500);frame.block_count=0;poll(14500);
    assert(g_mission.state==M_FAILED && g_mission.raw_error==0x75002);
    puts("PASS folded survey: fresh frames, partial row, C/T projection, conflicting bases, zero-ring timeout");
}
