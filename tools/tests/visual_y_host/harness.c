#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "main.h"
#include "FreeRTOS.h"
#include "bsp_can.h"
#include "6020_pid.h"
#include "chassis_can.h"
#include "visual_y_align.h"
#include "pi_link.h"
#include "ops_navigation.h"
#include "robot_control_config.h"
#include "X_V2.h"
extern pid_struct_t gimbal_yaw_speed_pid;
CAN_HandleTypeDef hcan1={CAN1};
uint32_t tick=1000,host_primask;
#ifndef REAL_XY
volatile uint32_t g_pi_rx_errors;
#endif
volatile control_mode_t g_control_mode=CONTROL_MODE_AUTO;
volatile uint8_t g_tower_mode_active;
volatile int16_t g_6020_voltage_cmd;
#ifndef REAL_XY
volatile ops_nav_command_t g_ops_goal;
volatile ops_nav_debug_t g_ops_nav;
#endif
static pi_target_t target={.valid=1,.source_type=7,.task=PI_TASK_BLOCK,.color=1,.task_generation=1,.dy=100};
static uint8_t online=1,pending,auto_position=1,auto_gimbal=1;
static int suspended, motor_signed_rpm10, speed_calls,stop_calls,read_calls;
#ifdef REAL_XY
static int step_calls, step_deci, pending_limit;
static uint32_t query_tick;
#endif
static int16_t gm_voltage;
static unsigned gm_raw=4779;
static int32_t motor_pos;
static CAN_RxHeaderTypeDef rx;
static uint8_t data[8];
static const char *scenario;
uint32_t HAL_GetTick(void) { return tick; }
void vTaskSuspendAll(void) { assert(!host_primask);suspended++; }
int xTaskResumeAll(void) { assert(suspended);suspended--;return 0; }
#ifndef REAL_XY
void pi_link_get_control_target(pi_target_t *out) { *out=target; }
uint8_t pi_link_heartbeat_online(void) { return online; }
#endif
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *c,CAN_FilterTypeDef *f) {(void)c;(void)f;return HAL_OK;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *c) {(void)c;return 3;}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *c,CAN_TxHeaderTypeDef *h,uint8_t *d,uint32_t *box) {
 (void)c;*box=1;assert(host_primask);
 if(h->IDE==CAN_ID_STD) { assert(h->StdId==0x1ff);gm_voltage=(int16_t)((d[6]<<8)|d[7]);return HAL_OK; }
 assert(suspended);
#ifdef REAL_XY
#if CPI_KEY_CHASSIS_XY
 assert(!"Unexpected extended CAN command in chassis XY");
#endif
 if(d[0]==0xFD) {
   assert(g_visual_y_supervised && h->DLC==8 && tick!=query_tick);
   if(h->ExtId==0x600) {
    assert(!pending_limit && d[1]<=1 && ((d[2]<<8)|d[3])==100 && ((d[4]<<8)|d[5])==100);
    pending_limit=((d[6]<<8)|d[7])*(d[1]?-1:1);
    assert(pending_limit && abs(pending_limit)<=200);
   } else {
    assert(h->ExtId==0x601 && pending_limit && !d[1] && !d[2] && !d[3]);
    assert(d[4]>=30 && d[4]<=180 && d[5]==2 && d[6]==0 && d[7]==0x6b);
    step_deci=d[4]*(pending_limit<0?-1:1);
    motor_signed_rpm10=pending_limit;pending_limit=0;step_calls++;
   }
   return HAL_OK;
 }
 if(d[0]==0xF6) assert(!g_visual_y_supervised);
#endif
 assert(h->ExtId==0x600);
 if(d[0]==0xF6) {
   assert(h->DLC==8 && d[7]==0x6b && d[1]<=1 && ((d[2]<<8)|d[3])==100);
   motor_signed_rpm10=((d[4]<<8)|d[5])*(d[1]?-1:1);speed_calls++;
   assert(abs(motor_signed_rpm10)<=200);
 } else if(d[0]==0xFE) { assert(h->DLC==4 && d[1]==0x98);motor_signed_rpm10=0;stop_calls++; }
 else if(d[0]==0x36 || d[0]==0x35 || d[0]==0x3A) {
   assert(h->DLC==2 && d[1]==0x6b);
#ifdef REAL_XY
   static uint32_t last_query;
   if(read_calls) assert((uint32_t)(tick-last_query)>=10U);
   query_tick=last_query=tick;
   if(d[0]==0x3A) assert(g_visual_y.flags_queries && g_visual_y_supervised);
   else assert(d[0]==(g_visual_y.polls>g_visual_y.vel_polls ? 0x36 : 0x35));
#endif
   read_calls++;
 }
 else assert(d[0]==0xF3);
 return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *c,uint32_t f) {(void)c;return pending && f==1;}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *c,uint32_t f,CAN_RxHeaderTypeDef *h,uint8_t *d) {
 (void)c;(void)f;*h=rx;memcpy(d,data,8);pending=0;return HAL_OK;
}
void lift_can_parse_xv2_feedback(uint32_t a,const uint8_t *d,uint8_t n) {(void)a;(void)d;(void)n;}
static void gm_frame(void) {
 CAN_RxHeaderTypeDef h={.StdId=0x208,.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA,.DLC=8};
 uint8_t d[8]={0};d[0]=gm_raw>>8;d[1]=gm_raw;gm6020_accept_feedback(&hcan1,&h,d);
}
static void pos_frame(void) {
 uint32_t mag=motor_pos<0?-(int64_t)motor_pos:motor_pos;
 rx=(CAN_RxHeaderTypeDef){.ExtId=0x600,.IDE=CAN_ID_EXT,.RTR=CAN_RTR_DATA,.DLC=7};
 data[0]=0x36;data[1]=motor_pos<0;data[2]=mag>>24;data[3]=mag>>16;data[4]=mag>>8;data[5]=mag;data[6]=0x6b;
 pending=1;chassis_can_rx_fifo1_callback(&hcan1);
}
static uint8_t step(uint8_t allow) {
 int16_t v=0;uint8_t result=visual_y_align_step(tick,allow,&v);
 assert(!suspended && !host_primask);set_GM6020_motor_voltage(&hcan1,v);return result;
}
static void advance(unsigned ms,uint8_t allow) {
 unsigned i;assert(ms%10==0);
 for(i=0;i<ms;i+=10) {
   tick+=10;target.last_rx_tick=tick;target.seq++;
   if(auto_gimbal)gm_frame();
   if(auto_position)pos_frame();
   step(allow);
 }
}
static void start(void) {
 assert(visual_y_align_start());assert(step(1));assert(g_visual_y.state==VISUAL_Y_WAIT_HOLD);
 advance(240,1);assert(g_visual_y.state==VISUAL_Y_ALIGNING && speed_calls>0);
}
static void stopped(visual_y_state_t state) {
 assert(g_visual_y.state==(uint32_t)state && motor_signed_rpm10==0);
 advance(300,1);assert(g_visual_y.state==(uint32_t)state && motor_signed_rpm10==0);
}
#ifdef TASK_TEST
static jmp_buf done;
static unsigned cycles;
static uint8_t requested,manual_sent;
static void osDelay(unsigned ms) {
 assert(++cycles<4000);
 if(!requested && (
#if CPI_GM6020_POSITION_TEST
  g_gm6020_key_test_state==6U
#else
  cycles==20U
#endif
 )) {
  assert(!speed_calls && !g_visual_y.hold_owned);g_visual_y_trigger=1;requested=1;
 }
 if(g_visual_y.state==VISUAL_Y_ALIGNING && speed_calls) {
  if(!strcmp(scenario,"task_manual") && !manual_sent) {
   assert(gimbal_test_stop());manual_sent=1;
  } else if(strcmp(scenario,"task_manual"))target.dy=0;
 }
 if(manual_sent && !g_visual_y.hold_owned) {
  assert(g_gm6020_test.state==GM6020_TEST_STOPPED && motor_signed_rpm10==0 && !gm_voltage);
  longjmp(done,1);
 }
 if(g_visual_y.state==VISUAL_Y_REACHED) {
  assert(g_visual_y.hold_owned && motor_signed_rpm10==0 && requested);
  longjmp(done,1);
 }
 if(!strcmp(scenario,"task_busy") && g_visual_y.state==VISUAL_Y_BUSY) {
  assert(!speed_calls && !g_visual_y.hold_owned);longjmp(done,1);
 }
 tick+=ms;target.last_rx_tick=tick;target.seq++;
#if CPI_GM6020_POSITION_TEST
 gm_raw=(unsigned)(g_gm6020_test_command.angle_deg*8192.0f/360.0f+0.5f);
 if(!g_gm6020_test_command.request_id)gm_raw=4779;
#else
 gm_raw=4779;
#endif
 gm_frame();pos_frame();
}
#include "tower_actual.inc"
#endif
int main(int argc,char **argv) {
 assert(argc==2);scenario=argv[1];
 assert(!visual_y_align_start());gimbal_PID_init();gm_frame();pos_frame();
#ifdef TASK_TEST
 if(!strcmp(scenario,"task_busy"))g_ops_nav.state=OPS_NAV_RUNNING;
 else g_ops_nav.state=OPS_NAV_IDLE;
 if(!setjmp(done))StartTask06(0);
#else
 visual_y_align_init();target.last_rx_tick=tick;
 if(!CPI_VISUAL_Y_ALIGN_ENABLE) { assert(!visual_y_align_start());assert(!step(1));puts("disabled");return 0; }
 if(!strcmp(scenario,"idle")) {advance(500,1);assert(!speed_calls && !stop_calls && !g_visual_y.hold_owned);}
 else if(!strcmp(scenario,"busy")) {assert(visual_y_align_start());assert(!step(0));assert(g_visual_y.state==VISUAL_Y_BUSY && !speed_calls);}
 else if(!strcmp(scenario,"invalid_source")) {target.source_type=2;assert(visual_y_align_start());step(1);assert(g_visual_y.state==VISUAL_Y_TARGET_LOST && !speed_calls);}
 else if(!strcmp(scenario,"wait_gimbal")) {
  gm_raw=1365;gm_frame();assert(visual_y_align_start());step(1);advance(500,1);
  assert(!speed_calls && g_visual_y.state==VISUAL_Y_WAIT_HOLD && gm_voltage>0);
  gm_raw=4779;advance(240,1);assert(speed_calls && motor_signed_rpm10>0);
 } else if(!strcmp(scenario,"missing_motor")) {
  auto_position=0;tick+=100;gm_frame();target.last_rx_tick=tick;
  assert(visual_y_align_start());step(1);advance(1010,1);stopped(VISUAL_Y_MOTOR_LOST);assert(!speed_calls);
 } else if(!strncmp(scenario,"prepare_",8)) {
  int16_t v=0;online=0;gm_raw=4000;gm_frame();
  if(!strcmp(scenario,"prepare_wait")) {
   tick+=100;assert(visual_y_align_prepare_hold(&v)==0 && !v);gm_frame();
  }
  assert(visual_y_align_prepare_hold(&v)==1 && v>0 && !g_visual_y.hold_owned);
  if(!strcmp(scenario,"prepare_gap")) {
   tick+=100;gm_frame();assert(visual_y_align_prepare_hold(&v)==2 && !v);
   for(unsigned i=0;i<20;i++) {tick+=10;gm_frame();assert(visual_y_align_prepare_hold(&v)==2 && !v);}
  } else if(!strcmp(scenario,"prepare_timeout")) {
   for(unsigned i=0;i<1000;i++) {tick+=10;gm_frame();(void)visual_y_align_prepare_hold(&v);}
   assert(visual_y_align_prepare_hold(&v)==3 && !v);
  } else {
   gm_raw=4779;
   for(unsigned i=0;i<1150;i++) {tick+=10;gm_frame();assert(visual_y_align_prepare_hold(&v)==1);}
   gm_raw=4000;gm_frame();assert(visual_y_align_prepare_hold(&v)==1 && v>0);
  }
  assert(!speed_calls && !stop_calls); /* Pi/OPS-independent hold never commands ID6. */
 } else {
  if(!strcmp(scenario,"negative") || !strcmp(scenario,"boundary_neg"))target.dy=-100;
  if(!strcmp(scenario,"boundary_pos"))target.dy=10;
  if(!strcmp(scenario,"boundary_neg"))target.dy=-10;
  if(!strcmp(scenario,"tick_wrap")) {tick=UINT32_MAX-100;gm_frame();pos_frame();target.last_rx_tick=tick;}
  start();
  if(!strcmp(scenario,"positive"))assert(motor_signed_rpm10==200);
  else if(!strcmp(scenario,"negative"))assert(motor_signed_rpm10==-200);
  else if(!strcmp(scenario,"boundary_pos"))assert(motor_signed_rpm10==20);
  else if(!strcmp(scenario,"boundary_neg"))assert(motor_signed_rpm10==-20);
  else if(!strcmp(scenario,"arrive") || !strcmp(scenario,"tick_wrap")) {
   target.dy=9;advance(230,1);stopped(VISUAL_Y_REACHED);
   gm_raw=4750;advance(10,1);assert(gm_voltage>0 && !motor_signed_rpm10); /* hold stays active */
  } else if(!strcmp(scenario,"single_frame")) {
   target.dy=0;step(1);
   for(unsigned i=0;i<21;i++) {tick+=10;gm_frame();pos_frame();target.last_rx_tick=tick;step(1);}
   assert(g_visual_y.state==VISUAL_Y_ALIGNING);target.seq++;step(1);stopped(VISUAL_Y_REACHED);
  } else if(!strcmp(scenario,"gimbal_disturb")) {
   gm_raw=4000;advance(20,1);assert(!motor_signed_rpm10 && g_visual_y.state==VISUAL_Y_WAIT_HOLD);
   gm_raw=4779;advance(240,1);assert(motor_signed_rpm10>0);
  } else if(!strcmp(scenario,"motor_gap")) {
   for(unsigned i=0;i<10;i++) {tick+=10;gm_frame();}
   pos_frame();target.last_rx_tick=tick;step(1);stopped(VISUAL_Y_MOTOR_LOST);
  } else if(!strcmp(scenario,"motor_timeout")) {
   auto_position=0;advance(100,1);stopped(VISUAL_Y_MOTOR_LOST);
  } else if(!strcmp(scenario,"gimbal_gap")) {
   tick+=100;gm_frame();pos_frame();target.last_rx_tick=tick;step(1);stopped(VISUAL_Y_GIMBAL_LOST);assert(!gm_voltage);
  } else if(!strcmp(scenario,"stop")) {
   assert(visual_y_align_stop());step(1);stopped(VISUAL_Y_STOPPED);assert(g_visual_y.hold_owned);
  } else if(!strcmp(scenario,"release")) {
   visual_y_align_release();assert(!g_visual_y.hold_owned && !motor_signed_rpm10);
   assert(!gimbal_update(4000,0));advance(100,1);assert(!g_visual_y.hold_owned && !motor_signed_rpm10);
  } else if(!strcmp(scenario,"travel_pos") || !strcmp(scenario,"travel_neg")) {
   motor_pos=!strcmp(scenario,"travel_pos")?7060:-7060;target.dy=motor_pos>0?100:-100;
   advance(10,1);stopped(VISUAL_Y_TRAVEL_LIMIT);
  } else if(!strcmp(scenario,"travel_inside_pos") || !strcmp(scenario,"travel_inside_neg")) {
   motor_pos=!strcmp(scenario,"travel_inside_pos")?7040:-7040;target.dy=motor_pos>0?100:-100;
   advance(10,1);assert(g_visual_y.state==VISUAL_Y_ALIGNING);
   assert(motor_pos>0?motor_signed_rpm10>0:motor_signed_rpm10<0);
  } else if(!strcmp(scenario,"travel_total")) {
   motor_pos=6000;advance(10,1);motor_pos=-6000;advance(10,1);
   stopped(VISUAL_Y_TRAVEL_LIMIT);
  } else if(!strcmp(scenario,"reference")) {
   motor_pos=6500;advance(10,1);assert(visual_y_align_stop());step(1);
   assert(visual_y_align_start());step(1);advance(240,1);
   motor_pos=7100;advance(10,1);stopped(VISUAL_Y_TRAVEL_LIMIT);
  } else if(!strcmp(scenario,"timeout")) {advance(10000,1);stopped(VISUAL_Y_TIMEOUT);}
  else if(!strcmp(scenario,"malformed")) {
   auto_position=0;data[6]=0x00;
   for(unsigned i=0;i<11;i++) {tick+=10;gm_frame();target.last_rx_tick=tick;pending=1;chassis_can_rx_fifo1_callback(&hcan1);step(1);}
   stopped(VISUAL_Y_MOTOR_LOST);assert(g_visual_y.position_errors>=11);
  } else if(!strcmp(scenario,"can_drop")) {g_chassis_can_tx_drop_count++;step(1);stopped(VISUAL_Y_CAN_ERROR);}
  else if(!strcmp(scenario,"gimbal_tx_drop")) {g_6020_tx_drop_count++;step(1);stopped(VISUAL_Y_CAN_ERROR);}
  else if(!strcmp(scenario,"motor_reject")) {
   rx=(CAN_RxHeaderTypeDef){.ExtId=0x600,.IDE=CAN_ID_EXT,.RTR=CAN_RTR_DATA,.DLC=3};
   data[0]=0xf6;data[1]=0xe2;data[2]=0x6b;pending=1;chassis_can_rx_fifo1_callback(&hcan1);
   step(1);stopped(VISUAL_Y_CAN_ERROR);
  } else if(!strcmp(scenario,"base_busy")) {step(0);stopped(VISUAL_Y_BUSY);}
  else {
   if(!strcmp(scenario,"offline"))online=0;
   else if(!strcmp(scenario,"color"))target.color=2;
   else if(!strcmp(scenario,"task"))target.task_generation++;
   else if(!strcmp(scenario,"rx_error"))g_pi_rx_errors++;
   else if(!strcmp(scenario,"stale"))target.age_ms=401;
   else assert(!"unknown scenario");
   step(1);stopped(VISUAL_Y_TARGET_LOST);
  }
 }
#endif
 printf("%s PASS\n",scenario);return 0;
}
