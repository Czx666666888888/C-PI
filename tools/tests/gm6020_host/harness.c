#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "bsp_can.h"
#include "6020_pid.h"
#include "chassis_can.h"

extern pid_struct_t gimbal_yaw_speed_pid, gimbal_yaw_angle_pid;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
CAN_HandleTypeDef hcan1={CAN1};
uint32_t host_primask, tick=1000, mailbox_wait, failed_sends;
static uint8_t pending, packet[8];
static uint32_t fifo;
static CAN_RxHeaderTypeDef header;
static int16_t sent;
uint32_t host_tsr,host_box=1;
static unsigned losses, attempts, tx_error, stuck, aborted, age, interleave;
static unsigned fault_fragment,unknown,id5_count[2];
static unsigned poll_attempts,poll_reject;
void can_SendCmd(volatile uint8_t *cmd,uint8_t len);
int host_abort(uint32_t box) {assert(host_primask && box==host_box);aborted++;return 0;}
uint32_t host_tx_status(void) {
 if(stuck) {if(!host_primask) tick++;return 0;}
 if(interleave && !host_primask) {
   uint8_t poll[]={5,0x35,0x6b};
   interleave=0;can_SendCmd(poll,sizeof poll);
 }
 return host_tsr;
}
uint32_t HAL_GetTick(void) { return tick; }
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f) { (void)h;(void)f;return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t f) { (void)h;return pending && f==fifo; }
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t f,CAN_RxHeaderTypeDef *r,uint8_t *b) {
 (void)h;(void)f;*r=header;memcpy(b,packet,8);pending=0;return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) {
 (void)h;if(mailbox_wait){mailbox_wait--;tick++;return 0;}return 1;
}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *r,uint8_t *b,uint32_t *m) {
 (void)h;assert(host_primask && !r->TransmitGlobalTime);
 *m=host_box;
 if(r->IDE==CAN_ID_EXT && (b[0]==0xFD || b[0]==0xC6 || b[0]==0xF3 || b[0]==0xFE)) {
   unsigned part=r->ExtId&255U, result=3U;
   assert((r->ExtId>>8)==5 || ((r->ExtId>>8)==6 && (b[0]==0xFD || b[0]==0xC6 || b[0]==0xFE)));
   assert(part<2 && (b[0]!=0xFD || r->DLC==8));
   id5_count[part]++;
   if(part==fault_fragment) {
     if(unknown) result=0;
     else if(tx_error) result=9;
     else if(losses) {result=5;losses--;}
   }
   host_tsr=CAN_TSR_TME0*host_box | (result<<(host_box==1?0:host_box==2?8:16));
   tick+=age;
   return HAL_OK;
 }
 if(r->IDE==CAN_ID_EXT) {
   if(b[0]==0xAA) {assert((r->ExtId>>8)==0);return HAL_OK;}
   assert(r->ExtId==0x500 && r->DLC==2 && b[0]==0x35 && b[1]==0x6b);
   poll_attempts++;
   if(poll_reject) {--poll_reject;tick++;return 1;}
   return HAL_OK;
 }
 assert(r->DLC==8);
 if(r->StdId==0x200) return HAL_OK;
 assert(r->StdId==0x1ff && r->IDE==CAN_ID_STD);
 if(failed_sends){failed_sends--;tick++;return 1;}
 sent=(int16_t)((b[6]<<8)|b[7]);
 attempts++;
 host_tsr=(CAN_TSR_TME0*host_box) |
    ((tx_error?9U:losses?5U:3U)<<(host_box==1?0:host_box==2?8:16));
 if(losses) losses--;
 tick+=age;
 return HAL_OK;
}
void lift_can_parse_xv2_feedback(uint32_t id,const uint8_t *p,uint8_t n) { (void)id;(void)p;(void)n; }
static void receive(unsigned f,unsigned angle) {
 fifo=f;pending=1;packet[0]=(uint8_t)(angle>>8);packet[1]=(uint8_t)angle;
 if(f==0)HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);else chassis_can_rx_fifo1_callback(&hcan1);
}
static void valid(unsigned f,unsigned angle) {
 header=(CAN_RxHeaderTypeDef){0};header.StdId=0x208;header.DLC=8;receive(f,angle);
}
#if defined(HOST_POSITION_TEST)
#include "position_test.inc"
#elif !defined(HOST_TASK_TEST)
int main(int argc,char **argv) {
 const char *mode=argc>1?argv[1]:"clamp";moto_info_t info;uint32_t epoch,after;
 assert(!gm6020_get_feedback(&info,&epoch));
 set_GM6020_motor_voltage(&hcan1,20000);assert(sent==0);
 gimbal_PID_init();gimbal_goto_30deg();assert(!gimbal_update(0,0));
 valid(0,1000);assert(gm6020_get_feedback(&info,&epoch) && info.rotor_angle==1000);
 attempts=0;
 if(!strcmp(mode,"id5_frames")) {
   uint8_t move[]={5,0xfd,0,3,32,3,32,0x3a,0x98,0,0,0x1c,0x20,2,0,0x6b};
   uint8_t enable[]={5,0xf3,0xab,1,0,0x6b}, stop[]={5,0xfe,0x98,0,0x6b};
   for(unsigned i=0;i<3;i++) {
     host_box=1U<<i;
     for(fault_fragment=0;fault_fragment<2;fault_fragment++) {
       id5_count[0]=id5_count[1]=0;losses=1;
       can_SendCmd(move,sizeof move);
       assert(id5_count[fault_fragment]==2 && id5_count[1-fault_fragment]==1);
     }
   }
   assert(g_id5_tx.ok==12 && g_id5_tx.arbitration==6 && !g_chassis_can_tx_drop_count);
   move[0]=6;
   for(fault_fragment=0;fault_fragment<2;fault_fragment++) {
     id5_count[0]=id5_count[1]=0;losses=1;
     can_SendCmd(move,sizeof move);
     assert(id5_count[fault_fragment]==2 && id5_count[1-fault_fragment]==1);
   }
   assert(g_id6_tx.ok==4 && g_id6_tx.arbitration==2 && g_id5_tx.ok==12);
   fault_fragment=1;tx_error=1;id5_count[0]=id5_count[1]=0;
   can_SendCmd(move,sizeof move);
   assert(id5_count[0]==1 && id5_count[1]==1 && g_id6_tx.last_failed_id==0x601);
   assert(g_id6_tx.error==1 && g_id5_tx.error==0 && g_chassis_can_tx_drop_count==1);
   /* 100 Hz C6 writes: two fragments, then a checked single-frame stop. */
   {
     uint8_t vel[]={6,0xc6,0,1,44,0,240,0,0x17,0x70,0x6b};
     uint8_t halt[]={6,0xfe,0x98,0,0x6b};
     unsigned ok=g_id6_tx.ok;
     tx_error=0;id5_count[0]=id5_count[1]=0;
     for(unsigned i=0;i<100;i++) {
       tick+=10;losses=(i==50);
       can_SendCmd(vel,sizeof vel);
     }
     assert(id5_count[0]==100 && id5_count[1]==101 && g_id6_tx.ok-ok==200);
     fault_fragment=0;losses=1;can_SendCmd(halt,sizeof halt);
     assert(id5_count[0]==102 && g_id6_tx.ok-ok==201 && g_chassis_can_tx_drop_count==1);
     fault_fragment=1;tx_error=1;
   }
   move[0]=5;id5_count[0]=id5_count[1]=0;
   can_SendCmd(move,sizeof move);
   assert(id5_count[0]==1 && id5_count[1]==1 && g_id5_tx.error==1 && g_id5_tx.last_failed_id==0x501);
   fault_fragment=0;tx_error=0;unknown=1;
   can_SendCmd(move,sizeof move);
   assert(id5_count[0]==2 && id5_count[1]==1 && g_id5_tx.unknown==1);
   unknown=0;losses=99;
   can_SendCmd(enable,sizeof enable);
   assert(id5_count[0]==8 && g_id5_tx.last_failed_cmd==0xf3);
   losses=0;stuck=1;
   can_SendCmd(stop,sizeof stop);
   assert(aborted==1 && g_id5_tx.timeout==1 && g_id5_tx.last_failed_cmd==0xfe);
   stuck=0;age=2;
   can_SendCmd(move,sizeof move);
   assert(id5_count[1]==1 && g_id5_tx.timeout==2 && g_chassis_can_tx_drop_count==6);
   assert(g_can_command_drops==6);
   {
     uint8_t poll[]={5,0x35,0x6b}, wheels[41]={0,0xAA,0,41};
     for(unsigned j=0;j<4;j++) {
       wheels[4+9*j]=j+1;wheels[5+9*j]=0xF6;wheels[12+9*j]=0x6B;
     }
     wheels[40]=0x6B;
     mailbox_wait=5;can_SendCmd(poll,sizeof poll);
     assert(poll_attempts==1 && g_chassis_can_tx_drop_count==6);
     poll_reject=7;can_SendCmd(poll,sizeof poll);
     assert(poll_attempts==7 && poll_reject==1 && g_chassis_can_tx_drop_count==7);
     assert(g_can_command_drops==6 && g_can_drop_addr==5 && g_can_drop_cmd==0x35);
     mailbox_wait=6;can_SendCmd(wheels,sizeof wheels);
     assert(g_chassis_can_tx_drop_count==8 && g_can_command_drops==6);
     wheels[5]=0xFD;mailbox_wait=5;can_SendCmd(wheels,sizeof wheels);
     assert(g_chassis_can_tx_drop_count==9 && g_can_command_drops==7);
   }
 } else if(!strcmp(mode,"shared")) {
   unsigned i;
   for(i=0;i<3;i++) {
     host_box=1U<<i;losses=2;interleave=1;
     set_GM6020_motor_voltage(&hcan1,-5000);assert(sent==-5000 && !host_primask);
     assert(!interleave);
   }
   assert(attempts==9 && g_gm_tx.ok==3 && g_gm_tx.arbitration==6 && !g_6020_tx_drop_count);
 } else if(!strcmp(mode,"exhaust")) {
   losses=99;set_GM6020_motor_voltage(&hcan1,-5000);
   assert(attempts==6 && g_gm_tx.arbitration==6 && g_6020_tx_drop_count==1);
   losses=1;set_GM6020_motor_voltage(&hcan1,0);
   assert(attempts==8 && sent==0 && g_6020_tx_drop_count==1);
   age=1;losses=99;
   set_GM6020_motor_voltage(&hcan1,-5000);
   assert(attempts==10 && g_6020_tx_drop_count==2);
 } else if(!strcmp(mode,"stuck")) {
   stuck=1;set_GM6020_motor_voltage(&hcan1,-5000);
   assert(aborted==1 && attempts==1 && g_6020_tx_drop_count==1 && !host_primask);
 } else if(!strcmp(mode,"stale_retry")) {
   tick+=99;age=1;losses=1;
   set_GM6020_motor_voltage(&hcan1,-5000);
   assert(attempts==2 && sent==0 && !g_gm_tx.ok);
 } else if(!strcmp(mode,"tx_error")) {
   tx_error=1;host_primask=1;
   set_GM6020_motor_voltage(&hcan1,-5000);
   assert(attempts==1 && g_gm_tx.error==1 && g_6020_tx_drop_count==1 && host_primask);
 } else if(!strcmp(mode,"brake")) {
   gimbal_goto_zero();
   assert(gimbal_update(0,40)<0);assert(gimbal_yaw_speed_pid.ref==0);
   assert(gimbal_update(0,-40)>0);assert(gimbal_yaw_speed_pid.ref==0);
   assert(gimbal_update(0,0)==0);
   tick+=100;assert(gimbal_update(0,40)==0);
   valid(0,0);assert(gimbal_update(0,40)==0); /* No automatic rearm. */
 } else if(!strcmp(mode,"soft_band")) {
   gimbal_goto_zero();
   assert(gimbal_update(15,0)==0 && gimbal_yaw_speed_pid.ref==0);
   assert(gimbal_update(8192-15,0)==0 && gimbal_yaw_speed_pid.ref==0);
   assert(gimbal_update(16,0)<0 && gimbal_yaw_speed_pid.ref>-0.301f);
   assert(gimbal_update(8192-16,0)>0 && gimbal_yaw_speed_pid.ref<0.301f);
   assert(gimbal_update(8191,40)<0); /* Wrap-adjacent angle still brakes. */
 } else if(!strcmp(mode,"speed_cap")) {
   assert(gimbal_yaw_angle_pid.kp==0.3f && gimbal_yaw_angle_pid.kd==0);
   assert(gimbal_yaw_speed_pid.kp==50 && gimbal_yaw_speed_pid.kd==0);
   assert(gimbal_yaw_angle_pid.ki==0 && gimbal_yaw_speed_pid.ki==0);
   assert(gimbal_yaw_angle_pid.out_max==20);
   gimbal_goto_zero();
   assert(gimbal_update(3000,0)<0 && gimbal_yaw_speed_pid.ref==-20);
   assert(gimbal_update(5192,0)>0 && gimbal_yaw_speed_pid.ref==20);
 } else if(!strcmp(mode,"arrival_speed")) {
   gimbal_goto_zero();
   assert(!gimbal_is_target_reached(0,INT16_MIN));
   assert(!gimbal_is_target_reached(0,-81));assert(!gimbal_is_target_reached(0,81));
   assert(gimbal_is_target_reached(0,0));
   assert(gimbal_update(0,INT16_MIN)==25000);
 } else
 if(!strcmp(mode,"clamp")) {
   int values[]={INT16_MIN,-30000,-25000,-123,0,123,25000,30000,INT16_MAX};unsigned i;
   for(i=0;i<sizeof(values)/sizeof(values[0]);i++) {
     int expected=values[i]>25000?25000:values[i]<-25000?-25000:values[i];
     set_GM6020_motor_voltage(&hcan1,(int16_t)values[i]);assert(sent==expected);
   }
   assert(gimbal_yaw_speed_pid.out_max==25000);
   assert(pid_calc(&gimbal_yaw_speed_pid,10000,-10000)==25000);
   assert(pid_calc(&gimbal_yaw_speed_pid,-10000,10000)==-25000);
 } else if(!strcmp(mode,"deadline")) {
   tick+=99;assert(gm6020_get_feedback(0,0));set_GM6020_motor_voltage(&hcan1,123);assert(sent==123);
   tick++;assert(!gm6020_get_feedback(0,0));set_GM6020_motor_voltage(&hcan1,123);assert(sent==0);
 } else if(!strcmp(mode,"mailbox")) {
   tick+=99;mailbox_wait=1;set_GM6020_motor_voltage(&hcan1,123);assert(sent==0);
 } else if(!strcmp(mode,"retry")) {
   tick+=99;failed_sends=1;set_GM6020_motor_voltage(&hcan1,123);assert(sent==0);
 } else if(!strcmp(mode,"resume")) {
   gimbal_goto_30deg();assert(gimbal_update(1000,0)!=0);
   tick+=100;assert(!gimbal_update(1000,0));assert(!gimbal_is_target_reached(683,0));
   valid(0,1000);assert(!gimbal_update(1000,0));
   gimbal_goto_30deg();assert(gimbal_update(1000,0)!=0);
 } else if(!strcmp(mode,"gap")) {
   gimbal_goto_30deg();tick+=100;valid(1,1000);
   assert(gm6020_get_feedback(0,&after) && after!=epoch);
   assert(!gimbal_update(1000,0));gimbal_goto_30deg();assert(gimbal_update(1000,0)!=0);
 } else if(!strcmp(mode,"fifo1")) {
   tick+=99;valid(1,4096);assert(gm6020_get_feedback(&info,&after));assert(info.rotor_angle==4096 && epoch==after);
   tick+=99;assert(gm6020_get_feedback(0,0));
 } else if(!strcmp(mode,"invalid")) {
   unsigned f,k;for(f=0;f<2;f++)for(k=0;k<5;k++) {
     tick+=99;header=(CAN_RxHeaderTypeDef){0};header.StdId=0x208;header.DLC=8;
     if(k==0)header.DLC=7;
     if(k==1)header.RTR=CAN_RTR_REMOTE;
     if(k==2)header.IDE=CAN_ID_EXT;
     if(k==3)header.StdId=0x209;
     receive(f,k==4?8192:1000);tick++;assert(!gm6020_get_feedback(0,0));valid(0,1000);
   }
 } else if(!strcmp(mode,"wrap")) {
   tick=UINT32_MAX-50;valid(0,1000);tick=48;assert(gm6020_get_feedback(0,0));tick=49;assert(!gm6020_get_feedback(0,0));
 } else if(!strcmp(mode,"irq")) {
   host_primask=1;assert(gm6020_get_feedback(0,0));assert(host_primask==1);
   host_primask=0;assert(gm6020_get_feedback(0,0));assert(host_primask==0);
 } else assert(!"unknown scenario");
 puts(mode);return 0;
}
#else
#include "tower_test.inc"
#endif
