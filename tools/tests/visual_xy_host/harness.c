/* Real protocol, navigation, Y/XY controllers, motor encoders and X_V2 frames.
 * Deterministic observations, NOT a mechanical or camera plant simulation. */
#define REAL_XY
#define main visual_y_unused_main
#include "../visual_y_host/harness.c"
#undef main
#include "visual_xy_test.h"
volatile uint8_t g_auto_red_grab_done;
static uint16_t seq=1;
static float px,py,yaw,vx,vy,wz;
static uint8_t usb=1;
static unsigned task_count, rpm10;
static uint8_t wire_speed=1, wire_position=1, wrong_speed_id;
static uint8_t ack_enabled=1, ack_status;
static uint8_t wire_pi=1,wire_ops=1,wire_gm=1,wire_motor=1;
static uint16_t crc16(const uint8_t *p,unsigned n) {
 uint16_t c=65535;while(n--) {c^=(uint16_t)*p++<<8;for(unsigned j=0;j<8;j++)c=(uint16_t)((c<<1)^((c&32768)?0x1021:0));}return c;
}
uint8_t USB_CPI_IsConfigured(void) {return usb;}
int USB_CPI_TrySend(const uint8_t *p,uint16_t n) {
 unsigned offset=0;
 while(offset+9U<=n) {if(p[offset+3]==5) {assert(p[offset+7]==2 || p[offset+7]==3);task_count++;}offset+=p[offset+6]+9U;}
 return 0;
}
static void send_frame(unsigned type,const uint8_t *payload,unsigned n,int bad) {
 uint8_t b[255]={0xa5,0x5a,1};uint16_t c;
 b[3]=type;b[4]=seq;b[5]=seq>>8;seq++;b[6]=n;memcpy(b+7,payload,n);c=crc16(b,n+7);
 b[n+7]=c;b[n+8]=c>>8;if(bad)b[n+8]^=1;
 for(unsigned i=0;i<n+9;i++)pi_link_rx_byte_isr(b[i]);
 pi_link_process();
}
static void hb(void) {const uint8_t p[4]={0};send_frame(1,p,4,0);}
static void visual(int dx,int dy,unsigned color,int bad) {
 if(g_pi_task_info.active_task==PI_TASK_RING) {
  /* Desired ring is the last observation, not the middle or first one. */
  uint8_t p[16]={0,0,0,3,120,0,0,0,200,0,0,0,dx,dx>>8,dy,dy>>8};
  send_frame(7,p,sizeof(p),bad);return;
 }
 uint8_t p[9]={0,0,1,0};p[4]=color;p[5]=dx;p[6]=dx>>8;p[7]=dy;p[8]=dy>>8;send_frame(7,p,9,bad);
}
static void pose_frame(void) {
 uint8_t p[14]={0x5c},c=255;memcpy(p+1,&px,4);memcpy(p+5,&py,4);memcpy(p+9,&yaw,4);
 for(unsigned i=0;i<13;i++){c^=p[i];for(unsigned j=0;j<8;j++)c=(uint8_t)((c>>1)^((c&1U)?0x8c:0));}
 p[13]=c;for(unsigned i=0;i<14;i++)ops_nav_rx_byte_isr(p[i],tick);
}
static void ack_task(void) {
 if(ack_enabled && g_pi_task_info.state==PI_TASK_WAIT_ACK) {
  uint8_t p[5]={(uint8_t)g_pi_task_info.request_seq,(uint8_t)(g_pi_task_info.request_seq>>8),g_pi_task_info.requested_task,ack_status?0:g_pi_task_info.requested_task,ack_status};send_frame(8,p,5,0);
 }
}
static uint8_t terminal(void) {return g_visual_xy.state>=VISUAL_XY_REACHED;}
static void cycle(int dx,int dy,unsigned color) {
 int16_t v;
 tick+=10;
 if(wire_pi) {
  hb();ack_task();
  /* Scenarios specify desired control errors. Encode the corresponding
   * 640x480 camera-center wire coordinates for KEY blocks and match alignment. */
  if(g_visual_xy.runtime_request || g_pi_task_info.active_task==PI_TASK_BLOCK) {
   dx-=30;dy-=20;
  }
  visual(dx,dy,color,0);
 }
 if(wire_ops)pose_frame();
 if(wire_gm)gm_frame();
 if(wire_motor) {
  if(wire_position) pos_frame();
  if(wire_speed) {
   rx=(CAN_RxHeaderTypeDef){.ExtId=wrong_speed_id?0x601:0x600,.IDE=CAN_ID_EXT,.RTR=CAN_RTR_DATA};
   rx.DLC=5;data[0]=0x35;data[1]=0;data[2]=rpm10>>8;data[3]=rpm10;data[4]=0x6b;
   pending=1;chassis_can_rx_fifo1_callback(&hcan1);
  }
 }
 (void)ops_nav_receive_pose(tick);
 visual_xy_test_poll(tick,1);
 ops_nav_step(tick,1,&vx,&vy,&wz);
 visual_xy_test_poll(tick,1);
 if(!visual_xy_test_drive_permitted(tick))vx=vy=wz=0;
 if(CPI_KEY_CHASSIS_XY || g_visual_xy.runtime_request) {
 uint8_t status=visual_y_chassis_hold(&v);
 if(status>=2)g_visual_xy.hold_fault=status;
 } else {
 int16_t prepared=0;
 if(!g_visual_y.hold_owned) {
  uint8_t status=visual_y_align_prepare_hold(&prepared);
  if(status>=2)g_visual_xy.hold_fault=status;
 }
 if(!visual_y_align_step(tick,visual_xy_test_y_permitted(tick) && !g_visual_xy.hold_fault,&v))v=prepared;
 }
 set_GM6020_motor_voltage(&hcan1,v);
 assert(!(motor_signed_rpm10 && (vx || vy || wz)));
 assert(!g_gm6020_test_command.request_id); /* No full GM6020 test goal submitted. */
}
static void setup_xy(void) {
 pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
 visual_y_align_init();visual_xy_test_init(tick);
 for(unsigned i=0;i<150 && g_visual_xy.state!=VISUAL_XY_RUNNING;i++)cycle(50,40,1);
 assert(g_visual_xy.state==VISUAL_XY_RUNNING && task_count==1);
 for(unsigned i=0;i<3;i++)cycle(50,40,1);
 assert(vx>0 && !speed_calls && !g_visual_y.zero_valid && g_visual_y.hold_ready);
}
static void verify_stopped(void) {
 for(unsigned i=0;i<10;i++)cycle(50,40,1);
 assert(terminal() && vx==0 && vy==0 && wz==0 && motor_signed_rpm10==0);
 uint32_t xr=g_visual_xy.x_request,yr=g_visual_xy.y_request;
 for(unsigned i=0;i<70;i++)cycle(50,40,1);
 assert(vx==0 && !motor_signed_rpm10 && g_visual_xy.x_request==xr && g_visual_xy.y_request==yr);
}
static void check_hold(void) {
 assert(g_visual_xy.aligned && g_visual_xy.state==VISUAL_XY_RUNNING && !g_visual_xy.loss);
 assert(!vx && !vy && !wz && !motor_signed_rpm10 && g_visual_y.zero_valid);
 assert(task_count==1 && !visual_xy_runtime_start(tick));
}
static void stop_hold(void) {
 check_hold();
 g_visual_xy_stop=1;cycle(0,0,1);
 assert(g_visual_xy.state==VISUAL_XY_STOPPED && !g_visual_xy.aligned);
 verify_stopped();
}
static void ring_frames(int x0,int x1,int x2,unsigned n,int expected) {
 pi_target_t t;
 uint8_t p[]={0,0,0,n,x0,x0>>8,0,0,x1,x1>>8,0,0,x2,x2>>8,0,0};
 for(unsigned i=0;i<7;i++) {tick+=60;hb();send_frame(7,p,4+4*n,0);}
 pi_link_get_control_target(&t);
 if(expected==999) assert(!t.valid);
 else assert(t.valid && t.task==PI_TASK_RING && t.dx==expected);
}
static void auto_blocks(int a,int b,unsigned second,int expected) {
 pi_target_t t;
 uint8_t p[]={0,0,second?2:1,0,5,a,a>>8,236,255,second,b,b>>8,236,255};
 for(unsigned i=0;i<7;i++) {tick+=60;hb();send_frame(7,p,second?14:9,0);}
 pi_link_get_control_target(&t);
 if(expected==999) assert(!t.valid);
 else assert(t.valid && t.color==5 && t.dx==expected && t.dy==-20);
}
int main(int argc,char **argv) {
#if CPI_KEY_CHASSIS_XY
 wire_motor=0;
#endif
 assert(argc==2);const char *mode=argv[1];
 if(!strcmp(mode,"limited_goal")) {
  for(unsigned i=0;i<30;i++) {tick+=10;pose_frame();(void)ops_nav_receive_pose(tick);}
  assert(g_ops_pose.valid);
  assert(!ops_nav_move_to_limited(.1f,0,0,.001f,30000));
  assert(!ops_nav_move_to_limited(.1f,0,0,1.0f,30000));
  assert(!ops_nav_move_to_limited(.1f,0,0,.05f,0));
  uint32_t id=ops_nav_move_to_limited(.1f,0,0,.05f,30000);
  assert(id && g_ops_goal.max_speed_mps==.05f && g_ops_goal.timeout_ms==30000);
  ops_nav_step(tick,1,&vx,&vy,&wz);assert(g_ops_nav.ack_id==id);
  assert(ops_nav_stop());ops_nav_step(tick,1,&vx,&vy,&wz);
  id=ops_nav_move_to(.1f,0,0);assert(id && g_ops_goal.max_speed_mps==.5f && g_ops_goal.timeout_ms==20000);
  puts("limited_goal PASS");return 0;
 }
 if(!strcmp(mode,"auto_blocks")) {
  pi_filter_config_t filter={320,240,12};pi_link_configure_filter(&filter);hb();
  assert(pi_link_request_task(PI_TASK_BLOCK));pi_link_process();ack_task();
  pi_selection_t s={PI_SELECT_RAW,5,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  pi_link_select_block(&s);
  auto_blocks(120,-32,5,-32); /* nearer requested block is second */
  auto_blocks(-32,120,5,-32); /* order does not matter */
  auto_blocks(0,-40,5,-40);   /* nearest to gripper, not image centre */
  { /* Red at image centre, black at (380,240) and (250,260). */
    uint8_t p[]={0,0,3,0,1,0,0,0,0,5,60,0,0,0,5,186,255,236,255};
    pi_target_t t;tick+=60;hb();send_frame(7,p,sizeof(p),0);
    pi_link_get_alignment_target(&t,1);
    assert(t.valid && t.color==5 && t.dx==-40 && t.dy==0);
  }
  auto_blocks(180,0,0,180);   /* one far target */
  auto_blocks(120,-30,1,120); /* nearer wrong colour, jump exceeds 24 px */
  auto_blocks(120,119,1,120); /* no minimum spacing */
  auto_blocks(-40,-20,5,999); /* equal gripper distances invalidate the lock */
  assert(pi_link_raw_lock_lost());
  auto_blocks(-31,0,0,999);   /* old request stays invalid */
  pi_link_select_block(&s);auto_blocks(-31,0,0,-31);
  assert(!pi_link_raw_lock_lost());
  { pi_target_t newest,filtered;
    tick+=60;hb();visual(-23,-20,5,0);
    pi_link_get_raw_target(&newest);pi_link_get_control_target(&filtered);
    assert(newest.valid && newest.dx==-23 && filtered.valid && filtered.dx==-23);
    { const uint8_t empty[4]={0};
      tick+=60;hb();send_frame(7,empty,4,0);pi_link_get_raw_target(&newest);
      assert(!newest.valid && pi_link_raw_lock_lost() && pi_link_rearm_empty_raw(&newest));
      pi_link_get_control_target(&filtered);assert(!filtered.valid);
      tick+=60;hb();visual(-23,-20,5,0);assert(!pi_link_rearm_empty_raw(&newest));
      pi_link_get_raw_target(&newest);assert(newest.valid && newest.color==5);
    }
    tick+=60;hb();visual(-23,-20,1,0);pi_link_get_raw_target(&newest);assert(!newest.valid);
    assert(!pi_link_rearm_empty_raw(&newest));
    pi_link_select_block(&s);pi_link_get_raw_target(&newest);assert(!newest.valid);
  }
  s.enabled=PI_SELECT_AUTO;pi_link_select_block(&s);
  { pi_target_t t;tick+=60;hb();visual(-40,-20,5,0);
    pi_link_get_control_target(&t);assert(!t.valid); /* stations still need consensus */
    pi_link_select_block(&s);
  }
  {
   pi_target_t t;
   uint8_t empty[]={0,0,0,0};
   tick+=30;hb();visual(-40,-20,5,0);
   tick+=30;send_frame(7,empty,sizeof(empty),0);
   assert(pi_link_block_paused() && g_pi_filter_info.support==1);
   tick+=30;visual(-39,-20,5,0);assert(g_pi_filter_info.support==2);
   tick+=30;send_frame(7,empty,sizeof(empty),0);
   tick+=30;visual(-36,-20,5,0);pi_link_get_control_target(&t);
   assert(t.valid && t.dx==-36 && !pi_link_block_paused());
   tick+=30;send_frame(7,empty,sizeof(empty),0);pi_link_get_control_target(&t);
   assert(!t.valid && pi_link_block_paused() && g_pi_filter_info.support==3);
   for(int i=0;i<6;i++){tick+=60;hb();send_frame(7,empty,sizeof(empty),0);}
   assert(!pi_link_block_paused() && !g_pi_filter_info.support);
   tick+=30;visual(-36,-20,5,0);pi_link_get_control_target(&t);
   assert(!t.valid && g_pi_filter_info.support==1);
   tick+=30;send_frame(7,empty,sizeof(empty),0);
   tick+=30;visual(-36,-20,1,0);assert(!pi_link_block_paused() && !g_pi_filter_info.support);
   pi_link_select_block(&s);
  }
  auto_blocks(0,-40,5,-40);   /* gripper and image centre disagree */
  auto_blocks(-40,-30,5,999); /* two continuations */
  pi_link_select_block(&s);auto_blocks(60,-30,1,60);
  puts("automatic raw and station locks PASS");return 0;
 }
 if(!strcmp(mode,"stack_first")) {
  pi_selection_t s={PI_SELECT_STACK,5,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  uint8_t empty[]={0,0,0,0};
  pi_target_t t;
  setup_xy();g_visual_xy_stop=1;cycle(0,0,1);wire_pi=0;
  pi_link_select_block(&s);assert(visual_xy_runtime_start(tick));
  tick+=1;hb();visual(-90,-20,5,0);
  pi_link_get_control_target(&t);assert(t.valid && t.color==5 && g_pi_filter_info.support==1);
  cycle(0,0,0);cycle(0,0,0);
  assert(g_visual_xy.state==VISUAL_XY_RUNNING && vx<0);
  uint32_t id=g_visual_xy.x_request;
  send_frame(7,empty,sizeof empty,0);
  for(int i=0;i<15;i++) {
   hb();cycle(0,0,0);assert(pi_link_block_paused() && !vx && !vy && !wz);
  }
  visual(-89,-20,5,0);cycle(0,0,0);
  assert(!pi_link_block_paused() && g_visual_xy.x_request==id && vx<0);
  send_frame(7,empty,sizeof empty,0);tick+=151;assert(!pi_link_block_paused());
  pi_link_select_block(&s);visual(-40,-20,1,0);
  pi_link_get_control_target(&t);assert(!t.valid);
  pi_link_select_block(&s);visual(-40,-20,5,0);tick+=10;visual(100,-20,5,0);
  pi_link_get_control_target(&t);assert(!t.valid);
  tick+=10;visual(100,-20,5,0);pi_link_get_control_target(&t);assert(!t.valid);
  puts("PASS stack first frame, XY, 150ms gap, wrong colour and neighbour");return 0;
 }
 if(!strcmp(mode,"station_gap")) {
  pi_selection_t s={PI_SELECT_AUTO,5,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  uint8_t empty[]={0,0,0,0};
  setup_xy();g_visual_xy_stop=1;cycle(0,0,1);
  pi_link_select_block(&s);wire_pi=0;
  assert(visual_xy_runtime_start(tick));
  for(int i=0;i<40;i++){hb();visual(-110,-20,5,0);cycle(0,0,0);}
  assert(g_visual_xy.state==VISUAL_XY_RUNNING && vx<0);
  uint32_t request=g_visual_xy.x_request;
  for(int i=0;i<10;i++){
   hb();send_frame(7,empty,sizeof(empty),0);cycle(0,0,0);
   assert(pi_link_block_paused() && !vx && !vy && !wz && !terminal());
  }
  hb();visual(-109,-20,5,0);cycle(0,0,0);
  assert(!pi_link_block_paused() && vx<0 && request==g_visual_xy.x_request);
  for(int i=0;i<37;i++){hb();send_frame(7,empty,sizeof(empty),0);cycle(0,0,0);}
  assert(!vx && !vy && !wz && terminal());
  puts("station empty pause, resume and expiry PASS");return 0;
 }
 if(!strcmp(mode,"raw_first") || !strcmp(mode,"raw_aligned")) {
  pi_selection_t s={PI_SELECT_RAW,5,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  pi_target_t t;
  setup_xy();g_visual_xy_stop=1;cycle(0,0,1);
  assert(g_visual_y.hold_ready && g_visual_xy.state==VISUAL_XY_STOPPED);
  pi_link_select_block(&s);wire_pi=0;
  if(!strcmp(mode,"raw_aligned")) {
   visual(-36,-14,5,0);assert(visual_xy_runtime_start(tick));
   for(unsigned i=0;i<30 && !terminal();i++) {hb();cycle(0,0,0);assert(!vx && !vy);}
   assert(g_visual_xy.state==VISUAL_XY_REACHED && g_ops_goal.command==2);
   puts("raw aligned -6,+6 stops without second dwell PASS");return 0;
  }
  visual(-150,-28,5,0); /* one frame, gripper error -120,-8 beyond former gate */
  pi_link_get_control_target(&t);assert(t.valid && g_pi_filter_info.support==1);
  assert(visual_xy_runtime_start(tick));
  cycle(0,0,0);cycle(0,0,0);
  assert(vx<0 && !vy && g_visual_xy.state==VISUAL_XY_RUNNING);
  for(unsigned i=0;i<42;i++) {hb();cycle(0,0,0);}
  assert(!vx && !vy && terminal());
  puts("raw first frame drive and stale stop PASS");return 0;
 }
 if(!strcmp(mode,"c_ring_single")) {
  pi_selection_t s={PI_SELECT_C_RING,0,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  /* Actual Pi wire coordinates, C3 (203,285) and intermittent C2 (50,302). */
  uint8_t one[]={0,0,0,129,139,255,211,255,3};
  uint8_t two[]={0,0,0,130,139,255,211,255,242,254,194,255,11};
  uint8_t rev[]={0,0,0,130,242,254,194,255,139,255,211,255,14};
  setup_xy();g_visual_xy_stop=1;cycle(0,0,1);wire_pi=0;
  assert(pi_link_request_task(PI_TASK_RING));pi_link_process();ack_task();
  pi_link_select_ring(&s,2,7);
  tick+=10;hb();send_frame(7,one,sizeof(one),0);
  assert(pi_link_c_ring_locked() && visual_xy_runtime_start_yaw(tick,0.f));
  cycle(0,0,0);cycle(0,0,0);
  assert(g_visual_xy.state==VISUAL_XY_RUNNING && vx<0);
  for(unsigned i=0;i<60;i++) {
   pi_target_t t;
   hb();send_frame(7,i%3==0?two:i%3==1?rev:one,i%3==2?sizeof(one):sizeof(two),0);
   cycle(0,0,0);pi_link_get_control_target(&t);
   assert(pi_link_c_ring_locked() && t.valid && t.dx==-117 && t.dy==-45);
   assert(g_visual_xy.state==VISUAL_XY_RUNNING && vx<0);
  }
  uint32_t request=g_visual_xy.x_request;
  uint8_t empty[]={0,0,0,0},unknown[]={0,0,0,1,139,255,211,255};
  pi_c_ring_debug_t v;
  one[8]=2;send_frame(7,one,sizeof(one),0);cycle(0,0,0);
  send_frame(7,unknown,sizeof(unknown),0);cycle(0,0,0);
  pi_link_get_c_ring_debug(&v);
  assert(v.locked && !strcmp(v.reason,"CENTER ONLY") && vx<0);
  uint8_t neighbour[]={0,0,0,129,242,254,194,255,2};
  send_frame(7,neighbour,sizeof(neighbour),0);cycle(0,0,0);
  pi_link_get_c_ring_debug(&v);
  assert(pi_link_c_ring_paused() && !strcmp(v.reason,"NEIGHBOR ONLY") && !vx && !vy);
  send_frame(7,unknown,sizeof(unknown),0);cycle(0,0,0);
  assert(vx<0 && request==g_visual_xy.x_request);
  for(unsigned gap=0;gap<2;gap++) {
   uint32_t start=tick;
   for(unsigned i=0;i<15;i++) {
    hb();send_frame(7,empty,sizeof(empty),0);cycle(0,0,0);
    assert(pi_link_c_ring_paused() && pi_link_c_ring_locked() && !vx && !vy && !wz);
    assert(!visual_xy_test_drive_permitted(tick) && !terminal());
   }
   assert(tick-start==150);
   if(!gap) {
    send_frame(7,unknown,sizeof(unknown),0);cycle(0,0,0);
    assert(!pi_link_c_ring_paused() && vx<0 && request==g_visual_xy.x_request);
   } else {
    ++tick;assert(!pi_link_c_ring_paused() && !pi_link_c_ring_locked());
    one[8]=3;send_frame(7,one,sizeof(one),0);cycle(0,0,0);
    assert(!vx && !vy && terminal());
    pi_link_get_c_ring_debug(&v);assert(!strcmp(v.reason,"EMPTY TIMEOUT"));
   }
  }
  puts("C3 single-frame XY, 60 neighbour changes, OCR flicker, 150/151 ms stop/resume PASS");return 0;
 }
 if(!strcmp(mode,"c_ring_first")) {
  pi_selection_t s={PI_SELECT_C_RING,0,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  uint8_t p[]={0,0,0,3,0,0,236,255,100,0,236,255,200,0,236,255};
  setup_xy();g_visual_xy_stop=1;cycle(0,0,1);wire_pi=0;
  assert(pi_link_request_task(PI_TASK_RING));pi_link_process();ack_task();
  pi_link_select_ring(&s,0,7);
  tick+=10;hb();send_frame(7,p,sizeof(p),0);
  assert(pi_link_c_ring_locked() && visual_xy_runtime_start_yaw(tick,1.0f));
  cycle(0,0,0);cycle(0,0,0);
  assert(g_visual_xy.state==VISUAL_XY_RUNNING && vx>0 && wz>0 && g_ops_goal.yaw_deg==1.f);
  for(unsigned i=0;i<42;i++) {hb();cycle(0,0,0);}
  assert(!vx && !vy && terminal());
  puts("C1 first ring frame drives XY and stale data stops PASS");return 0;
 }
 if(!strcmp(mode,"auto_ring")) {
  pi_filter_config_t filter={320,240,12};pi_link_configure_filter(&filter);hb();
  assert(pi_link_request_task(PI_TASK_RING));pi_link_process();ack_task();
  pi_selection_t s={PI_SELECT_AUTO,0,0,0,0,0,CPI_PI_LOC_CLUSTER_RADIUS_PX};
  pi_link_select_ring(&s,2,7);ring_frames(-30,80,-140,3,80);
  ring_frames(80,-30,0,2,80);ring_frames(-30,0,0,1,999);
  pi_link_select_ring(&s,1,7);ring_frames(-90,30,0,2,999);
  ring_frames(80,0,0,1,999);ring_frames(80,-30,0,2,-30);
  pi_link_select_ring(&s,2,6);ring_frames(-30,80,0,2,999);
  pi_link_select_ring(&s,2,4);ring_frames(-30,0,0,1,-30);
  s.enabled=PI_SELECT_C_RING;
  for(unsigned slot=0;slot<3;slot++) {
   uint8_t p[]={0,0,0,3,0,0,0,0,0,0,0,0,0,0,0,0};
   for(int j=0;j<3;j++) {
    uint16_t dx=(uint16_t)(-30+110*(j-(int)slot));
    p[4+4*j]=(uint8_t)dx;p[5+4*j]=(uint8_t)(dx>>8);
   }
   pi_target_t t;
   pi_link_select_ring(&s,slot,7);
   tick+=60;hb();send_frame(7,p,sizeof(p),0);pi_link_get_control_target(&t);
   assert(t.valid && t.dx==-30 && g_pi_filter_info.support==1 && pi_link_c_ring_locked());
  }
  pi_c_ring_debug_t view;
  pi_link_select_ring(&s,0,7);ring_frames(5,-156,175,3,-156);
  pi_link_select_ring(&s,2,7);ring_frames(5,-156,175,3,175);
  pi_link_select_ring(&s,0,3);ring_frames(-30,80,0,2,999);
  pi_link_get_c_ring_debug(&view);assert(!strcmp(view.reason,"PAIR UNKNOWN"));
  pi_link_select_ring(&s,2,7);ring_frames(-100,0,0,1,999);
  {
   pi_target_t t;
   uint8_t one[]={0,0,0,129,146,255,238,255,3};
   uint8_t pair[]={0,0,0,130,146,255,238,255,247,254,235,255,11};
   tick+=60;hb();send_frame(7,one,sizeof(one),0);pi_link_get_c_ring_debug(&view);
   assert(view.single_id==3 && view.locked);
   pi_link_select_ring(&s,0,7);
   tick+=60;hb();send_frame(7,one,sizeof(one),0);assert(!pi_link_c_ring_locked());
   pi_link_get_c_ring_debug(&view);assert(!strcmp(view.reason,"WRONG ID"));
   for(unsigned i=1;i<=3;i++) {
    pi_link_select_ring(&s,i-1,1U<<(i-1));one[8]=i;
    tick+=60;hb();send_frame(7,one,sizeof(one),0);
    assert(pi_link_c_ring_locked() && g_pi_filter_info.support==1);
   }
   uint32_t errors=g_pi_frame_errors;
   one[8]=4;send_frame(7,one,sizeof(one),0);assert(g_pi_frame_errors==errors+1);
   pi_link_select_ring(&s,0,7);
   tick+=60;hb();send_frame(7,pair,sizeof(pair),0);assert(!pi_link_c_ring_locked());
   pi_link_select_ring(&s,2,7);
   tick+=60;hb();send_frame(7,pair,sizeof(pair),0);pi_link_get_control_target(&t);
   pi_link_get_c_ring_debug(&view);
   assert(t.valid && t.dx==-110 && t.dy==-18 && view.locked && view.count==2);
   assert(view.dx==-80 && view.dy==2 && !strcmp(view.reason,"OK"));
  }
  ring_frames(-265,0,0,1,999);assert(!pi_link_c_ring_locked());
  pi_link_get_c_ring_debug(&view);assert(!strcmp(view.reason,"CENTER JUMP"));
  s.enabled=PI_SELECT_T_RING;
  pi_link_select_ring(&s,0,7);ring_frames(-30,80,-140,3,80);
  pi_link_select_ring(&s,2,7);ring_frames(-30,80,-140,3,-140);
  pi_link_select_ring(&s,0,3);ring_frames(-30,80,0,2,999);
  pi_link_select_ring(&s,0,3);ring_frames(-140,-30,0,2,999);
  assert(!pi_link_c_ring_locked());
  {
   pi_target_t t;
   uint8_t pair[]={0,0,0,130,146,255,238,255,247,254,235,255,9};
   tick+=60;hb();send_frame(7,pair,sizeof(pair),0);pi_link_get_control_target(&t);
   assert(t.valid && t.dx==-110 && pi_link_c_ring_locked());
   uint8_t one[]={0,0,0,129,146,255,238,255,3};
   pi_link_select_ring(&s,2,4);
   tick+=60;hb();send_frame(7,one,sizeof(one),0);assert(pi_link_c_ring_locked());
  }
  puts("automatic full/partial rings, T at 0 degrees and C map first frame PASS");return 0;
 }
 if(!strcmp(mode,"ring_order")) {
  pi_filter_config_t filter={320,240,12};pi_link_configure_filter(&filter);hb();
  assert(pi_link_request_task(PI_TASK_RING));pi_link_process();ack_task();
  pi_selection_t s={1,0,-180,180,-80,80,24};
  const int sorted[]={-100,5,110};
  for(int slot=0;slot<3;slot++) {
   pi_link_select_ring(&s,slot,7);
   ring_frames(5,110,-100,3,sorted[slot]); /* all inside, centre is closest */
   ring_frames(-100,5,110,3,sorted[slot]);
  }
  ring_frames(110,5,0,2,110); /* lost left; retain 3, not visible index 3 */
  ring_frames(5,0,0,1,999); /* neighbour cannot inherit lock */
  ring_frames(110,0,0,1,999);
  pi_link_select_ring(&s,1,6);
  ring_frames(5,110,0,2,999); /* partial row ambiguous in broad aperture */
  s.min_dx=-40;s.max_dx=40;
  pi_link_select_ring(&s,1,6);
  ring_frames(110,5,0,2,5); /* occupied 1, visible 2/3 */
  pi_link_select_ring(&s,2,6);
  ring_frames(5,110,0,2,999); /* only window candidate is left of ring 3 */
  pi_link_select_ring(&s,2,4);
  ring_frames(5,0,0,1,5);
  pi_link_select_ring(&s,0,6);
  ring_frames(5,0,0,1,999); /* occupied */
  pi_link_select_ring(&s,1,7);
  ring_frames(5,5,110,3,999);
  ring_frames(5,100,110,3,999); /* full row must never fall back to nearest */
  puts("ring_order PASS");return 0;
 }
 if(!strcmp(mode,"ring_station") || !strcmp(mode,"stack_station")) {
  int ring=!strcmp(mode,"ring_station");
  pi_filter_config_t filter={320,240,12};pi_link_configure_filter(&filter);hb();
  gimbal_PID_init();visual_y_align_init();visual_xy_test_init(tick);visual_xy_runtime_cancel();
  assert(pi_link_request_task(ring?PI_TASK_RING:PI_TASK_BLOCK));pi_link_process();ack_task();
  pi_selection_t choose={1,ring?0:5,-80,80,-80,80,24},hand={1,0,60,70,-10,10,0};
  if(ring) pi_link_select_ring(&choose,0,7);else pi_link_select_station(&choose,&hand);
  pi_target_t t;
  for(int i=0;i<8;i++) {
   tick+=60;hb();
   if(ring) visual(30,20,0,0);
   else {uint8_t p[]={0,0,2,0,5,65,0,0,0,5,30,0,20,0};send_frame(7,p,sizeof p,0);}
  }
  pi_link_get_control_target(&t);assert(t.valid && t.dx==30 && t.dy==20 && t.color==choose.color);
  if(ring) {
   uint8_t p[]={0,0,0,2,30,0,20,0,40,0,20,0};send_frame(7,p,sizeof p,0);
   pi_link_get_control_target(&t);assert(!t.valid);
   pi_link_select_ring(&choose,0,7);
   wire_motor=0;assert(visual_xy_runtime_start(tick));
   for(unsigned i=0;i<180 && g_visual_xy.state!=VISUAL_XY_RUNNING;i++) cycle(30,20,0);
   for(unsigned i=0;i<5;i++) cycle(30,20,0);
   assert(vx>0 && vy>0 && !motor_signed_rpm10);
   for(unsigned i=0;i<20;i++) cycle(15,10,0);
   for(unsigned i=0;i<180 && g_visual_xy.state!=VISUAL_XY_REACHED;i++) cycle(0,0,0);
   assert(g_visual_xy.state==VISUAL_XY_REACHED && task_count==1);
  } else {
   visual(65,0,5,0);pi_link_get_control_target(&t);assert(!t.valid);
   pi_link_select_station(&choose,&hand);
   for(int i=0;i<7;i++) {tick+=60;hb();visual(30,20,5,0);}
   pi_link_get_control_target(&t);assert(!t.valid);
  }
  puts("station selection PASS");return 0;
 }
 if(!strcmp(mode,"selection")) {
  pi_filter_config_t filter={320,240,12};pi_link_configure_filter(&filter);hb();
  assert(pi_link_request_task(PI_TASK_BLOCK));pi_link_process();ack_task();
  pi_selection_t choose={1,5,-100,100,-100,100,24};pi_link_select_block(&choose);
  pi_target_t t;
  for(unsigned i=0;i<7;i++) {
   uint8_t p[19]={0,0,3,0,1,0,0,0,0,5,50,0,40,0,5,150,0,40,0};
   tick+=60;hb();send_frame(7,p,sizeof(p),0);
  }
  pi_link_get_control_target(&t);assert(t.valid && t.color==5 && t.dx==50);
  /* Same-colour second object cannot replace a disappeared bound target. */
  for(unsigned i=0;i<7;i++) {tick+=60;hb();visual(-50,40,5,0);}
  pi_link_get_control_target(&t);assert(!t.valid);
  pi_link_select_block(&choose);
  for(unsigned i=0;i<7;i++) {tick+=60;hb();visual(-50,40,5,0);}
  pi_link_get_control_target(&t);assert(t.valid && t.dx==-50);
  puts("selection PASS");return 0;
 }
 if(!strcmp(mode,"runtime_repeat")) {
  setup_xy();
  for(unsigned i=0;i<130 && !g_visual_xy.aligned;i++) cycle(0,0,1);
  stop_hold();visual_y_align_release();
  uint32_t first=visual_xy_runtime_start(tick);assert(first);
  assert(!visual_xy_runtime_start(tick));
  int sends=speed_calls+read_calls+stop_calls+step_calls;
  for(unsigned i=0;i<150 && !vy;i++)cycle(0,40,1);
  assert(vy>0 && !vx && !motor_signed_rpm10);
  for(unsigned i=0;i<200 && g_visual_xy.state!=VISUAL_XY_REACHED;i++)cycle(0,0,1);
  assert(g_visual_xy.state==VISUAL_XY_REACHED && g_visual_xy.runtime_request==first && task_count==1);
  visual_y_align_release();uint32_t second=visual_xy_runtime_start(tick);assert(second>first);
  for(unsigned i=0;i<200 && g_visual_xy.state!=VISUAL_XY_REACHED;i++)cycle(0,0,1);
  assert(g_visual_xy.state==VISUAL_XY_REACHED && g_visual_xy.runtime_request==second && task_count==1);
  visual_xy_runtime_cancel();visual_y_align_release();assert(!g_visual_y.hold_owned);
  assert(!visual_xy_test_drive_permitted(tick));assert(sends==speed_calls+read_calls+stop_calls+step_calls);puts("runtime_repeat PASS");return 0;
 }
 if(!strcmp(mode,"prior_disconnect") || !strcmp(mode,"pending_disconnect")) {
  pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
  visual_y_align_init();visual_xy_test_init(tick);
  pi_link_disconnect_isr();pi_link_process();
  assert(g_pi_task_info.state==PI_TASK_DISCONNECTED);
  cycle(23,-12,4); /* Fresh heartbeat, then two XY polls before the next Pi service. */
  assert(!task_count && g_visual_xy.state==VISUAL_XY_WAIT_LINK && !g_visual_xy.pi_fault);
  assert(!g_visual_xy.x_request && !g_visual_xy.y_request);
  if(!strcmp(mode,"pending_disconnect")) {
   pi_link_disconnect_isr();pi_link_process();cycle(23,-12,4);
   assert(g_visual_xy.state==VISUAL_XY_FAULT && g_visual_xy.pi_fault==VISUAL_XY_PI_COMM_LOST);
   verify_stopped();assert(!task_count);
  } else {
   for(unsigned i=0;i<150 && !terminal() && g_visual_xy.state!=VISUAL_XY_RUNNING;i++)cycle(23,-12,4);
   assert(task_count==1 && g_pi_task_info.state==PI_TASK_ACTIVE);
   assert(g_visual_xy.state==VISUAL_XY_RUNNING && !g_visual_xy.pi_fault);
  }
  printf("%s PASS\n",mode);return 0;
 }
 if(!strncmp(mode,"pi_",3)) {
  char rows[4][22];
  unsigned expected=VISUAL_XY_PI_COMM_LOST;
  const char *label="COMM LOST";
  pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
  visual_y_align_init();visual_xy_test_init(tick);
  assert(!visual_xy_test_format_pi_fault(rows));
  ack_enabled=0;
  if(!strcmp(mode,"pi_reject1") || !strcmp(mode,"pi_reject2")) {
   ack_enabled=1;ack_status=mode[9]=='1'?1:2;
   expected=VISUAL_XY_PI_REJECTED;label="PI REJECTED";
  } else if(!strcmp(mode,"pi_ack_timeout")) {
   expected=VISUAL_XY_PI_ACK_TIMEOUT;label="ACK TIMEOUT";
  } else assert(!strcmp(mode,"pi_disconnect") || !strcmp(mode,"pi_heartbeat_loss"));
  for(unsigned i=0;i<20 && !task_count;i++)cycle(50,40,1);
  assert(task_count==1);
  if(!strcmp(mode,"pi_disconnect")) {
   usb=0;pi_link_disconnect_isr();pi_link_process();
  } else if(!strcmp(mode,"pi_heartbeat_loss")) wire_pi=0;
  for(unsigned i=0;i<180 && !terminal();i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_FAULT && g_visual_xy.pi_fault==expected);
  assert(g_visual_xy.reason==(!strcmp(mode,"pi_heartbeat_loss")?2U:4U));
  assert(g_visual_xy.pi_request_seq && g_visual_xy.pi_requested_task==2);
  assert(g_visual_xy.pi_ack_status==(expected==VISUAL_XY_PI_REJECTED?ack_status:255));
  assert(visual_xy_test_format_pi_fault(rows) && !strcmp(rows[0],label));
  for(unsigned i=0;i<4;i++)assert(strlen(rows[i])<=21);
  char saved[4][22];memcpy(saved,rows,sizeof(saved));
  /* Restore link and complete a NEW real task handshake: old fault must stay. */
  usb=wire_pi=1;ack_enabled=1;ack_status=0;cycle(50,40,1);
  assert(pi_link_request_task(PI_TASK_BLOCK));
  for(unsigned i=0;i<20 && g_pi_task_info.state!=PI_TASK_ACTIVE;i++)cycle(50,40,1);
  assert(g_pi_task_info.state==PI_TASK_ACTIVE);
  verify_stopped();
  assert(visual_xy_test_format_pi_fault(rows));
  for(unsigned i=0;i<4;i++)assert(!strcmp(rows[i],saved[i]));
  assert(g_visual_xy.pi_fault==expected && !g_visual_xy.x_request && !g_visual_xy.y_request);
  visual_xy_test_init(tick);assert(!visual_xy_test_format_pi_fault(rows));
  printf("%s PASS\n",mode);return 0;
 }
 if(!strncmp(mode,"id6_no_",7)) {
  char rows[4][22], saved[4][22];
  pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
  visual_y_align_init();visual_xy_test_init(tick);
  wrong_speed_id=!strcmp(mode,"id6_no_matching_id");
  wire_position=wrong_speed_id || !strcmp(mode,"id6_no_vel");
  wire_speed=wrong_speed_id || !strcmp(mode,"id6_no_pos");
  for(unsigned i=0;i<160 && !terminal();i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_FAULT && g_visual_xy.reason==108);
  assert(g_visual_y.elapsed_ms==1000 && g_visual_y.polls==50 && !speed_calls && !vx);
  assert(g_visual_y.vel_polls==50 && read_calls==100);
  assert(g_visual_y.raw35==(wire_speed?100U:0U));
  assert(visual_xy_test_format_pi_fault(rows));
  assert((g_visual_y.pos6>0)==wire_position && (g_visual_y.vel6>0)==(wire_speed && !wrong_speed_id));
  assert(g_visual_y.rx6==g_visual_y.pos6+g_visual_y.raw35 && !g_visual_y.bad6);
  assert((strcmp(rows[2],"POS:0 AGE:--")!=0)==wire_position);
  if(wrong_speed_id) assert(!strcmp(rows[3],"VEL:0 R35:100"));
  else assert((strcmp(rows[3],"VEL:0 R35:0")!=0)==wire_speed);
  memcpy(saved,rows,sizeof(rows));wrong_speed_id=0;wire_speed=wire_position=1;verify_stopped();
  assert(visual_xy_test_format_pi_fault(rows));
  for(unsigned i=0;i<4;i++)assert(!strcmp(saved[i],rows[i]));
  printf("%s PASS\n",mode);return 0;
 }
 if(!strcmp(mode,"arm_timeout")) {
  gimbal_PID_init();visual_y_align_init();visual_xy_test_init(tick);wire_pi=0;
  for(unsigned i=0;i<1002;i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_TIMEOUT && !speed_calls && !vx);
  gm_raw=4000;cycle(50,40,1);assert(gm_voltage>0);return 0;
 }
 if(!strcmp(mode,"wait_ops")) {
  pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
  visual_y_align_init();visual_xy_test_init(tick);wire_ops=0;gm_raw=4000;
  for(unsigned i=0;i<100;i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_WAIT_LINK && !vx && !speed_calls && gm_voltage>0);
  assert(!(g_visual_xy.wait_flags&16U) && (g_visual_xy.wait_flags&1U));return 0;
 }
 if(!strcmp(mode,"hold_first") || !strcmp(mode,"wait_hold")) {
  pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);gimbal_PID_init();
  visual_y_align_init();visual_xy_test_init(tick);gm_raw=4000;
  for(unsigned i=0;i<80;i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_WAIT_HOLD && !g_visual_xy.x_request && !vx && !speed_calls);
  if(!strcmp(mode,"wait_hold")) {
   const uint8_t p[4]={0};wire_pi=0;
   for(unsigned i=0;i<30;i++){hb();send_frame(7,p,4,0);cycle(50,40,1);}
   assert(g_visual_xy.loss==XY_TARGET_LOST && !vx && !speed_calls && gm_voltage>0);
   wire_pi=1;
  }
  gm_raw=4779;
  for(unsigned i=0;i<19;i++)cycle(50,40,1);
  assert(!vx && !vy && !g_visual_xy.x_request);
  for(unsigned i=0;i<8;i++)cycle(50,40,1);
  assert(vx>0 && !speed_calls);
  puts("hold_first PASS");return 0;
 }
 if(!strcmp(mode,"x_first"))motor_pos=-2423;
 if(!strcmp(mode,"tick_wrap"))tick=UINT32_MAX-300;
 if(!strcmp(mode,"wait_wrap"))tick=UINT32_MAX-1800;
 setup_xy();
#if CPI_KEY_CHASSIS_XY
 assert(vx>0 && vy>0 && vx*vx+vy*vy<=0.004901f && !g_visual_xy.y_request && !visual_xy_test_y_permitted(tick));
 for(unsigned i=0;i<65;i++)cycle(0,60,1);
 assert(!vx && vy>0 && vy<=0.04f && !g_visual_xy.aligned);
 if(!strcmp(mode,"base_can_loss")) {
  g_6020_tx_drop_count++;cycle(0,60,1);cycle(0,60,1);
  assert(terminal() && g_visual_xy.reason==111);verify_stopped();return 0;
 }
 if(!strcmp(mode,"base_pause")) {
  gm_raw=4000;cycle(50,60,1);cycle(50,60,1);
  assert(!vx && !vy && !wz && !g_visual_y.hold_ready);
  gm_raw=4779;
  for(unsigned i=0;i<19;i++){cycle(50,60,1);assert(!vx && !vy);}
  for(unsigned i=0;i<15;i++)cycle(50,60,1);
  assert(vx>0 && vy>0);return 0;
 }
 if(!strcmp(mode,"chassis_xy")) {
  for(unsigned i=0;i<50;i++){py-=0.0004f;cycle(0,60,1);}
  for(unsigned i=0;i<50;i++)cycle(40,0,1);
  assert(vx>0 && !vy);
  for(unsigned i=0;i<80;i++)cycle(0,-60,1);
  assert(!vx && vy<0 && vy>=-0.04f);
  for(unsigned i=0;i<100;i++)cycle(0,0,1);
  assert(!vx && !vy && !wz && g_visual_xy.aligned);
  for(unsigned i=0;i<50;i++)cycle(0,40,1);
  assert(!vx && vy>0 && !g_visual_xy.aligned && !g_visual_y_motion_gate);
  g_visual_xy_stop=1;verify_stopped();puts("chassis_xy PASS");return 0;
 }
#endif
 if(!strcmp(mode,"wait_wrap"))while(tick<UINT32_MAX-50)cycle(50,40,1);
 if(!strcmp(mode,"late_start") || !strcmp(mode,"no_motion") || !strcmp(mode,"flat_dy") ||
    !strcmp(mode,"wrong_way") || !strcmp(mode,"overshoot")) {
  for(unsigned i=0;i<100 && !step_calls;i++)cycle(0,-117,1);
  assert(step_calls==1 && step_deci==180);
  if(!strcmp(mode,"late_start")) {
   /* No initial position change for 600 ms. Never stack position commands. */
   for(unsigned i=0;i<60;i++){cycle(0,-117,1);assert(!terminal() && step_calls==1);}
   motor_pos=180;
   for(unsigned i=0;i<20 && g_visual_y.step_deg;i++)cycle(0,-117,1);
   assert(!terminal() && !g_visual_y.step_deg && step_calls==1);
   for(unsigned i=0;i<20 && step_calls==1;i++)cycle(0,-90,1);
   assert(!terminal() && step_calls==2 && step_deci==180);
   g_visual_xy_stop=1;cycle(0,-90,1);verify_stopped();
   puts("late_start PASS");return 0;
  } else if(!strcmp(mode,"no_motion")) {
   for(unsigned i=0;i<149;i++){cycle(0,-117,1);assert(!terminal() && step_calls==1);}
   for(unsigned i=0;i<3;i++)cycle(0,-117,1);
   assert(terminal() && g_visual_xy.reason==113 && step_calls==1);
  } else if(!strcmp(mode,"flat_dy")) {
   motor_pos=180;
   for(unsigned i=0;i<60;i++)cycle(0,-117,1);
   assert(terminal() && g_visual_xy.reason==116);
  } else {
   motor_pos=!strcmp(mode,"wrong_way")?-15:210;
   for(unsigned i=0;i<3;i++)cycle(0,-117,1);
   assert(terminal() && g_visual_xy.reason==115);
  }
  assert(step_calls==1 && !motor_signed_rpm10);verify_stopped();
 } else if(!strcmp(mode,"step_wait") || !strcmp(mode,"step_stall") ||
    !strcmp(mode,"step_limit") || !strcmp(mode,"step_cancel")) {
  for(unsigned i=0;i<100 && !step_calls;i++)cycle(0,-117,1);
  assert(step_calls==1 && step_deci==180 && motor_signed_rpm10==200 && !speed_calls);
  if(!strcmp(mode,"step_stall")) {
   motor_pos=10; /* started, then stalled short of goal */
   for(unsigned i=0;i<155;i++)cycle(0,-117,1);
   assert(terminal() && g_visual_xy.reason==113 && step_calls==1);
   verify_stopped();
  } else if(!strcmp(mode,"step_cancel")) {
   const uint8_t empty[4]={0};
   wire_pi=0;hb();send_frame(7,empty,4,0);cycle(0,-117,1);
   assert(!motor_signed_rpm10 && !g_visual_y.step_deg && g_visual_xy.loss);
   for(unsigned i=0;i<250;i++){hb();send_frame(7,empty,4,0);cycle(0,-117,1);}
   assert(!terminal() && step_calls==1 && !vx);
   wire_pi=1;
   for(unsigned i=0;i<100 && step_calls==1;i++)cycle(0,10,1);
   assert(step_calls==2 && step_deci==-30 && !speed_calls);
   g_visual_xy_stop=1;cycle(0,10,1);verify_stopped();
  } else {
   motor_pos=10;
   for(unsigned i=0;i<40;i++)cycle(0,-117,1);
   assert(step_calls==1);
   motor_pos=180;rpm10=40;
   for(unsigned i=0;i<10;i++)cycle(0,-117,1);
   assert(g_visual_y.step_deg==18 && step_calls==1);
   wire_pi=0;rpm10=0;
   for(unsigned i=0;i<20;i++){hb();cycle(0,-117,1);}
   assert(!g_visual_y.step_deg && step_calls==1 && !terminal());
   /* New packets from captures before arrival cannot trigger a second step. */
   for(unsigned i=0;i<6;i++){
    uint8_t p[9]={250,0,1,0,1,226,255,119,255};
    hb();send_frame(7,p,9,0);cycle(0,-117,1);
   }
   assert(step_calls==1);
   wire_pi=1;
   if(!strcmp(mode,"step_limit")) motor_pos=6950;
   for(unsigned i=0;i<12;i++)cycle(0,-100,1);
   if(!strcmp(mode,"step_limit")) {
    assert(step_calls==1 && terminal() && g_visual_xy.reason==110);
   } else {
    assert(step_calls==2 && step_deci==180 && !speed_calls);
    g_visual_xy_stop=1;cycle(0,-117,1);
   }
   verify_stopped();
  }
 } else if(!strcmp(mode,"id6_ack")) {
  CAN_RxHeaderTypeDef h={.ExtId=0x600,.IDE=CAN_ID_EXT,.RTR=CAN_RTR_DATA,.DLC=3};
  uint8_t d[8]={0xF3,2,0x6b};
  for(unsigned i=0;i<80;i++){ if(step_calls)motor_pos=10;cycle(2,-49,1); }
  assert(motor_signed_rpm10==98 && !g_visual_y.enable_replies && !g_visual_y.position_replies);
  visual_y_align_can_feedback(&hcan1,&h,d);
  assert(g_visual_y.flags_queries && !g_visual_y.flags_seen);
  d[0]=0x3A;d[1]=13;d[2]=0;
  visual_y_align_can_feedback(&hcan1,&h,d);cycle(2,-49,1);
  assert(!g_visual_y.flags_seen);
  d[2]=0x6b;visual_y_align_can_feedback(&hcan1,&h,d);cycle(2,-49,1);
  assert(g_visual_y.flags_seen && g_visual_y.drive_flags==13 && g_visual_y.flags_tick==tick-10);
  d[0]=0xFD;d[1]=2;d[2]=0;
  visual_y_align_can_feedback(&hcan1,&h,d);
  d[2]=0x6b;h.ExtId=0x500;visual_y_align_can_feedback(&hcan1,&h,d);
  h.ExtId=0x600;visual_y_align_can_feedback(&hcan1,&h,d);
  cycle(2,-49,1);
  assert(g_visual_y.enable_replies==1 && g_visual_y.enable_status==2);
  assert(g_visual_y.position_replies==1 && g_visual_y.position_status==2 && motor_signed_rpm10==98);
  d[1]=0x9f;visual_y_align_can_feedback(&hcan1,&h,d);cycle(2,-49,1);
  assert(!terminal() && step_calls==1 && g_visual_y.position_status==0x9f);
  d[1]=0xe2;visual_y_align_can_feedback(&hcan1,&h,d);
  cycle(2,-49,1);cycle(2,-49,1);
  assert(g_visual_xy.reason==111 && g_visual_y.position_replies==3 && g_visual_y.position_status==0xe2);
  verify_stopped();
 } else if(!strcmp(mode,"gripper")) {
  pi_target_t raw, corrected;
  wire_pi=0;
  /* Raw image center must move X, not finish. */
  for(unsigned i=0;i<40;i++){hb();visual(0,0,1,0);cycle(0,0,1);}
  assert(g_visual_xy.dx==30 && g_visual_xy.dy==20 && vx>0);
  /* At (290,245) the Y correction is +15 despite raw dy=-5. */
  for(unsigned i=0;i<90;i++){if(step_calls)motor_pos=-10;hb();visual(-30,-5,1,0);cycle(0,0,1);}
  assert(!vx && g_visual_xy.dx==0 && g_visual_xy.dy==15 && motor_signed_rpm10==-30);
  pi_link_get_alignment_target(&corrected,1);
  pi_link_get_control_target(&raw);
  assert(raw.valid && raw.dx==-30 && raw.dy==-5 && corrected.dx==0 && corrected.dy==15);
  for(unsigned i=0;i<40 && step_calls<2;i++){hb();visual(-30,-32,1,0);cycle(0,0,1);}
  assert(g_visual_xy.dy==-12 && motor_signed_rpm10==24);
  for(unsigned i=0;i<120 && !terminal();i++){hb();visual(-30,-20,1,0);cycle(0,0,1);}
  assert(g_visual_xy.aligned && !g_visual_xy.dx && !g_visual_xy.dy);
  wire_pi=1;stop_hold();
 } else if(!strcmp(mode,"complete") || !strcmp(mode,"tick_wrap")) {
  for(unsigned i=0;i<180 && !terminal();i++)cycle(0,0,1);
  check_hold();
  gm_raw=4750;cycle(0,0,1);assert(gm_voltage>0); /* retain final 210deg hold */
 } else if(!strcmp(mode,"hold_repeat") || !strcmp(mode,"hold_fault") || !strcmp(mode,"hold_loss")) {
  uint32_t x=g_visual_xy.x_request,y=g_visual_xy.y_request;
  for(unsigned i=0;i<150;i++)cycle(0,0,1);
  check_hold();
  for(unsigned i=0;i<1200;i++) {cycle(9,-9,1);check_hold();}
  if(!strcmp(mode,"hold_fault")) {
   wire_speed=0;
   for(unsigned i=0;i<15;i++)cycle(0,0,1);
   assert(!g_visual_xy.aligned && g_visual_xy.reason==108);
   wire_speed=1;verify_stopped();
  } else if(!strcmp(mode,"hold_loss")) {
   wire_pi=0;
   for(unsigned i=0;i<250;i++) {hb();cycle(0,0,1);assert(!vx && !motor_signed_rpm10);}
   assert(!g_visual_xy.aligned && g_visual_xy.reason==8);
   wire_pi=1;verify_stopped();
  } else {
   for(unsigned i=0;i<50;i++){if(step_calls)motor_pos=-10;cycle(0,18,1);}
   assert(!g_visual_xy.aligned && motor_signed_rpm10==-36 && !vx);
   motor_pos=-50;
   for(unsigned i=0;i<120;i++)cycle(0,0,1);
   check_hold();
   for(unsigned i=0;i<60;i++)cycle(-30,0,1);
   assert(!g_visual_xy.aligned && vx<0 && !motor_signed_rpm10);
   for(unsigned i=0;i<120;i++)cycle(0,0,1);
   check_hold();
   assert(g_visual_xy.x_request==x && g_visual_xy.y_request==y);
   assert(g_visual_y.zero_deg==0 && g_visual_y.motor_total_deg>=5.f);
   stop_hold();
  }
 } else if(!strcmp(mode,"x_first")) {
  for(unsigned i=0;i<75;i++)cycle(0,40,1);
  assert(g_ops_nav.state==OPS_NAV_HOLDING && motor_signed_rpm10<0 && !terminal());
  assert(g_visual_y.zero_valid && fabsf(g_visual_y.zero_deg+242.3f)<.01f);
  motor_pos=-2523;rpm10=80;
  for(unsigned i=0;i<25;i++)cycle(50,40,1);
  assert(!vx && !motor_signed_rpm10 && g_visual_y.y_busy);
  rpm10=0;
  for(unsigned i=0;i<5;i++)cycle(50,40,1);
  assert(g_ops_nav.state==OPS_NAV_RUNNING && vx>0 && !motor_signed_rpm10);
  for(unsigned i=0;i<60 && step_calls<2;i++)cycle(0,35,1);
  assert(motor_signed_rpm10<0 && fabsf(g_visual_y.relative_deg+10.f)<.01f);
  for(unsigned i=0;i<100 && !terminal();i++)cycle(0,0,1);
  check_hold();
 } else if(!strcmp(mode,"y_first")) {
  for(unsigned i=0;i<35;i++)cycle(50,0,1);
  assert(g_visual_y.state!=VISUAL_Y_REACHED && vx>0 && !terminal());
  for(unsigned i=0;i<25;i++)cycle(50,40,1);
  assert(!speed_calls && !terminal());
 } else if(!strcmp(mode,"y_loss")) {
  for(unsigned i=0;i<75 && !step_calls;i++)cycle(0,40,1);
  assert(motor_signed_rpm10<0);
  wire_speed=0;
  for(unsigned i=0;i<15;i++)cycle(0,40,1);
  assert(g_visual_xy.reason==100+VISUAL_Y_MOTOR_LOST);
  wire_speed=1;verify_stopped();
 } else if(!strcmp(mode,"speed_loss")) {
  wire_speed=0;
  for(unsigned i=0;i<15;i++)cycle(0,40,1);
  assert(terminal() && !speed_calls);verify_stopped();
 } else if(!strcmp(mode,"moving_start")) {
  rpm10=30;
  for(unsigned i=0;i<75;i++)cycle(0,40,1);
  assert(g_visual_xy.reason==100+VISUAL_Y_UNSTABLE && !speed_calls);
 } else if(!strcmp(mode,"y_negative")) {
  for(unsigned i=0;i<75;i++)cycle(0,-40,1);
  assert(!vx && motor_signed_rpm10>0);
 } else if(!strcmp(mode,"gimbal_pause")) {
  gm_raw=4000;cycle(50,40,1);cycle(50,40,1);
  assert(vx==0 && !motor_signed_rpm10 && !terminal());
  gm_raw=4779;for(unsigned i=0;i<25;i++)cycle(50,40,1);
  assert(vx>0 && !motor_signed_rpm10);
 } else if(!strcmp(mode,"travel") || !strcmp(mode,"travel_positive")) {
  int sign=!strcmp(mode,"travel")?-1:1;
  int dy=-40*sign;
  motor_pos=sign*6930; /* 12 degrees of travel to the 705-degree boundary */
  for(unsigned i=0;i<75 && !step_calls;i++)cycle(0,dy,1);
  assert(motor_signed_rpm10==sign*80);
  motor_pos=sign*7049;cycle(0,dy,1);
  assert(!terminal() && motor_signed_rpm10==sign*80);
  motor_pos=sign*7050;cycle(0,dy,1);cycle(0,dy,1);
  assert(terminal() && g_visual_xy.reason==100+VISUAL_Y_TRAVEL_LIMIT);verify_stopped();
 } else if(!strcmp(mode,"motor_loss")) {
  wire_motor=0;for(unsigned i=0;i<12;i++)cycle(50,40,1);assert(terminal());wire_motor=1;verify_stopped();
 } else if(!strcmp(mode,"gimbal_loss")) {
  wire_gm=0;for(unsigned i=0;i<12;i++)cycle(50,40,1);assert(terminal());wire_gm=1;verify_stopped();
 } else if(!strcmp(mode,"ops_loss")) {
  wire_ops=0;for(unsigned i=0;i<17;i++)cycle(50,40,1);assert(terminal());wire_ops=1;verify_stopped();
 } else if(!strcmp(mode,"usb_loss")) {
  usb=0;pi_link_disconnect_isr();pi_link_process();cycle(50,40,1);assert(terminal());
  assert(g_visual_xy.pi_fault==VISUAL_XY_PI_COMM_LOST);usb=1;verify_stopped();
 } else if(!strcmp(mode,"target_loss") || !strcmp(mode,"recover_x") || !strcmp(mode,"recover_y") ||
           !strcmp(mode,"wait_disconnect") || !strcmp(mode,"wait_ops_loss") || !strcmp(mode,"wait_wrap")) {
  const uint8_t p[4]={0};char rows[4][22];
  int y=!strcmp(mode,"recover_y");
  if(y) {for(unsigned i=0;i<75;i++)cycle(0,40,1);assert(motor_signed_rpm10<0);}
  float zero=g_visual_y.zero_deg;
  unsigned x_id=g_visual_xy.x_request,y_id=g_visual_xy.y_request;
  wire_pi=0;
  for(unsigned i=0;i<1200;i++) {
   hb();send_frame(7,p,4,0);cycle(50,40,1);
   assert(!terminal() && !vx && !vy && !wz && !motor_signed_rpm10 && !g_visual_y_motion_gate);
   assert(g_visual_xy.loss==XY_TARGET_LOST && g_visual_xy.loss_ms==i*10);
   if(strcmp(mode,"target_loss") && !y && i==10)break;
  }
  assert(visual_xy_test_format_pi_fault(rows) && !strcmp(rows[0],"TARGET LOST"));
  if(!strcmp(mode,"wait_disconnect")) {
   pi_link_disconnect_isr();pi_link_process();cycle(50,40,1);
   assert(terminal() && g_visual_xy.pi_fault==VISUAL_XY_PI_COMM_LOST);wire_pi=1;verify_stopped();
  } else if(!strcmp(mode,"wait_ops_loss")) {
   wire_ops=0;for(unsigned i=0;i<17;i++){hb();cycle(50,40,1);}
   assert(terminal() && g_visual_xy.reason==7);wire_ops=wire_pi=1;verify_stopped();
  } else {
   wire_pi=1;
   for(unsigned i=0;i<60 && !g_visual_xy.recovery_frames;i++)cycle(y?0:50,40,1);
   assert(g_visual_xy.recovery_frames==1 && !vx && !motor_signed_rpm10);
   wire_pi=0;
   for(unsigned i=0;i<5;i++){hb();cycle(50,40,1);assert(g_visual_xy.recovery_frames==1 && !vx && !motor_signed_rpm10);}
   wire_pi=1;cycle(y?0:50,40,1);assert(g_visual_xy.recovery_frames==2 && !vx && !motor_signed_rpm10);
   /* A second gap cancels the streak without resetting elapsed time. */
   unsigned before=g_visual_xy.loss_ms;
   wire_pi=0;hb();send_frame(7,p,4,0);cycle(50,40,1);
   assert(!g_visual_xy.recovery_frames && g_visual_xy.loss_ms==before+10 && !vx && !motor_signed_rpm10);
   wire_pi=1;
   for(unsigned i=0;i<75 && (!y || step_calls<2);i++)cycle(y?0:50,y?35:40,1);
   assert(!terminal() && !g_visual_xy.loss && (y?motor_signed_rpm10<0:vx>0));
   assert(task_count==1 && x_id==g_visual_xy.x_request && y_id==g_visual_xy.y_request && zero==g_visual_y.zero_deg);
  }
 } else if(!strcmp(mode,"color")) {
  char rows[4][22];
  for(unsigned i=0;i<200;i++){cycle(50,40,3);assert(!terminal() && !vx && !motor_signed_rpm10);}
  assert(visual_xy_test_format_pi_fault(rows) && !strcmp(rows[0],"COLOR CHANGED"));
  for(unsigned i=0;i<150;i++){cycle(50,40,3);assert(!terminal() && !vx && !motor_signed_rpm10);}
  g_visual_xy_stop=1;cycle(50,40,3);assert(terminal());verify_stopped();
 } else if(!strcmp(mode,"task")) {
  assert(pi_link_request_task(PI_TASK_RING));cycle(50,40,1);assert(terminal());wire_pi=0;verify_stopped();
 } else if(!strcmp(mode,"stop")) {
  g_visual_xy_stop=1;cycle(50,40,1);assert(g_visual_xy.state==VISUAL_XY_STOPPED);verify_stopped();
 } else if(!strcmp(mode,"long_xy") || !strcmp(mode,"long_loss")) {
  for(unsigned i=0;i<1200;i++)cycle(50,40,1);
  assert(!terminal() && vx>0 && !motor_signed_rpm10);
  int dy=-105;
  for(unsigned i=0;i<90 && !step_calls;i++)cycle(0,dy,1);
  assert(!terminal() && !vx && motor_signed_rpm10>0);
  for(unsigned i=0;i<28;i++) {
   assert(step_calls==(int)i+1);
   motor_pos+=step_deci;
   for(unsigned j=0;j<40;j++){
    cycle(0,dy,1);
    if(!g_visual_y.step_deg)break;
   }
   assert(!terminal() && !g_visual_y.step_deg);
   dy+=3;
   for(unsigned j=0;j<20 && !g_visual_y.step_deg;j++)cycle(0,dy,1);
  }
  rpm10=26;cycle(0,dy,1);
  assert(step_calls>20 && g_visual_y.motor_total_deg>=100.f && fabsf(g_visual_y.feedback_rpm-2.6f)<.01f);
  if(!strcmp(mode,"long_loss")) {
   wire_speed=0;
   for(unsigned i=0;i<15;i++)cycle(0,-13,1);
   assert(g_visual_xy.reason==108);wire_speed=1;
  } else {
   for(unsigned i=0;i<30;i++)cycle(0,-9,1);
   assert(!motor_signed_rpm10 && !terminal()); /* wait for actual stop */
   rpm10=0;
   for(unsigned i=0;i<100 && !terminal();i++)cycle(0,-9,1);
   stop_hold();
  }
  verify_stopped();
 } else if(!strcmp(mode,"runtime_timeout")) {
  for(unsigned i=0;i<130 && !terminal();i++)cycle(0,0,1);
  stop_hold();visual_y_align_release();
  assert(visual_xy_runtime_start(tick));
  for(unsigned i=0;i<1150 && !terminal();i++)cycle(50,40,1);
  assert(g_visual_xy.state==VISUAL_XY_TIMEOUT && g_visual_xy.reason==9U);
  verify_stopped();
 } else if(!strcmp(mode,"crc") || !strcmp(mode,"sequence") || !strcmp(mode,"age")) {
  wire_pi=0;
  for(unsigned i=0;i<45;i++) {
   uint8_t old[9]={0,0,1,0,1,50,0,40,0};
   hb();
   if(!strcmp(mode,"crc"))visual(50,40,1,1);
   else if(!strcmp(mode,"sequence")) { uint16_t saved=seq;seq=1;visual(50,40,1,0);seq=saved; }
   else {old[0]=0xf4;old[1]=1;send_frame(7,old,9,0);} /* stale age 500ms */
   cycle(50,40,1);
  }
  assert(!terminal() && !vx && !vy && !motor_signed_rpm10 && g_visual_xy.loss==XY_VISION_TIMEOUT);
  for(unsigned i=0;i<201;i++){hb();cycle(50,40,1);}
  assert(terminal() && g_visual_xy.reason==8);wire_pi=1;verify_stopped();
 } else if(!strcmp(mode,"y_watchdog")) {
  tick+=50;gm_frame();pos_frame();hb();visual(50,40,1,0);pose_frame();ops_nav_receive_pose(tick);
  visual_xy_test_poll(tick,1);assert(terminal());verify_stopped();
 } else if(!strcmp(mode,"x_watchdog")) {
  tick+=50;gm_frame();pos_frame();hb();visual(50,40,1,0);
  int16_t v;visual_y_align_step(tick,visual_xy_test_y_permitted(tick),&v);
  assert(motor_signed_rpm10==0 && g_visual_y.state==VISUAL_Y_BUSY);
 } else assert(!"unknown case");
 printf("%s PASS\n",mode);return 0;
}
