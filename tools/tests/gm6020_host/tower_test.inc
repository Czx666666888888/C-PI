/* Compile and execute the real StartTask06 body under both compile switches. */
#include <setjmp.h>
#include "pi_link.h"
#include "robot_control_config.h"
#define CRSF_CH_CENTER 992
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
volatile control_mode_t g_control_mode=CONTROL_MODE_MANUAL;
volatile uint8_t g_tower_mode_active, g_auto_red_grab_done;
volatile int16_t g_6020_voltage_cmd;
static jmp_buf done;
static unsigned cycle;
#ifndef HOST_KEY_TEST
static uint8_t hidden_gap;
#endif
#ifdef HOST_KEY_TEST
static const char *key_case;
#endif
static uint16_t crsf_get_channel(unsigned ch) {
 if(ch==6)return 1600;
 if(ch==3 && (cycle==1 || cycle==2 || cycle==3 || cycle==5))return 1400;
 return 992;
}
static int crsf_is_linked(unsigned ms) { (void)ms;return 1; }
static void pi_link_get_target_stub(pi_target_t *p) { memset(p,0,sizeof(*p)); }
#define pi_link_get_target pi_link_get_target_stub
static void X_V2_Stop_Now(unsigned a,bool b) { (void)a;(void)b; }
static void X_V2_En_Control(unsigned a,bool b,bool c) { (void)a;(void)b;(void)c; }
static void X_V2_Vel_Control(unsigned a,unsigned b,unsigned c,float d,bool e) {
 (void)a;(void)b;(void)c;(void)d;(void)e;
}
static void SG90_SetAngle(int16_t angle) { (void)angle; }
static void osDelay(unsigned ms) {
#ifdef HOST_KEY_TEST
 unsigned start=!strcmp(key_case,"delayed")?120:20;
 if(!strcmp(key_case,"wait_timeout")) {
   assert(sent==0 && !g_gm6020_key_test_request_id);
   if(cycle>=500)assert(g_gm6020_key_test_state==3);
 } else if(!strcmp(key_case,"stop_before") || !strcmp(key_case,"arming_loss")) {
   assert(sent==0 && !g_gm6020_key_test_request_id);
   if(cycle>=20)assert(g_gm6020_key_test_state==4);
 } else {
   if(cycle<start)assert(sent==0 && !g_gm6020_key_test_request_id);
   else {
     assert(g_gm6020_key_test_state==2 && g_gm6020_key_test_request_id==1);
     assert(g_gm6020_test.target_deg==CPI_GM6020_KEY_ANGLE_DEG);
     if(cycle==start)assert(sent!=0);
     if(!strcmp(key_case,"gap") && cycle>=26)assert(sent==0 && g_gm6020_test.state==GM6020_TEST_NO_FEEDBACK);
     if(!strcmp(key_case,"stop_after") && cycle>=55)assert(sent==0 && g_gm6020_test.state==GM6020_TEST_STOPPED);
     if(!strcmp(key_case,"hold") && cycle>=45)assert(g_gm6020_test.state==GM6020_TEST_REACHED);
   }
 }
 if(++cycle==550)longjmp(done,1);
 tick+=ms;
 if(!strcmp(key_case,"gap") && cycle==26)tick+=100;
 if(!strcmp(key_case,"arming_loss") && cycle>=5 && cycle<20) { /* no feedback */ }
 else if(!strcmp(key_case,"wait_timeout") && cycle<520) { /* no feedback */ }
 else if(!strcmp(key_case,"delayed") && cycle<100) { /* no feedback */ }
 else valid(0,cycle>start?(unsigned)(CPI_GM6020_KEY_ANGLE_DEG*8192.0f/360.0f+0.5f):1000);
 if((!strcmp(key_case,"stop_before") && cycle==10) ||
    (!strcmp(key_case,"stop_after") && cycle==55))assert(gimbal_test_stop());
#else
#if CPI_GM6020_POSITION_TEST
 if(cycle==1 || cycle==5)assert(sent!=0);
 else assert(sent==0);
#elif CPI_OPS_NAV_ENABLE
 assert(sent==0);
#else
 if(cycle==1 || cycle==5)assert(sent!=0);
 else assert(sent==0);
#endif
 if(++cycle==6)longjmp(done,1);
 tick+=ms;
 if(cycle==2) { tick+=100;if(hidden_gap)valid(0,2000); }
 else if(cycle>=3)valid(0,2000);
#if CPI_GM6020_POSITION_TEST
 if(cycle==1 || cycle==5)assert(gimbal_test_move_to(90,500));
#endif
#endif
}
#include "tower_actual.inc"
int main(int argc,char **argv) {
#ifdef HOST_KEY_TEST
 key_case=argc>1?argv[1]:"hold";
 gimbal_PID_init();
 if(strcmp(key_case,"wait_timeout") && strcmp(key_case,"delayed"))valid(0,1000);
#else
 (void)argv;hidden_gap=(uint8_t)(argc>1);
 gimbal_PID_init();valid(0,1000);
#endif
 if(!setjmp(done))StartTask06(0);
 puts("tower task PASS");return 0;
}
