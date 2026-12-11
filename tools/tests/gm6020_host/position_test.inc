#include <math.h>
#include "robot_control_config.h"
static void test_tick(unsigned dt,unsigned angle) {
 tick+=dt;valid(0,angle);
}
int main(int argc,char **argv) {
 const char *mode=argc>1?argv[1]:"move";uint32_t id;unsigned i;
 assert(!gimbal_test_move_to(90,10000)); /* Never queue before KEY/task init. */
 gimbal_PID_init();valid(0,1000);gimbal_test_init();
 if(!CPI_GM6020_POSITION_TEST) {
   assert(!gimbal_test_move_to(90,10000));assert(!gimbal_test_stop());
   assert(!gimbal_test_step(tick));assert(g_gm6020_test.state==GM6020_TEST_DISABLED);
   puts("disabled PASS");return 0;
 }
 if(!strcmp(mode,"invalid")) {
   assert(!gimbal_test_move_to(NAN,10000));assert(!gimbal_test_move_to(INFINITY,10000));
   assert(!gimbal_test_move_to(361,10000));assert(!gimbal_test_move_to(-181,10000));
   assert(!gimbal_test_move_to(90,499));
   assert(!gimbal_test_move_to(90,30001));
   g_gm6020_test_command.command=1;g_gm6020_test_command.angle_deg=NAN;
   g_gm6020_test_command.request_id++;assert(!gimbal_test_step(tick));
   assert(g_gm6020_test.state==GM6020_TEST_BAD_REQUEST);
 } else if(!strncmp(mode,"pose",4)) {
   unsigned place=(unsigned)(mode[4]-'0');
   const float expected[4]={210,0,30,60};
   const unsigned raw[4]={4779,0,683,1365};
   assert(place<=3);assert(!gimbal_test_move_place(0,10000));assert(!gimbal_test_move_place(4,10000));
   id=place?gimbal_test_move_place((uint8_t)place,10000):gimbal_test_move_initial(10000);
   assert(id);(void)gimbal_test_step(tick);assert(g_gm6020_test.target_deg==expected[place]);
   for(i=0;i<5;i++){test_tick(50,raw[place]);(void)gimbal_test_step(tick);}
   assert(g_gm6020_test.state==GM6020_TEST_REACHED);
 } else if(!strcmp(mode,"prekey")) {
   id=gimbal_test_move_to(90,10000);assert(id);
   gimbal_test_init();assert(!gimbal_test_step(tick));
   assert(g_gm6020_test.state==GM6020_TEST_IDLE);
 } else if(!strcmp(mode,"stop_pending")) {
   assert(gimbal_test_move_to(90,10000));id=gimbal_test_stop();assert(id);
   assert(!gimbal_test_step(tick));assert(g_gm6020_test.ack_id==id);
   assert(g_gm6020_test.state==GM6020_TEST_STOPPED);
 } else {
   if(!strcmp(mode,"wrap"))tick=UINT32_MAX-200;
   valid(0,1000);id=gimbal_test_move_to(90,500);assert(id);
   assert(gimbal_test_step(tick)!=0);assert(g_gm6020_test.ack_id==id);
   assert(g_gm6020_test.state==GM6020_TEST_RUNNING);
   assert(!gimbal_test_move_to(30,10000));
   if(!strcmp(mode,"move") || !strcmp(mode,"hold_stop") || !strcmp(mode,"hold_loss") ||
      !strcmp(mode,"hold_timeout") || !strcmp(mode,"hold_brake")) {
     assert(g_gm6020_test.target_deg==90 && g_gm6020_test.raw_angle==1000);
     for(i=0;i<5;i++){test_tick(50,2048);assert(!gimbal_test_step(tick));}
     assert(g_gm6020_test.state==GM6020_TEST_REACHED);
     /* Remain settled beyond the original deadline, without cancelling hold. */
     for(i=0;i<20;i++){test_tick(50,2048);assert(!gimbal_test_step(tick));}
     assert(g_gm6020_test.state==GM6020_TEST_REACHED);
     if(!strcmp(mode,"hold_brake")) {
       packet[2]=0;packet[3]=40;test_tick(10,2048);
       assert(gimbal_test_step(tick)<0 && g_gm6020_test.state==GM6020_TEST_REACHED);
       packet[2]=255;packet[3]=216;test_tick(10,2048); /* -40RPM */
       assert(gimbal_test_step(tick)>0 && g_gm6020_test.state==GM6020_TEST_REACHED);
       assert(gimbal_test_stop());assert(gimbal_test_step(tick)==0);
       test_tick(10,2048);assert(gimbal_test_step(tick)==0);
     } else if(!strcmp(mode,"hold_stop")) {
       assert(gimbal_test_stop());assert(!gimbal_test_step(tick));
       test_tick(10,1000);assert(!gimbal_test_step(tick));
       assert(g_gm6020_test.state==GM6020_TEST_STOPPED);
     } else if(!strcmp(mode,"hold_loss")) {
       tick+=100;assert(!gimbal_test_step(tick));
       assert(g_gm6020_test.state==GM6020_TEST_NO_FEEDBACK);
       valid(0,1000);assert(!gimbal_test_step(tick));
     } else {
       test_tick(50,1000);assert(gimbal_test_step(tick)!=0);
       assert(g_gm6020_test.state==GM6020_TEST_RUNNING && g_gm6020_test.target_deg==90);
       if(!strcmp(mode,"hold_timeout")) {
         for(i=0;i<10;i++){test_tick(50,1000);(void)gimbal_test_step(tick);}
         assert(g_gm6020_test.state==GM6020_TEST_TIMEOUT);
       } else {
         for(i=0;i<5;i++){test_tick(50,2048);assert(!gimbal_test_step(tick));}
         assert(g_gm6020_test.state==GM6020_TEST_REACHED);
       }
     }
   } else if(!strcmp(mode,"stale") || !strcmp(mode,"gap")) {
     tick+=100;if(!strcmp(mode,"gap"))valid(0,1000);
     assert(!gimbal_test_step(tick));assert(g_gm6020_test.state==GM6020_TEST_NO_FEEDBACK);
     valid(0,1000);assert(!gimbal_test_step(tick));
     assert(gimbal_test_move_to(90,500));assert(gimbal_test_step(tick)!=0);
   } else if(!strcmp(mode,"timeout") || !strcmp(mode,"wrap")) {
     for(i=0;i<10;i++){test_tick(50,1000);(void)gimbal_test_step(tick);}
     assert(g_gm6020_test.state==GM6020_TEST_TIMEOUT);assert(!g_gm6020_test.voltage_cmd);
     test_tick(10,1000);assert(!gimbal_test_step(tick));
   } else if(!strcmp(mode,"stop")) {
     id=gimbal_test_stop();assert(id);assert(!gimbal_test_step(tick));
     assert(g_gm6020_test.state==GM6020_TEST_STOPPED && g_gm6020_test.ack_id==id);
   } else assert(!"unknown scenario");
 }
 puts(mode);return 0;
}
