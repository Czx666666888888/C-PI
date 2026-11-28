/* Only for ARM instruction emulation, never flash this target to the board. */
#include "ops_core.h"
#include "ops_config.h"
#include "platform.h"
#include <string.h>
#include <math.h>
void EXTI0_IRQHandler(void);
void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);
volatile uint32_t tests_total,tests_failed,tests_fail_mask;
#define CHECK(expr) do{uint32_t id=tests_total++;if(!(expr)){tests_failed++;if(id<32)tests_fail_mask|=1u<<id;}}while(0)
static int near(float a,float b,float e){return fabsf(a-b)<e;}
static void frame(uint8_t p[11],int16_t yaw)
{
    uint32_t i;memset(p,0,11);p[0]=0x55;p[1]=0x53;p[6]=(uint8_t)yaw;p[7]=(uint8_t)((uint16_t)yaw>>8);
    for(i=0;i<10;i++)p[10]=(uint8_t)(p[10]+p[i]);
}
int core_run_tests(void)
{
    OpsGeometry g;OpsPose p;OpsImuParser parser;HwSnapshot s;
    uint8_t packet[14],b[11];uint32_t i;float turn=OPS_PI*58;int n;
    tests_total=tests_failed=tests_fail_mask=0;
    ops_imu_init();
    CHECK(ops_mod_delta(10,5)==5);
    CHECK(ops_mod_delta(5,10)==-5);
    CHECK(ops_mod_delta(3,0xfffffffeu)==5);
    CHECK(ops_mod_delta(0xfffffffeu,3)==-5);
    CHECK(near(ops_wrap(-179*OPS_PI/180-179*OPS_PI/180),2*OPS_PI/180,.00001f));
    CHECK(near(ops_wrap(179*OPS_PI/180+179*OPS_PI/180),-2*OPS_PI/180,.00001f));
    memset(&p,0,sizeof(p));ops_geometry(&g,0,90,0,0,0,0,58,58,1024,1024);
    ops_integrate(&p,&g,1024,0,0);CHECK(near(p.x_mm,turn,.001f)&&near(p.y_mm,0,.001f));
    memset(&p,0,sizeof(p));ops_integrate(&p,&g,0,1024,0);CHECK(near(p.y_mm,turn,.001f)&&near(p.x_mm,0,.001f));
    memset(&p,0,sizeof(p));ops_integrate(&p,&g,100,0,0);ops_integrate(&p,&g,-100,0,0);CHECK(near(p.x_mm,0,.0001f));
    memset(&p,0,sizeof(p));ops_geometry(&g,-90,0,0,0,0,0,58,58,1024,1024);
    ops_integrate(&p,&g,1024,0,0);CHECK(near(p.y_mm,-turn,.001f)&&near(p.x_mm,0,.001f));
    memset(&p,0,sizeof(p));ops_geometry(&g,45,-45,0,0,0,0,58,58,1024,1024);
    ops_integrate(&p,&g,1024,1024,0);CHECK(near(p.x_mm,turn*sqrtf(2),.002f)&&near(p.y_mm,0,.002f));
    memset(&p,0,sizeof(p));ops_geometry(&g,0,90,0,100,200,0,1024/OPS_PI,1024/OPS_PI,1024,1024);
    ops_integrate(&p,&g,-10,20,.1f);CHECK(near(p.x_mm,0,.001f)&&near(p.y_mm,0,.001f)&&near(p.yaw,.1f,.00001f));
    memset(&p,0,sizeof(p));ops_geometry(&g,0,90,0,0,0,0,1024/OPS_PI,1024/OPS_PI,1024,1024);
    ops_integrate(&p,&g,100,0,OPS_PI/2);CHECK(near(p.x_mm,200/OPS_PI,.001f)&&near(p.y_mm,200/OPS_PI,.001f));
    memset(&p,0,sizeof(p));p.yaw=OPS_PI/2;ops_integrate(&p,&g,100,0,0);
    CHECK(near(p.x_mm,0,.001f)&&near(p.y_mm,100,.001f));
    ops_geometry(&g,0,0,0,0,0,0,58,58,1024,1024);CHECK(!ops_integrate(&p,&g,1,1,0));
    memset(&parser,0,sizeof(parser));frame(b,-8192);n=0;
    for(i=0;i<11;i++)n+=ops_imu_byte(&parser,b[i]);CHECK(n==1 && parser.yaw_raw==-8192 && parser.good==1);
    b[10]^=1;n=0;for(i=0;i<11;i++)n+=ops_imu_byte(&parser,b[i]);CHECK(n==0 && parser.bad>=1);
    ops_imu_byte(&parser,0x17);ops_imu_byte(&parser,0x55);frame(b,16384);n=0;
    for(i=0;i<11;i++)n+=ops_imu_byte(&parser,b[i]);CHECK(n==1 && parser.yaw_raw==16384);
    memset(&p,0,sizeof(p));p.x_mm=1000;p.y_mm=-2000;p.yaw=1.5f;ops_packet(packet,&p);
    CHECK(packet[0]==0x5c && packet[1]==0 && packet[2]==0 && packet[3]==0x80 && packet[4]==0x3f);
    CHECK(packet[5]==0 && packet[6]==0 && packet[7]==0 && packet[8]==0xc0);
    CHECK(packet[9]==0 && packet[10]==0 && packet[11]==0xc0 && packet[12]==0x3f);
    /* Independent golden CRC: original project's table lookup is checked by host too. */
    CHECK(ops_crc8((const uint8_t *)"123456789",9)==0x0b);
    /* Execute the actual STM32 EXTI ISR code against emulated MMIO. */
    for(i=0;i<100;i++){GPIOA->IDR=(1u<<10)|(1u<<11);EXTI->PR=1u<<8;EXTI9_5_IRQHandler();EXTI->PR=1u;EXTI0_IRQHandler();}
    hw_snapshot(&s);CHECK(s.count[0]==100 && s.count[1]==100 && s.raw[0]==100 && s.raw[1]==100);
    for(i=0;i<100;i++){GPIOA->IDR=0;EXTI->PR=1u<<8;EXTI9_5_IRQHandler();EXTI->PR=1u;EXTI0_IRQHandler();}
    hw_snapshot(&s);CHECK(s.count[0]==0 && s.count[1]==0 && s.raw[0]==200 && s.raw[1]==200);
    EXTI->PR=(1u<<14)|(1u<<15);EXTI15_10_IRQHandler();hw_snapshot(&s);
    CHECK(s.index[0]==1 && s.index[1]==1 && s.count[0]==0 && s.count[1]==0);
    /* Competition axes: +Y forward, +X left; CCW yaw positive, reflected XY. */
    memset(&p,0,sizeof(p));ops_geometry(&g,OPS_AXIS_X_DEG,OPS_AXIS_Y_DEG,0,0,0,0,58,58,1024,1024);
    g.yaw_xy_sign=OPS_YAW_TO_XY_SIGN;
    ops_integrate(&p,&g,0,1024,0);CHECK(near(p.y_mm,turn,.002f)&&near(p.x_mm,0,.002f));
    memset(&p,0,sizeof(p));ops_integrate(&p,&g,-1024,0,0);
    CHECK(near(p.x_mm,-turn,.002f)&&near(p.y_mm,0,.002f));
    memset(&p,0,sizeof(p));p.yaw=OPS_PI/2;
    ops_integrate(&p,&g,0,1024,0);CHECK(near(p.x_mm,turn,.002f)&&near(p.y_mm,0,.002f));
    memset(&p,0,sizeof(p));ops_integrate(&p,&g,0,1024,OPS_PI/2);
    CHECK(near(p.x_mm,2*turn/OPS_PI,.002f)&&near(p.y_mm,2*turn/OPS_PI,.002f));
    memset(&p,0,sizeof(p));ops_geometry(&g,0,90,0,100,200,0,1024/OPS_PI,1024/OPS_PI,1024,1024);
    g.yaw_xy_sign=-1.0f;ops_integrate(&p,&g,10,-20,.1f);
    CHECK(near(p.x_mm,0,.001f)&&near(p.y_mm,0,.001f)&&near(p.yaw,.1f,.00001f));
    return (int)tests_failed;
}
int main(void){return core_run_tests();}
