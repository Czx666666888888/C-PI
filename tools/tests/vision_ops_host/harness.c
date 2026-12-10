/* Real protocol/navigation sources, mocked transport/clock; never drives hardware. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ops_navigation.h"
#include "pi_link.h"

static uint32_t tick=1000;
static uint16_t seq=1;
static float vx,vy,wz, px,py,yaw;
volatile control_mode_t g_control_mode;
volatile uint8_t g_auto_red_grab_done;
uint32_t HAL_GetTick(void) { return tick; }
uint8_t USB_CPI_IsConfigured(void) { return 1; }
int USB_CPI_TrySend(const uint8_t *data, uint16_t n) { (void)data;(void)n;return 0; }
static uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t c=65535;unsigned i;
    while(n--) { c^=(uint16_t)*p++<<8;for(i=0;i<8;i++)c=(uint16_t)((c<<1)^((c&32768)?0x1021:0)); }
    return c;
}
static void send_raw(unsigned type, const uint8_t *payload, unsigned n, int bad) {
    uint8_t b[255]={0xa5,0x5a,1};uint16_t c;unsigned i;
    b[3]=(uint8_t)type;b[4]=(uint8_t)seq;b[5]=(uint8_t)(seq>>8);seq++;b[6]=(uint8_t)n;
    memcpy(b+7,payload,n);c=crc16(b,n+7);b[n+7]=(uint8_t)c;b[n+8]=(uint8_t)(c>>8);
    if(bad)b[n+8]^=1;
    for(i=0;i<n+9;i++)pi_link_rx_byte_isr(b[i]);
    pi_link_process();
}
static void hb(void) { const uint8_t p[4]={0};send_raw(1,p,4,0); }
static void pose(void) {
    uint8_t b[14]={0x5c},c=255;unsigned i,j;
    memcpy(b+1,&px,4);memcpy(b+5,&py,4);memcpy(b+9,&yaw,4);
    for(i=0;i<13;i++){c^=b[i];for(j=0;j<8;j++)c=(uint8_t)((c>>1)^((c&1)?0x8c:0));}
    b[13]=c;for(i=0;i<14;i++)ops_nav_rx_byte_isr(b[i],tick);
}
static void nav(void) { ops_nav_step(tick,1,&vx,&vy,&wz); }
static void position(int dx, int color, int bad) {
    /* Second block is closer to centre: primary must still be first. */
    uint8_t p[14]={0,0,2,0};
    p[4]=(uint8_t)color;p[5]=(uint8_t)dx;p[6]=(uint8_t)(dx>>8);
    p[9]=3;
    send_raw(7,p,sizeof(p),bad);
}
static void activate(unsigned task) {
    uint8_t ack[5];assert(pi_link_request_task((pi_task_code_t)task));pi_link_process();
    assert(g_pi_task_info.state==PI_TASK_WAIT_ACK);
    ack[0]=(uint8_t)g_pi_task_info.request_seq;ack[1]=(uint8_t)(g_pi_task_info.request_seq>>8);
    ack[2]=ack[3]=(uint8_t)task;ack[4]=0;send_raw(8,ack,5,0);
    assert(g_pi_task_info.state==PI_TASK_ACTIVE);
}
static void setup(int dx) {
    pi_filter_config_t cfg={320,240,12};unsigned i;
    pi_link_configure_filter(&cfg);hb();activate(2);
    for(i=0;i<3;i++){tick+=100;hb();position(dx,1,0);pose();nav();}
    assert(g_ops_pose.valid);
}
static void start(void) {
    uint32_t id=ops_nav_align_visual();assert(id);nav();assert(g_ops_nav.ack_id==id);
    assert(g_ops_nav.state==OPS_NAV_RUNNING);
}
static void stopped(void) { assert(vx==0 && vy==0 && wz==0);assert(!ops_nav_motion_permitted(tick)); }
static void recover(void) {
    unsigned i;for(i=0;i<4;i++){tick+=100;hb();position(50,1,0);pose();nav();stopped();}
}
int main(int argc,char **argv) {
    const char *mode=argc>1?argv[1]:"forward";unsigned i;
    if(!strcmp(mode,"rings")) {
        pi_target_t t;uint8_t p[16]={0,0,0,3, 0,0,0,0, 60,0,0,0, 120,0,0,0};
        setup(50);activate(3);
        for(i=0;i<3;i++){tick+=100;hb();send_raw(7,p,sizeof(p),0);pose();nav();}
        pi_link_get_control_target(&t);assert(t.valid && t.dx==60 && t.color==0);start();assert(vx>0);
        p[3]=2;tick+=10;send_raw(7,p,12,0);pose();nav();stopped();
    } else if(!strcmp(mode,"arrive")) {
        setup(9);start();assert(vx==0 && vy==0 && wz==0);
        for(i=0;i<2;i++){tick+=100;hb();position(9,1,0);pose();nav();}
        assert(g_ops_nav.state==OPS_NAV_REACHED);stopped();recover();
    } else {
        if(!strcmp(mode,"rotated"))yaw=1.57079632679f;
        setup(!strcmp(mode,"reverse")?-100:!strcmp(mode,"boundary")?10:50);start();
        if(!strcmp(mode,"forward")) { assert(fabsf(vx-.07f)<1e-5f && vy==0);assert(!ops_nav_align_visual()); }
        else if(!strcmp(mode,"reverse"))assert(fabsf(vx+.07f)<1e-5f);
        else if(!strcmp(mode,"boundary")) {
            assert(fabsf(vx-.014f)<1e-5f);
        } else if(!strcmp(mode,"rotated")) {
            tick+=10;px=.01f;pose();nav();assert(vx>0 && vy>0);
        } else if(!strcmp(mode,"lateral")) {
            tick+=10;py=.01f;pose();nav();assert(vy>0 && vx>0);assert(hypotf(vx,vy)<=.07001f);
        } else if(!strcmp(mode,"yaw")) {
            tick+=10;yaw=.05f;pose();nav();assert(wz<0);
        } else if(!strcmp(mode,"vision_timeout")) {
            tick+=401;hb();pose();nav();stopped();recover();
        } else if(!strcmp(mode,"ops_timeout")) {
            tick+=151;hb();position(50,1,0);nav();stopped();recover();
        } else if(!strcmp(mode,"missing")) {
            const uint8_t p[4]={0,0,0,0};tick+=10;send_raw(7,p,4,0);pose();nav();stopped();recover();
        } else if(!strcmp(mode,"color_change")) {
            tick+=10;position(50,3,0);pose();nav();stopped();recover();
        } else if(!strcmp(mode,"task_change")) {
            assert(pi_link_request_task(PI_TASK_RING));pose();nav();stopped();
        } else if(!strcmp(mode,"disconnect")) {
            pi_link_disconnect_isr();pose();nav();stopped();recover();
        } else if(!strcmp(mode,"ops_error")) {
            ops_nav_rx_error_isr();nav();stopped();recover();
        } else if(!strcmp(mode,"crc")) {
            uint32_t before=g_pi_frame_errors;tick+=100;position(50,1,1);assert(g_pi_frame_errors>before);
            tick+=301;hb();pose();nav();stopped();
        } else if(!strcmp(mode,"sequence")) {
            uint32_t before=g_pi_filter_info.sequence_rejects;
            uint16_t repeated=(uint16_t)(seq-1);
            tick+=200;seq=repeated;position(50,1,0);
            assert(g_pi_filter_info.sequence_rejects>before);
            tick+=201;hb();pose();nav();stopped();
        } else if(!strcmp(mode,"age")) {
            uint8_t p[9]={0x91,1,1,0,1,50,0,0,0}; /* Source age 401ms. */
            tick+=10;send_raw(7,p,sizeof(p),0);pose();nav();stopped();
        } else if(!strcmp(mode,"white")) {
            pi_localization_t loc;tick+=10;position(50,7,0);pose();nav();stopped();
            pi_link_get_localization(&loc);assert(loc.valid && loc.blocks[0].color==7);
        } else if(!strcmp(mode,"length")) {
            uint8_t p[4]={0,0,8,0};uint32_t before=g_pi_frame_errors;
            tick+=100;send_raw(7,p,4,0);assert(g_pi_frame_errors>before);
            tick+=301;hb();pose();nav();stopped();
        } else if(!strcmp(mode,"ack")) {
            uint8_t ack[5]={0,0,3,3,0};activate(3);
            assert(pi_link_request_task(PI_TASK_BLOCK));pi_link_process();
            send_raw(8,ack,5,0);assert(g_pi_task_info.state==PI_TASK_WAIT_ACK);
            assert(g_pi_task_info.mismatched_acks);pose();nav();stopped();
        } else if(!strcmp(mode,"heartbeat")) {
            tick+=1500;position(50,1,0);pose();nav();stopped();hb();recover();
        } else if(!strcmp(mode,"deadline")) {
            for(i=0;i<100;i++){tick+=100;hb();position(50,1,0);pose();nav();}
            assert(g_ops_nav.state==OPS_NAV_GOAL_TIMEOUT);stopped();recover();
        } else { assert(!"unknown scenario"); }
    }
    puts(mode);return 0;
}
