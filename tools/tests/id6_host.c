#include "robot_control_config.h"
#include "id6_position_test.h"
#include "X_V2.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define CAN1 1
#define CAN_ID_EXT 4
#define CAN_RTR_DATA 0
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
typedef struct {int Instance;} CAN_HandleTypeDef;
typedef struct {unsigned IDE,RTR,ExtId,DLC;} CAN_RxHeaderTypeDef;
static unsigned tick, g_chassis_can_tx_drop_count,enable,moves,stops,pos;
static int rx=1;
static unsigned HAL_GetTick(void) {return tick;}
#include "id6.inc"
void can_SendCmd(volatile uint8_t *p,uint8_t len) {
    CAN_HandleTypeDef bus={CAN1};
    CAN_RxHeaderTypeDef h={CAN_ID_EXT,CAN_RTR_DATA,0x600,7};
    uint8_t data[8]={0x36,0,0,0,pos>>8,pos,0x6B};
    assert(p[0]==6 && p[len-1]==0x6B);
    switch(p[1]) {
    case 0x36:case 0x35:
        if(!rx) break;
        tick++; /* ISR may timestamp after entry into poll */
        if(p[1]==0x35) {data[0]=0x35;data[4]=0x6B;h.DLC=5;}
        competition_can_feedback(&bus,&h,data);break;
    case 0xF3:assert(++enable==1 && p[3]==1);break;
    case 0xFD:
        assert(++moves==1 && enable==1 && len==16 && p[2]==0);
        assert(p[3]==0 && p[4]==100 && p[5]==0 && p[6]==100 && p[7]==0 && p[8]==200);
        assert(!p[9] && !p[10] && p[11]==14 && p[12]==16 && p[13]==2 && p[14]==0);
        break;
    case 0xFE:stops++;break;
    default:assert(0);
    }
}
#define mode(x) (!strcmp(argv[1],x))
int main(int argc,char **argv) {
    assert(argc==2);
    if(mode("wrap")) tick=0xffffff80U;
    if(mode("no_rx")) rx=0;
    if(mode("wrong_start")) pos=3600;
    id6_test_init();
    for(int i=0;i<1400;i++) {
        if(moves) {
            if(mode("loss")) rx=0;
            else if(mode("tx_drop")) g_chassis_can_tx_drop_count++;
            else if(mode("stop")) g_id6_stop=1;
            else if(!mode("timeout")) pos=3600;
        }
        if(mode("drift") && g_id6_test.state==ID6_HOLD) pos=3000;
        id6_test_poll();tick+=10;
    }
    assert(moves==(!mode("no_rx") && !mode("wrong_start")));
    if(mode("hold") || mode("wrap")) assert(g_id6_test.state==ID6_HOLD && !stops && pos==3600);
    else {
        assert(stops==1 && g_id6_test.state==ID6_FAULT);
        assert(g_id6_test.error==(mode("no_rx")?3:mode("wrong_start")?4:mode("loss")?5:
                mode("tx_drop")?2:mode("timeout")?6:mode("drift")?7:1));
        rx=1;pos=0;id6_test_poll();assert(g_id6_test.state==ID6_FAULT);
    }
    return 0;
}
