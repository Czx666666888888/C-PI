#ifndef CPI_COMPETITION_COMM_H
#define CPI_COMPETITION_COMM_H
/* Private to competition_port.c. Task04 owns the rolling budget and snapshot. */
enum {
    COMM_CHASSIS=0x74020U, COMM_POSE, COMM_OPS_RX, COMM_JUMP, COMM_HEARTBEAT,
    COMM_MODE, COMM_TASK06, COMM_PI_RX, COMM_CAN, COMM_GM, COMM_MULTI,
    COMM_COMMAND, COMM_BUS_OFF
};
enum { COMM_OTHER, COMM_DRIVE, COMM_TURN, COMM_HANDOFF };
typedef struct {
    uint32_t ops_age,ops_rx,pi_age,pi_rx,can,gm,late,oneshot,bus_off;
    uint32_t code;
    uint8_t ready,pose,online,automatic,jump,stage,batch,addr,cmd;
} comm_sample_t;
static comm_sample_t comm_base;
static volatile comm_sample_t comm_failure;
static struct {uint32_t at;uint8_t used;} comm_budget;

static uint8_t comm_stage(const mission_t *m) {
    uint8_t kind=m->request.kind;
    if(kind!=MC_NAV && kind!=MC_TURN) return COMM_OTHER;
    if(m->awaiting) return kind==MC_NAV?COMM_DRIVE:COMM_TURN;
    /* Only the scheduler boundary between completed and next motion.
     * No timed grace that could cross into a gripper or camera operation. */
    if(m->completed_id && m->request.id==m->completed_id && m->pc<m->length &&
       (m->program[m->pc].kind==MC_NAV || m->program[m->pc].kind==MC_TURN))
        return COMM_HANDOFF;
    return COMM_OTHER;
}
static uint8_t transport_fault(uint32_t now,uint8_t transit,uint32_t pi,uint32_t can,uint16_t gm) {
    if(comm_budget.used && now-comm_budget.at>=200U) comm_budget.used=0;
    if(!pi && !can && !gm) return 0;
    if(!transit || comm_budget.used || pi>1U || can>1U || gm>1U || pi+can+gm!=1U) return 1;
    comm_budget.used=1;comm_budget.at=now;
    return 0;
}
static uint32_t comm_check(uint32_t now,const comm_sample_t *s) {
    uint32_t pi=s->pi_rx-comm_base.pi_rx,can=s->can-comm_base.can;
    uint16_t gm=(uint16_t)(s->gm-comm_base.gm);
    if(s->bus_off!=comm_base.bus_off) return COMM_BUS_OFF;
    if(!s->ready) return COMM_CHASSIS;
    if(s->ops_rx!=comm_base.ops_rx) return COMM_OPS_RX;
    if(!s->pose) return s->jump?COMM_JUMP:COMM_POSE;
    if(!s->online) return COMM_HEARTBEAT;
    if(!s->automatic) return COMM_MODE;
    if(s->late>=50U) return COMM_TASK06;
    if(s->oneshot!=comm_base.oneshot) return COMM_COMMAND;
    if(transport_fault(now,s->stage!=COMM_OTHER,pi,can,gm)) {
        if((!!pi+!!can+!!gm)>1) return COMM_MULTI;
        return pi?COMM_PI_RX:can?COMM_CAN:COMM_GM;
    }
    comm_base=*s;
    return 0;
}
static unsigned comm_limit(uint32_t n) {return n>99999U?99999U:(unsigned)n;}
static uint8_t comm_oled(char rows[8][22],uint32_t raw) {
    static const char *const names[]={"CHASSIS NOT READY","OPS INVALID","OPS RX ERROR",
        "OPS POSE JUMP","PI HEARTBEAT","AUTO MODE LOST","TASK06 LATE",
        "PI RX ERROR","CHASSIS CAN TX","GM6020 CAN TX","MULTIPLE DROPS",
        "CAN COMMAND FAIL","CAN BUS OFF"};
    static const char *const stages[]={"OTHER","DRIVE","TURN","HANDOFF"};
    comm_sample_t s;
    if(raw<COMM_CHASSIS || raw>COMM_BUS_OFF || comm_failure.code!=raw) return 0;
    s=comm_failure;
    memset(rows,0,8U*22U);
    snprintf(rows[0],22,"ERR:2 RAW:%08lX",(unsigned long)raw);
    snprintf(rows[1],22,"%s",names[raw-COMM_CHASSIS]);
    snprintf(rows[2],22,"B%u %s T6:%ums",(unsigned)s.batch+1U,stages[s.stage],
             (unsigned)(s.late>999U?999U:s.late));
    snprintf(rows[3],22,"OPS:%ums RX:%u",comm_limit(s.ops_age),comm_limit(s.ops_rx));
    snprintf(rows[4],22,"PI:%ums RX:%u",comm_limit(s.pi_age),comm_limit(s.pi_rx));
    snprintf(rows[5],22,"CAN:%u GM:%u",comm_limit(s.can),comm_limit(s.gm));
    snprintf(rows[6],22,"P%u C%u G%u",comm_limit(s.pi_rx-comm_base.pi_rx),
             comm_limit(s.can-comm_base.can),(unsigned)(uint16_t)(s.gm-comm_base.gm));
    if(s.can!=comm_base.can && s.bus_off==comm_base.bus_off)
        snprintf(rows[7],22,"CAN ID:%u CMD:%02X",(unsigned)s.addr,(unsigned)s.cmd);
    else snprintf(rows[7],22,"CAN ID:-- CMD:--");
    return 1;
}
#endif
