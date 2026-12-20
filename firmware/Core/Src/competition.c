#include "competition.h"
#include "competition_config.h"
#include <string.h>
#include <math.h>

mission_t g_mission;
static uint8_t empty(mission_stock_t s) { return (uint8_t)(s.known && !s.color); }
static uint8_t contains(mission_stock_t s, uint8_t c) { return (uint8_t)(s.known && s.color==c); }
static void stock(mission_stock_t *s, uint8_t c) { s->color=c;s->known=1U; }
static void record(mission_t *m, uint32_t now, uint8_t mech, uint8_t mat, uint32_t raw) {
    mission_event_t *e;
    if(m->log_count>=MISSION_LOG_SIZE) return;
    e=&m->log[m->log_count++]; e->tick=now;e->id=m->request.id;e->raw_error=raw;
    e->batch=m->batch;e->item=m->item;e->phase=m->phase;e->action=m->request.action;
    e->mechanical=mech;e->material=mat;
    e->received=m->child_received;e->observed=0;
}
void mission_fail(mission_t *m, mission_error_t error, uint32_t raw, uint32_t now) {
    if(m->state==M_FAILED || m->state==M_COMPLETE) return;
    m->error=error;m->raw_error=raw;m->state=M_FAILED;
    if(m->awaiting && m->request.kind==MC_ARM && m->request.action!=ARM_HOME && m->request.action!=ARM_STOW && m->request.action!=ARM_SCAN &&
       m->request.action!=ARM_VIEW && m->request.action!=ALIGN_SLOT) {
        /* A failed transfer may have moved material: never retry/count blindly. */
        m->hand.known=0U;
        if(m->request.action==TAKE || m->request.action==STOW) m->car[m->request.slot].known=0U;
        if(m->request.action==PLACE_C || m->request.action==PICK_C) m->c[m->request.slot].known=0U;
        if(m->request.action==PLACE_T) m->bottom[m->request.slot].known=0U;
        if(m->request.action==STACK_T) m->top[m->request.slot].known=0U;
    }
    record(m,now,m->child_mechanical,m->child_material,raw);m->awaiting=0U;
}
uint8_t mission_parse_code(mission_t *m, const char *s, uint8_t n) {
    uint8_t b,i,cm[2]={0,0},sm;
    if(n!=15U || s[3]!='+' || s[7]!='+' || s[11]!='+') return 0U;
    for(b=0;b<2U;b++) {
        sm=0U;
        for(i=0;i<3U;i++) {
            uint8_t c=(uint8_t)(s[b*8U+i]-'0'),slot=(uint8_t)(s[b*8U+4U+i]-'0');
            if(c<1U || c>6U || slot<1U || slot>3U || (cm[b]&(1U<<c)) || (sm&(1U<<slot))) return 0U;
            cm[b]|=(uint8_t)(1U<<c);sm|=(uint8_t)(1U<<slot);
        }
    }
    if(cm[0]!=cm[1]) return 0U;
    for(b=0;b<2U;b++) for(i=0;i<3U;i++) {
        m->colors[b][i]=(uint8_t)(s[b*8U+i]-'0');m->cslots[b][i]=(uint8_t)(s[b*8U+4U+i]-'1');
    }
    memcpy(m->code,s,15U);m->code[15]=0;return 1U;
}
static void add(mission_t *m, uint8_t kind, uint8_t action, uint8_t slot, uint8_t color,
                uint8_t batch, uint8_t item, uint8_t phase, float x, float y, uint8_t cross) {
    mission_request_t *q;
    if(m->length>=MISSION_PROGRAM_SIZE) { mission_fail(m,ME_CONFIG,1U,m->started);return; }
    q=&m->program[m->length++];memset(q,0,sizeof(*q));
    q->kind=kind;q->action=action;q->slot=slot;q->color=color;q->batch=batch;q->item=item;q->phase=phase;
    q->x=x;q->y=y;q->cross_zone=cross;
    q->yaw_deg=m->build_yaw;
}
static void nav(mission_t *m,uint8_t b,uint8_t i,uint8_t p,uint8_t point,uint8_t cross) {
    competition_point_t v=g_competition_config.points[point];
    add(m,MC_NAV,0,point,0,b,i,p,v.x,v.y,cross);
}
static void arm(mission_t *m,uint8_t b,uint8_t i,uint8_t p,uint8_t a,uint8_t s,uint8_t c) {
    add(m,MC_ARM,a,s,c,b,i,p,0,0,0);
}
static uint8_t different_yaw(float a,float b) {return (uint8_t)(fabsf(remainderf(a-b,360.0f))>.01f);}
static void turn_at(mission_t *m,uint8_t b,uint8_t p,uint8_t point,float yaw) {
    competition_point_t pivot=g_competition_config.points[point];
    if(!different_yaw(m->build_yaw,yaw)) return;
    m->build_yaw=yaw;add(m,MC_TURN,0,point,0,b,0,p,pivot.x,pivot.y,1);
}
/* Observe only after the empty arm has reached the shared carry height. */
static void observe(mission_t *m,uint8_t batch,uint8_t item,uint8_t phase,
                    uint8_t action,uint8_t slot,uint8_t color) {
    const mission_request_t *last=&m->program[m->length-1U];
    add(m,MC_ARM,ARM_VIEW,slot,color,batch,item,phase,last->x,last->y,0);
    add(m,MC_OBSERVE,action,slot,color,batch,item,phase,last->x,last->y,0);
    if(action==OBS_ROW) arm(m,batch,item,phase,ARM_STOW,0,0);
    else arm(m,batch,item,phase,ALIGN_SLOT,slot,color);
}
/* Keep item as the QR index. Load C/B/A, unload A/B/C at both stations. */
static uint8_t car_slot(uint8_t item) { return (uint8_t)(2U-item); }
static void build_batches(mission_t *m) {
    uint8_t b,i,c,s;
    /* ARM_HOME stays stowed through QR and K. The final approach to R prepares lift and rack in parallel. */
    nav(m,0,0,P_RAW,CP_K,1);
    turn_at(m,0,P_RAW,CP_K,g_competition_config.raw_yaw_deg);
    nav(m,0,0,P_RAW,CP_R,1);
    for(b=0;b<2U;b++) {
        for(i=0;i<3U;i++) {
            c=m->colors[b][i];arm(m,b,i,P_RAW,PICK_RAW,0,c);arm(m,b,i,P_RAW,STOW,car_slot(i),c);
        }
        arm(m,b,2,P_RAW,ARM_STOW,0,0);
        /* Only after the third transfer, move to the separate departure pivot. */
        nav(m,b,2,P_C_PLACE,CP_R_TURN,1);
        if(different_yaw(m->build_yaw,g_competition_config.c_yaw_deg))
            turn_at(m,b,P_C_PLACE,CP_R_TURN,m->build_yaw+90.0f);
        nav(m,b,0,P_C_PLACE,CP_W,1);
        turn_at(m,b,P_C_PLACE,CP_W,g_competition_config.c_yaw_deg);
        /* Unload 0/30/60 degrees while keeping each colour paired with its QR ring. */
        for(i=3U;i>0U;) {
            --i;
            c=m->colors[b][i];s=m->cslots[b][i];
            nav(m,b,i,P_C_PLACE,(uint8_t)(CP_C1+s),0);
            observe(m,b,i,P_C_PLACE,OBS_SLOT,s,c);
            arm(m,b,i,P_C_PLACE,TAKE,car_slot(i),c);arm(m,b,i,P_C_PLACE,PLACE_C,s,c);
            /* PLACE_C already raises to carry height. The last ring is
             * picked in place, with a fresh block observation. */
            if(i) arm(m,b,i,P_C_PLACE,ARM_STOW,0,0);
        }
        /* This loop only starts after all THREE PLACE_C motions. */
        for(i=0;i<3U;i++) {
            c=m->colors[b][i];s=m->cslots[b][i];
            if(i) nav(m,b,i,P_C_PICK,(uint8_t)(CP_C1+s),0);
            arm(m,b,i,P_C_PICK,PICK_C,s,c);arm(m,b,i,P_C_PICK,STOW,car_slot(i),c);
            arm(m,b,i,P_C_PICK,ARM_STOW,0,0);
        }
        /* Leave the last pickup directly for the turn at WN. */
        nav(m,b,0,P_T_PLACE,CP_WN,1);
        turn_at(m,b,P_T_PLACE,CP_WN,g_competition_config.t_yaw_deg);
        nav(m,b,0,P_T_PLACE,CP_N,1);
        for(i=3U;i>0U;) {
            --i;
            c=m->colors[b][i];s=m->cslots[0][i];
            /* Second batch looks up colour in batch 1; runtime verifies the
             * action-based map before emitting this instruction. Never group 4. */
            if(b) { uint8_t j;for(j=0;j<3U;j++) if(m->colors[0][j]==c) s=m->cslots[0][j]; }
            nav(m,b,i,P_T_PLACE,(uint8_t)(CP_T1+s),0);
            observe(m,b,i,P_T_PLACE,OBS_SLOT,s,c);
            arm(m,b,i,P_T_PLACE,TAKE,car_slot(i),c);arm(m,b,i,P_T_PLACE,b?STACK_T:PLACE_T,s,c);
            arm(m,b,i,P_T_PLACE,ARM_STOW,0,0);
        }
        /* N is the exit onto the J lane, never an inter-slot waypoint. */
        nav(m,b,0,P_T_PLACE,CP_N,0);
        nav(m,b,0,b?P_HOME:P_RAW,CP_J,1); /* N -> J */
        turn_at(m,b,b?P_HOME:P_RAW,CP_J,b?g_competition_config.chassis_yaw_deg:g_competition_config.raw_yaw_deg);
        if(!b) { nav(m,1,0,P_RAW,CP_RLINE,1);nav(m,1,0,P_RAW,CP_R,0); } /* J -> R; no refill fiction */
    }
    nav(m,1,2,P_HOME,CP_Q,1); /* J -> Q, no QR request */
    nav(m,1,2,P_HOME,CP_E2,1);nav(m,1,2,P_HOME,CP_S2,1);
    arm(m,1,2,P_HOME,ARM_STOW,0,0);
}
void mission_init(mission_t *m, uint32_t now) {
    uint8_t i;memset(m,0,sizeof(*m));m->state=M_WAIT_READY;m->started=now;
    for(i=0;i<3U;i++) { stock(&m->car[i],0);stock(&m->c[i],0);stock(&m->bottom[i],0);stock(&m->top[i],0); }
    stock(&m->hand,0);
    m->build_yaw=g_competition_config.chassis_yaw_deg;
    arm(m,0,0,P_START,ARM_HOME,0,0);
    nav(m,0,0,P_SCAN,CP_E2,1);nav(m,0,0,P_SCAN,CP_Q,1);
    add(m,MC_QR,0,0,0,0,0,P_SCAN,g_competition_config.points[CP_Q].x,g_competition_config.points[CP_Q].y,0);
}
void mission_ready(mission_t *m,uint32_t now) {
    (void)now;
    if(m->state==M_WAIT_READY) m->state=M_RUNNING; /* KEY/preflight time counts toward match */
}
uint8_t mission_next(mission_t *m,uint32_t now,mission_request_t *q) {
    mission_request_t *p;
    if(m->state!=M_RUNNING || m->awaiting) return 0U;
    if(m->pc==m->length) {
        uint8_t i;
        if(!m->arm_stowed || !empty(m->hand) || m->picks!=12U || m->places!=12U) {
            mission_fail(m,ME_INVENTORY,5,now);return 0;
        }
        for(i=0;i<3;i++) if(!empty(m->car[i]) || !empty(m->c[i]) || !m->bottom[i].known ||
          !m->bottom[i].color || !contains(m->top[i],m->bottom[i].color)) {
            mission_fail(m,ME_INVENTORY,6,now);return 0;
        }
        m->state=M_COMPLETE;record(m,now,1U,0U,0);return 0U;
    }
    p=&m->program[m->pc];m->batch=p->batch;m->item=p->item;m->phase=p->phase;
    m->request=*p;m->request.id=0U;
    m->child_received=m->child_mechanical=m->child_material=0U;
    if((p->kind==MC_NAV || p->kind==MC_TURN) && (!m->arm_stowed || !empty(m->hand))) {mission_fail(m,ME_INVENTORY,2,now);return 0;}
    if(p->kind==MC_OBSERVE) {
        uint8_t i,base=(uint8_t)(p->phase==P_T_PLACE && p->batch);
        mission_stock_t *row=p->phase==P_C_PLACE?m->c:m->bottom;
        if(!m->at_view || !empty(m->hand)) {mission_fail(m,ME_INVENTORY,2,now);return 0;}
        for(i=0;i<3;i++) {
            if(!row[i].known || (base && (!row[i].color || row[i].color>6 ||
               m->store_slot_by_color[row[i].color]!=i+1U)) ||
               (!base && (p->action==OBS_ROW || i==p->slot) && row[i].color)) {
                mission_fail(m,ME_INVENTORY,7,now);return 0;
            }
        }
        if(p->action==OBS_SLOT && (p->item>=3U || !contains(m->car[car_slot(p->item)],p->color) ||
           (base && (!contains(row[p->slot],p->color) || !empty(m->top[p->slot]))))) {
            mission_fail(m,ME_INVENTORY,8,now);return 0;
        }
    }
    if(p->kind==MC_ARM) {
        uint8_t ok=1U;uint8_t s=p->slot,c=p->color;
        switch(p->action) {
        case PICK_RAW: ok=empty(m->hand);break;
        case STOW: ok=(uint8_t)(contains(m->hand,c)&&empty(m->car[s]));break;
        case ALIGN_SLOT:
            ok=(uint8_t)(m->at_view && empty(m->hand) && m->pc &&
                m->program[m->pc-1U].action==OBS_SLOT && m->program[m->pc-1U].slot==s);
            break;
        case TAKE:
            ok=(uint8_t)(empty(m->hand) && contains(m->car[s],c) && m->pc &&
                m->program[m->pc-1U].action==ALIGN_SLOT && m->program[m->pc-1U].color==c);
            break;
        case PLACE_C: ok=(uint8_t)(contains(m->hand,c)&&empty(m->c[s]));break;
        case PICK_C: ok=(uint8_t)(empty(m->hand)&&contains(m->c[s],c));break;
        case PLACE_T: ok=(uint8_t)(contains(m->hand,c)&&empty(m->bottom[s]));break;
        case STACK_T: ok=(uint8_t)(contains(m->hand,c)&&contains(m->bottom[s],c)&&empty(m->top[s])&&m->store_slot_by_color[c]==s+1U);break;
        default: ok=empty(m->hand);break;
        }
        if(!ok) {mission_fail(m,ME_INVENTORY,3,now);return 0;}
    }
    m->request=*p;m->request.id=++m->next_id;if(!m->request.id) m->request.id=++m->next_id;
    m->child_received=m->child_mechanical=m->child_material=0U;
    m->submitted=now;m->awaiting=1U;*q=m->request;return 1U;
}
void mission_accept(mission_t *m,const mission_result_t *r,uint32_t now) {
    mission_request_t *q=&m->request;uint8_t s=q->slot,c=q->color;
    if(m->state!=M_RUNNING || !m->awaiting || r->id!=q->id || !r->done) return;
    m->child_received=r->received;m->child_mechanical=r->mechanical;m->child_material=r->material;
    if(!r->received) {mission_fail(m,ME_REQUEST,r->raw_error,now);return;}
    if(r->raw_error) {mission_fail(m,(q->kind==MC_NAV || q->kind==MC_TURN)?ME_NAV:ME_ARM,r->raw_error,now);return;}
    if(q->kind==MC_OBSERVE && !r->observed) {mission_fail(m,ME_TARGET,9,now);return;}
    if(!r->mechanical) {
        mission_fail(m,ME_UNCONFIRMED,r->raw_error,now);return;
    }
    if(q->kind==MC_QR) {
        if(!mission_parse_code(m,r->qr,15U)) {mission_fail(m,ME_TARGET,4,now);return;}
        build_batches(m);if(m->state==M_FAILED) return;
    }
    if(q->kind==MC_ARM) {
        m->arm_stowed=0U;m->at_view=(uint8_t)(q->action==ARM_VIEW || q->action==ALIGN_SLOT);
        switch(q->action) {
        case ARM_HOME: case ARM_STOW:m->arm_stowed=1U;break;
        case PICK_RAW:stock(&m->hand,c);m->picks++;break;
        case STOW:stock(&m->hand,0);stock(&m->car[s],c);break;
        case TAKE:stock(&m->car[s],0);stock(&m->hand,c);break;
        case PLACE_C:stock(&m->hand,0);stock(&m->c[s],c);m->places++;break;
        case PICK_C:stock(&m->c[s],0);stock(&m->hand,c);m->picks++;break;
        case PLACE_T:stock(&m->hand,0);stock(&m->bottom[s],c);m->store_slot_by_color[c]=s+1U;m->places++;break;
        case STACK_T:stock(&m->hand,0);stock(&m->top[s],c);m->places++;break;
        }
        record(m,now,r->mechanical,r->material,0);
    } else if(q->kind==MC_OBSERVE && m->log_count<MISSION_LOG_SIZE) {
        record(m,now,1,0,0);m->log[m->log_count-1U].observed=r->observed;
    } else if(q->kind==MC_QR) record(m,now,1,0,0);
    m->completed_id=r->id;m->awaiting=0U;m->pc++;
}
