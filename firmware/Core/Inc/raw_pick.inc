/* Included by competition_port.c. Task06 owns the rack and gimbal.
 * Task2: collision home, latch CPOS, FD absolute moves, C6 visual velocity.
 * All angles are degrees. Outwards is direction 0 and decreasing CPOS. */
enum { R_MODE=1,R_CURRENT,R_CONFIG,R_START,R_HOME,R_CHECK,R_ZERO,R_MOVE,R_TRACK,R_LOCK,R_PARK };
#define RACK_OBSERVE_DEG 116.5f  /* 11 teeth, 34-tooth pinion */
#define RACK_ACC 300U
#define RACK_UPDATE_MS 10U
#define RACK_MAX_RPM 24.f
#define RACK_TIMEOUT 8000U
static struct {
    uint8_t active;
    volatile uint8_t state; /* Sampled by the ID6 status ISR. */
    uint8_t busy,cleared,enabled,running,turning,query;
    float zero,goal,yaw,locked;
    uint32_t since,rx,after,last,errors,epoch,started,write_at,last_query;
    uint32_t drive_since;
    uint8_t batch,calibrated;
    uint32_t stable_at,pos_at,vel_at,stable_epoch;
    float anchor;
    uint8_t samples;
    uint32_t prep_at;
    float origin;
    uint8_t pending,tx,moved;
} rack;

enum {
    R_REPLY=0x81040, R_POS_LOST, R_VEL_LOST, R_GAP, R_STALL, R_DISABLED,
    R_STATUS_LOST=0x81048, R_UNSTABLE, /* 81046 and 81047 reserved */
    R_TX_FAIL=0x81050, R_NO_ACK, R_REJECTED, R_NO_START, R_NOT_REACHED
};
#define R_TX_GAP_MS 10U
#define R_ACK_MS 300U
#define R_START_MS 500U
#define R_ZERO_MS 100U
#define R_ZERO_SPAN 0.5f
#define R_STATUS_MS 300U
static int rack_loss(const axis_feedback_t *a,uint32_t now) {
    if(!a->pos_seen || now-a->pos_tick>=100U) return R_POS_LOST;
    return R_VEL_LOST;
}
/* X V2 0x3A: bit 2 indicates stall, bit 3 is driver protection. */
#define R_STALL_BIT 0x04U
#define R_PROTECT_BIT 0x08U
#define R_PARK_STALL_MS 100U
static volatile struct {
    uint32_t since,span;
    uint8_t pending;
} rack_stall;
static uint8_t rack_station_park(void) {
    uint8_t phase=g_mission.phase;
    return rack.state==R_PARK && (phase==P_C_PLACE || phase==P_C_PICK || phase==P_T_PLACE);
}
static int rack_drive(uint16_t flags) {
    if(flags&(R_STALL_BIT|R_PROTECT_BIT)) return R_STALL;
    return flags && !(flags&1U)?R_DISABLED:0;
}
/* Called once per validated CAN status, never from the control polling loop.
 * Preserve the first confirmed fault even if a normal frame follows before Task06. */
static void rack_status_rx(uint16_t v,uint32_t now) {
    uint16_t effective=v;
    uint8_t parked=rack_station_park();
    if(rack.state<R_MOVE) {
        /* Homing owns the original one-shot clear and enable handshake. */
        rack_last_flags=v;rack_status_at=now;
        rack_flags=v|(rack_flags&(R_STALL_BIT|R_PROTECT_BIT));
        return;
    }
    if(rack_drive(rack_flags)) {
        /* Keep the ordinary warning latched until Task06 verifies recovery.
         * Protection and loss of enable must still supersede it immediately. */
        if(parked && rack_stall.span>=R_PARK_STALL_MS && (rack_flags&13U)==5U) {
            if(now-rack_status_at>=R_STATUS_MS) return;
            rack_last_flags=v;rack_status_at=now;
            if((v&9U)!=1U) rack_flags=v&~R_STALL_BIT;
            if(v&12U) recovery.good=0;
        }
        return;
    }
    if(parked && (v&(1U|R_STALL_BIT|R_PROTECT_BIT))==(1U|R_STALL_BIT)) {
        if(!rack_stall.pending || now-rack_status_at>=R_STATUS_MS) rack_stall.since=now;
        rack_stall.pending=1;
        rack_stall.span=now-rack_stall.since;
        if(rack_stall.span<R_PARK_STALL_MS) effective&=~R_STALL_BIT;
        else rack_stall.pending=0;
    } else {
        rack_stall.pending=0;rack_stall.span=0;
        /* A disabled drive is a fault even with a simultaneous stall warning. */
        if(parked && !(v&1U) && !(v&R_PROTECT_BIT)) effective&=~R_STALL_BIT;
    }
    rack_last_flags=v;rack_status_at=now;rack_flags=effective;
}
typedef struct {
    uint32_t code,pos_age,vel_age,ms,stall_ms,status_age;
    int pos10,rpm10,err10;
    uint16_t flags,reply;
    int goal10;
    uint8_t state,samples,clear,en,tx,moved,filtered;
} rack_diag_t;
static volatile rack_diag_t rack_diag;
static void rack_snapshot(uint32_t code) {
    rack_diag_t v;
    axis_feedback_t a;
    uint32_t now;
    taskENTER_CRITICAL();
    v.reply=rack_fd_reply;
    a=feedback[1];v.flags=rack.state>=R_MOVE?rack_last_flags:(rack_flags?rack_flags:rack_last_flags);
    v.stall_ms=rack_stall.span;v.filtered=rack_station_park();
    v.status_age=HAL_GetTick()-rack_status_at;
    now=HAL_GetTick();
    taskEXIT_CRITICAL();
    v.code=code;v.state=rack.state;v.samples=rack.samples;
    v.clear=rack.cleared;v.en=rack.enabled;
    v.pos_age=a.pos_seen?now-a.pos_tick:9999U;
    v.vel_age=a.vel_seen?now-a.vel_tick:9999U;
    v.ms=rack.samples>1U?rack.pos_at-rack.stable_at:0;
    v.tx=rack.tx;v.moved=rack.moved;
    v.goal10=(int)roundf(rack.goal*10.f);
    v.pos10=(int)roundf(a.pos*10.f);v.rpm10=(int)roundf(a.rpm*10.f);
    v.err10=(int)roundf((a.pos-(rack.state==R_LOCK?rack.locked:
                         rack.state>=R_MOVE?rack.goal:rack.anchor))*10.f);
    taskENTER_CRITICAL();rack_diag=v;taskEXIT_CRITICAL();
}
static void rack_park_display(char rows[8][22],const rack_diag_t *v) {
    unsigned f=v->flags&255U;
    const char *why=(f&R_PROTECT_BIT)?"PROTECT":v->code==R_DISABLED?"DISABLED":
        v->code==R_STALL?"STALL":(f&R_STALL_BIT)?"ST PENDING":"OK";
    snprintf(rows[0],22,"ID6 PARK %s",v->code?"FAULT":"MON");
    if(v->code) snprintf(rows[1],22,"ERR:8 RAW:%08lX",(unsigned long)v->code);
    else snprintf(rows[1],22,"B:%u ITEM:%u ARM:%u",g_mission.batch+1U,g_mission.item+1U,(unsigned)ast);
    snprintf(rows[2],22,"WHY:%s",why);
    snprintf(rows[3],22,"3A:%02X EN:%u ST:%u P:%u",f,f&1U,(f>>2)&1U,(f>>3)&1U);
    snprintf(rows[4],22,"ST:%lums LIM:%u",(unsigned long)v->stall_ms,v->filtered?R_PARK_STALL_MS:0U);
    snprintf(rows[5],22,"3A AGE:%lums",(unsigned long)v->status_age);
    snprintf(rows[6],22,"POSx10:%d",v->pos10);
    snprintf(rows[7],22,"RPMx10:%d D:%d",v->rpm10,v->err10);
}
static void rack_display(char rows[8][22],const rack_diag_t *v) {
    static const char *const stages[]={"--","MODE","CURRENT","CONFIG","START","HOME",
        "CHECK","ZERO","MOVE","TRACK","LOCK","PARK"};
    static const char *const causes[]={"CAN REPLY","POS TIMEOUT","VEL TIMEOUT","CAN GAP",
        "STALL","DISABLED","RESERVED","RESERVED","NO STATUS","UNSTABLE"};
    if(v->state==R_PARK && (v->code==R_STALL || v->code==R_DISABLED)) {
        rack_park_display(rows,v);return;
    }
    if(v->state==R_MOVE) {
        static const char *const errors[]={"TX FAILED","NO ACK","FD REJECT","NO START","NOT AT GOAL"};
        const char *why=v->code>=R_TX_FAIL && v->code<=R_NOT_REACHED?errors[v->code-R_TX_FAIL]:
            v->code>=R_REPLY && v->code<=R_UNSTABLE?causes[v->code-R_REPLY]:
            v->code?"CHECK RAW":!v->reply?"WAIT ACK":v->moved?"MOVING":"WAIT START";
        snprintf(rows[0],22,"ID6 MOVE %s",v->code?"FAULT":"RUN");
        if(v->code) snprintf(rows[1],22,"ERR:8 RAW:%08lX",(unsigned long)v->code);
        else snprintf(rows[1],22,"ABS ANGLE x0.1 DEG");
        snprintf(rows[2],22,"WHY:%s",why);
        if(v->code==R_STALL || v->code==R_DISABLED)
            snprintf(rows[3],22,"3A:%02X EN:%u ST:%u P:%u",v->flags&255U,v->flags&1U,(v->flags>>2)&1U,(v->flags>>3)&1U);
        else if(v->reply) snprintf(rows[3],22,"TX:%u/2 ACK:%02X",(unsigned)v->tx,(unsigned)(v->reply&255U));
        else snprintf(rows[3],22,"TX:%u/2 ACK:--",(unsigned)v->tx);
        snprintf(rows[4],22,"GOALx10:%d",v->goal10);
        snprintf(rows[5],22,"POSx10:%d",v->pos10);
        snprintf(rows[6],22,"RPMx10:%d D:%d",v->rpm10,v->err10);
        snprintf(rows[7],22,"START:%u P:%lu V:%lu",(unsigned)v->moved,
            (unsigned long)(v->pos_age>999?999:v->pos_age),(unsigned long)(v->vel_age>999?999:v->vel_age));
        return;
    }
    snprintf(rows[0],22,"ID6 %s %s",stages[v->state],v->code?"FAULT":"INIT");
    if(v->code) snprintf(rows[1],22,"ERR:8 RAW:%08lX",(unsigned long)v->code);
    else snprintf(rows[1],22,"HOME - DRIVE OFF");
    snprintf(rows[2],22,"WHY:%s",v->code>=R_REPLY && v->code<=R_UNSTABLE?
        causes[v->code-R_REPLY]:v->code?"CHECK RAW":v->state==R_ZERO?"SETTLING":"WAIT DRIVER");
    snprintf(rows[3],22,"F:%02X EN:%u CLR:%u",(unsigned)(v->flags&255U),
             (unsigned)(v->flags&1U),(unsigned)v->clear);
    snprintf(rows[4],22,"P:%lums V:%lums",(unsigned long)(v->pos_age>9999?9999:v->pos_age),
             (unsigned long)(v->vel_age>9999?9999:v->vel_age));
    snprintf(rows[5],22,"POSx10:%d",v->pos10);
    snprintf(rows[6],22,"RPMx10:%d D:%d",v->rpm10,v->err10);
    snprintf(rows[7],22,"N:%u %lums ENCMD:%u",(unsigned)v->samples,(unsigned long)v->ms,(unsigned)v->en);
}
static void rack_abort(void) {
    if(!rack.active) return;
    if(rack.state==R_HOME) X_V2_Origin_Interrupt(6U);
    vTaskSuspendAll();
    X_V2_Stop_Now(6U,false);
    (void)xTaskResumeAll();
    rack.active=0;rack_fd_wait=0;rack.pending=0;
    raw_stage="STOP";
}
static void rack_begin(uint32_t now) {
    rack.yaw=COMP_WORK_DEG;
    rack.since=rack.after=rack.last=now;
    rack.started=0;
    rack.active=1; rack.state=R_MODE;
    rack.cleared=rack.enabled=rack.busy=rack.running=rack.turning=0;
    rack.errors=feedback[1].errors;
    rack.samples=0;rack.anchor=0;
    taskENTER_CRITICAL();
    rack_stall.pending=0;rack_stall.span=0;
    rack_cfg=rack_home=rack_flags=rack_last_flags=rack_ack=0;
    taskEXIT_CRITICAL();
    raw_stage="ID6 HOME";
    X_V2_En_Control(6U,true,false);
}
static void rack_query(uint32_t now) {
    if(now-rack.last_query<10U) return;
    rack.last_query=now;
    if(rack.state==R_HOME) X_V2_Read_Sys_Params(6U,S_OFLAG);
    else if(rack.state==R_CHECK) X_V2_Read_Sys_Params(6U,S_FLAG);
    else if(rack.state>=R_ZERO) {
        /* Read both motion channels within 30 ms; supervise protection too. */
        /* At stations request 3A every fifth slot (~50 ms), with no extra CAN writes. */
        rack.query=(rack.query+1U)%(rack_station_park()?5U:7U);
        X_V2_Read_Sys_Params(6U,!rack.query?S_FLAG:(rack.query&1U)?S_CPOS:S_VEL);
    }
}
static int rack_bad(uint32_t now) {
    axis_feedback_t a;
    int fault;
    if(rack.state==R_MOVE && (rack_fd_reply&0x200U)) return R_REJECTED;
    if(feedback[1].errors!=rack.errors) return R_REPLY;
    if(rack.state<R_MOVE) return 0;
    fault=rack_drive(rack_flags);
    if(fault) return fault;
    if(!fresh_axis(&a,1,&now)) return rack_loss(&a,now);
    if(a.epoch!=rack.epoch) return R_GAP;
    if(!rack_flags || (int32_t)(now-rack_status_at)>=(int32_t)R_STATUS_MS) return R_STATUS_LOST;
    raw_reach10=(int)roundf((rack.zero-a.pos)*10.f);
    return 0;
}
/* No drive reset or enable command during a match. Only release the local
 * warning after clean status samples span 100 ms and motion has settled. */
static int stall_recovery(int code,uint32_t now) {
    axis_feedback_t a;
    if(code!=R_STALL || !rack_station_park() || rack_stall.span<R_PARK_STALL_MS ||
       (rack_flags&13U)!=5U) return code;
    if(!fresh_axis(&a,1,&now)) return rack_loss(&a,now);
    if(a.epoch!=rack.epoch) return R_GAP;
    if((int32_t)(now-rack_status_at)>=R_STATUS_MS) return R_STATUS_LOST;
    if(!arm_retry(R_STALL,now,2000U)) return R_STALL;
    taskENTER_CRITICAL();
    if((rack_flags&13U)!=5U) code=rack_drive(rack_flags);
    else {
        code=0;
        if((rack_last_flags&13U)!=1U || fabsf(a.rpm)>2.f ||
           (int32_t)(rack_status_at-recovery.arm.since)<=0) recovery.good=0;
        else if(!recovery.good) recovery.good=rack_status_at;
        else if(rack_status_at-recovery.good>=100U &&
                (int32_t)(a.pos_tick-recovery.good)>0 && (int32_t)(a.vel_tick-recovery.good)>0) {
            rack_flags=rack_last_flags;rack_stall.span=0;
            retry_done(&recovery.arm,now);
        }
    }
    taskEXIT_CRITICAL();
    return code;
}
/* Every FD position command has two CAN fragments. Do not replay a
 * command on missing driver ACK: the drive may already be moving. */
static uint8_t rack_position(float goal) {
    uint32_t before=g_id6_tx.ok;
    rack.goal=goal;rack.state=R_MOVE;rack.moved=0;
    raw_stage=ast==A_RESTORE_RAW?"RESTORE":"OBSERVE";
    vTaskSuspendAll();
    taskENTER_CRITICAL();
    rack.origin=feedback[1].pos;rack.since=HAL_GetTick();
    rack_fd_reply=0;rack_fd_wait=1;
    taskEXIT_CRITICAL();
    X_V2_Traj_Pos_Control(6U,rack.goal<=0.f?0U:1U,RACK_ACC,RACK_ACC,
                         30.f,fabsf(rack.goal),1U,false);
    rack.tx=(uint8_t)(g_id6_tx.ok-before);
    if(rack.tx!=2U) {
        rack_fd_wait=0;
        rack_snapshot(R_TX_FAIL);
        arm_fault=R_TX_FAIL;
    }
    (void)xTaskResumeAll();
    if(rack.tx!=2U) {arm_stop();ast=A_IDLE;return 0;}
    return 1;
}
static void rack_hold_x(const moto_info_t *gm) {
    rack.yaw=gm->rotor_angle*(360.f/8192.f);
    gimbal_track_angle(rack.yaw);
    rack.turning=0;
}
static void rack_stop_track(uint32_t now,const moto_info_t *gm) {
    if(rack.running) X_V2_Stop_Now(6U,false);
    if(rack.running || rack.turning) rack.after=now;
    if(rack.turning) rack_hold_x(gm);
    rack.running=0;
}
/* Task06 consumes capture times, never the count of scheduler polls.
 * Only a fresh, unambiguous block can confirm a new dwell. */
#define RAW_STABLE_MS 100U
#define RAW_DRIFT_PX 10
#define RAW_ALIGN_PX 10
#define RAW_EMPTY_MS 150U
static struct {
    uint8_t color,following,armed,have_frame;
    uint16_t seq;
    uint32_t first,last;
    uint32_t empty_at,empty_capture;
    uint8_t in_gap;
    int16_t min_x,max_x,min_y,max_y;
} dwell;

static uint8_t restore_raw(void) {
    return aq.action==STOW && aq.phase==P_RAW && aq.item<2U &&
           rack.calibrated && rack.batch==aq.batch;
}
static void rack_watch(uint32_t now) {
    memset(&dwell,0,sizeof(dwell));
    rack.state=R_TRACK;rack.last=rack.after=now;rack.started=0;
    /* Only item zero can still be looking at the calibration block. */
    raw_stage=!rack.calibrated?"WAIT BLOCK":aq.item==0U?"WAIT CHANGE":"WAIT TARGET";
}
/* One fresh non-target proves a change for this pick. It can never
 * contribute time or coordinates to the target stability window. */
static void raw_changed(void) {
    dwell.armed=1;dwell.color=0;
    raw_stage="WAIT TARGET";
}
static uint8_t stable_cap(const raw_aim_t *v) {
    /* The stability duration and maximum spacing of valid samples are independent. */
    if(!dwell.color || dwell.color!=v->color ||
       v->dx-dwell.min_x>RAW_DRIFT_PX || dwell.max_x-v->dx>RAW_DRIFT_PX ||
       v->dy-dwell.min_y>RAW_DRIFT_PX || dwell.max_y-v->dy>RAW_DRIFT_PX) {
        dwell.color=v->color;dwell.first=v->capture;
        dwell.min_x=dwell.max_x=v->dx;
        dwell.min_y=dwell.max_y=v->dy;
    } else {
        if(v->dx<dwell.min_x) dwell.min_x=v->dx;
        if(v->dx>dwell.max_x) dwell.max_x=v->dx;
        if(v->dy<dwell.min_y) dwell.min_y=v->dy;
        if(v->dy>dwell.max_y) dwell.max_y=v->dy;
    }
    return v->capture-dwell.first>=RAW_STABLE_MS;
}
static uint8_t raw_retry(uint32_t code,uint32_t now,const moto_info_t *gm) {
    uint32_t before=g_chassis_can_tx_drop_count;
    rack_stop_track(now,gm);
    if(before!=g_chassis_can_tx_drop_count || !dwell.following || !arm_retry(code,now,30000U)) return 0;
    recovery.skip_color=dwell.following;
    rack_watch(now);raw_stage="WAIT NEXT";
    return 1;
}
static int rack_step(uint32_t now,const moto_info_t *gm) {
    uint16_t flags;
    axis_feedback_t a;
    raw_aim_t v;
    float dt,rate,actual;
    if(rack.state!=R_TRACK && rack.state!=R_MOVE && now-rack.since>=RACK_TIMEOUT) return -0x81031;
    switch(rack.state) {
    case R_MODE:
        X_V2_Modify_Ctrl_Mode(6U,false,true);
        rack.state=R_CURRENT;return 0;
    case R_CURRENT:
        X_V2_Modify_FOC_mA(6U,false,6000U);
        rack.state=R_CONFIG;return 0;
    case R_CONFIG:
        X_V2_Origin_Modify_Params(6U,false,2U,0U,30U,7200U,5U,800U,100U,false);
        rack.state=R_START;rack.since=now;return 0;
    case R_START:
        if(!rack_cfg && now-rack.since<500U) return 0;
        if(rack_cfg!=0x102U) return -0x81030;
        rack_home=rack_ack=0;
        X_V2_Origin_Trigger_Return(6U,2U,false);
        rack.since=rack.rx=now;rack.state=R_HOME;return 0;
    case R_HOME:
        taskENTER_CRITICAL();flags=rack_home;rack_home=0;taskEXIT_CRITICAL();
        if((flags&8U) || rack_ack==0x1E2U) return -0x81032;
        if(flags) rack.rx=now;
        if(flags&0x204U) rack.busy=1;
        if(now-rack.rx>=500U || (!rack.busy && now-rack.since>=600U)) return -0x81033;
        if(rack.busy && (flags&7U)==3U) {
            rack_flags=0;rack.state=R_CHECK;rack.since=now;
        }
        return 0;
    case R_CHECK:
    case R_ZERO: {
        uint32_t stamp;
        /* Consume each status once. Only the post-home window permits one
         * clear and one enable. Neither command counts as confirmation. */
        taskENTER_CRITICAL();flags=rack_flags;
        if(rack.state==R_CHECK || (flags && rack_drive(flags))) rack_flags=0;
        taskEXIT_CRITICAL();
        if(flags && rack_drive(flags)) {
            rack.samples=0;rack.state=R_CHECK;
            if(flags&12U) {
                if(!rack.cleared) {
                    rack.cleared=1;rack.since=now;
                    X_V2_Reset_Clog_Pro(6U);
                }
            } else if(!rack.enabled) {
                rack.enabled=1;rack.since=now;
                X_V2_En_Control(6U,true,false);
            }
            return now-rack.since>=500U?-rack_drive(flags):0;
        }
        if(rack.state==R_CHECK) {
            if(!flags) return now-rack.since>=500U?-R_STATUS_LOST:0;
            rack.state=R_ZERO;rack.since=now;
            rack.pos_at=rack.vel_at=now;rack.samples=0;
            return 0;
        }
        if(now-rack.since>=1000U) return -R_UNSTABLE;
        if(!fresh_axis(&a,1,&now)) {
            rack.samples=0;
            return now-rack.since>=100U?-rack_loss(&a,now):0;
        }
        if(fabsf(a.rpm)>2.f) {rack.samples=0;return 0;}
        if((int32_t)(a.pos_tick-rack.pos_at)<=0 || (int32_t)(a.vel_tick-rack.vel_at)<=0) return 0;
        rack.pos_at=a.pos_tick;rack.vel_at=a.vel_tick;
        stamp=(int32_t)(a.pos_tick-a.vel_tick)<0?a.pos_tick:a.vel_tick;
        if(!rack.samples || a.epoch!=rack.stable_epoch || fabsf(a.pos-rack.anchor)>R_ZERO_SPAN) {
            rack.samples=1;rack.anchor=a.pos;rack.stable_epoch=a.epoch;
            rack.stable_at=(int32_t)(a.pos_tick-a.vel_tick)>0?a.pos_tick:a.vel_tick;
            return 0;
        }
        rack.samples++;
        if(rack.samples<3U || (int32_t)(stamp-rack.stable_at)<(int32_t)R_ZERO_MS) return 0;
        /* Require a clean status read during settling, after CHECK. */
        if(!flags || (int32_t)(now-rack_status_at)>=(int32_t)R_STATUS_MS)
            return now-rack.since>=R_STATUS_MS?-R_STATUS_LOST:0;
        rack.zero=a.pos;rack.epoch=a.epoch;
        /* Initialisation only establishes zero. Stay retracted through QR. */
        rack.goal=a.pos;rack.state=R_PARK;raw_stage="ZERO";return 1;
    }
    case R_MOVE: {
        uint8_t updated;
        uint16_t reply=rack_fd_reply;
        if(reply&0x200U) return -R_REJECTED;
        if(!fresh_axis(&a,1,&now)) return -rack_loss(&a,now);
        updated=(uint8_t)((int32_t)(a.pos_tick-rack.since)>0 && (int32_t)(a.vel_tick-rack.since)>0);
        if(updated && fabsf(a.pos-rack.origin)>=0.5f) rack.moved=1;
        if(!reply) return now-rack.since>=R_ACK_MS?-R_NO_ACK:0;
        if(updated && fabsf(a.pos-rack.goal)<=1.f && fabsf(a.rpm)<=2.f) {
            rack_fd_wait=0;rack.state=R_PARK;raw_stage="PARK";return 1;
        }
        if(!rack.moved && fabsf(rack.goal-rack.origin)>1.f && now-rack.since>=R_START_MS)
            return -R_NO_START;
        return now-rack.since>=RACK_TIMEOUT?-R_NOT_REACHED:0;
    }
    case R_TRACK: break;
    default:return -0x81037;
    }
    taskENTER_CRITICAL();v=raw_aim;taskEXIT_CRITICAL();
    dt=fminf(.04f,(now-rack.last)*.001f);rack.last=now;
    /* A zero-count localization from the active task is distinct from a
     * stale link, a tie or a lost OPS hold. Never drive or pick on a gap. */
    uint8_t current=(v.request==aq.id && now-v.capture<=350U &&
                     (!dwell.have_frame || (int32_t)(v.capture-dwell.last)>=0));
    if(recovery.skip_color) {
        if(now-recovery.arm.since>=30000U) return -(int)recovery.arm.code;
        if(!current || !v.valid || v.empty || v.color==recovery.skip_color ||
           (int32_t)(v.capture-rack.after)<=0) return 0;
        recovery.skip_color=0;retry_done(&recovery.arm,now);
    }
    if(rack.calibrated && current && v.empty && dwell.color &&
       (int32_t)(v.capture-dwell.last)>0 && !dwell.in_gap) {
        dwell.in_gap=1;dwell.empty_at=now;dwell.empty_capture=v.capture;
    }
    if(dwell.in_gap) {
        if(!current || now-dwell.empty_at>RAW_EMPTY_MS ||
           v.capture-dwell.empty_capture>RAW_EMPTY_MS) {
            dwell.color=0;
        } else if(v.empty) {
            raw_stage="EMPTY HOLD";return 0;
        } else if(v.valid && (int32_t)(v.capture-dwell.empty_capture)<=0) {
            return 0;
        }
        dwell.in_gap=0;
    }
    if(!current || !v.valid || v.empty) {
        rack_stop_track(now,gm);
        dwell.color=dwell.following=0;rack.started=0;raw_stage="WAIT BLOCK";return 0;
    }
    if(!fresh_axis(&a,1,&now)) return -rack_loss(&a,now);
    /* Do not re-use a pre-stop image or restart acquisition while waiting
     * for the first image after BOTH axes have stopped. */
    if((int32_t)(v.capture-rack.after)<=0) return 0;
    uint8_t fresh=!dwell.have_frame || (v.seq!=dwell.seq && (int32_t)(v.capture-dwell.last)>0);
    if(rack.calibrated) {
        /* No more image-driven motor commands until the next batch. */
        if(!fresh) return 0;
        dwell.seq=v.seq;dwell.last=v.capture;dwell.have_frame=1;
        if(v.color!=aq.color) {raw_changed();return 0;}
        if(aq.item==0U && !dwell.armed) {raw_stage="WAIT CHANGE";return 0;}
        if(fabsf(a.rpm)>2.f) {
            dwell.color=0;raw_stage="WAIT POSE";return 0;
        }
        if(!stable_cap(&v)) {raw_stage="STABLE 100";return 0;}
        rack.state=R_LOCK;raw_stage="PICK";return 1;
    }
    if(dwell.following && v.color!=dwell.following) {
        rack_stop_track(now,gm);dwell.following=dwell.color=0;rack.started=0;
        raw_stage="CAL RETRY";return 0;
    }
    if(!dwell.following) {
        if(!fresh) return 0;
        dwell.following=v.color;rack.started=now;
    }
    if(now-rack.started>=RACK_TIMEOUT) return -0x81025;
    if(fresh) {
        dwell.last=v.capture;dwell.seq=v.seq;dwell.have_frame=1;
    }
    /* Pixel centring is only for the initial calibration of this batch. */
    if(abs(v.dx)>RAW_ALIGN_PX || abs(v.dy)>RAW_ALIGN_PX) {
        /* One sample drives both axes. Hold each independently inside its
         * deadband. The 10 ms control loop can reuse a still-current frame. */
        if(abs(v.dx)>RAW_ALIGN_PX) {
            const float lead=48.f*360.f/8192.f;
            actual=gm->rotor_angle*(360.f/8192.f);
            rate=fmaxf(-30.f,fminf(30.f,-10.f*360.f/8192.f*v.dx));
            rack.yaw=fmaxf(actual-lead,fminf(actual+lead,rack.yaw+rate*dt));
            if(rack.yaw<=0.f || rack.yaw>=360.f) return -0x81038;
            gimbal_track_angle(rack.yaw);rack.turning=1;
        } else if(rack.turning) rack_hold_x(gm);
        if(abs(v.dy)>RAW_ALIGN_PX) {
            float rpm=fminf(RACK_MAX_RPM,fabsf((float)v.dy));
            float brake=fmaxf(rpm,fabsf(a.rpm));
            if(!rack.running) rack.drive_since=now;
            if(now-rack.drive_since>=RACK_TIMEOUT) return -0x81031;
            /* Keep the inward guard active even while X is moving. */
            if(v.dy<0 && rack.zero-a.pos<=brake*.6f+3.f*brake*brake/RACK_ACC) return -0x81039;
            if(!rack.running || now-rack.write_at>=RACK_UPDATE_MS) {
                X_V2_Vel_LC_Control(6U,v.dy>0?0U:1U,RACK_ACC,rpm,false,6000U);
                rack.write_at=now;rack.running=1;
            }
        } else if(rack.running) {
            X_V2_Stop_Now(6U,false);rack.running=0;
        }
        raw_stage=rack.turning?(rack.running?"GM X + ID6 Y":"GM X"):"ID6 Y";
        return 0;
    }
    raw_stage="CAL CHECK";
    if(rack.turning || rack.running) {rack_stop_track(now,gm);return 0;}
    if(!fresh || !gimbal_is_target_reached(gm->rotor_angle,gm->rotor_speed) ||
       (int32_t)(a.vel_tick-rack.after)<=0 || (int32_t)(a.pos_tick-rack.after)<=0 ||
       fabsf(a.rpm)>2.f) return 0;
    rack.yaw=gm->rotor_angle*(360.f/8192.f);
    gimbal_track_angle(rack.yaw);
    rack.locked=a.pos;rack.calibrated=1;
    /* Calibration itself may supply the one non-target observation. */
    if(v.color!=aq.color) raw_changed();
    else raw_stage="WAIT CHANGE";
    return 0;
}
