/* Included by competition_port.c. Task06 owns the rack and gimbal.
 * Task2: collision home, latch CPOS, FD absolute moves, C6 visual velocity.
 * All angles are degrees. Outwards is direction 0 and decreasing CPOS. */
enum { R_MODE=1,R_CURRENT,R_CONFIG,R_START,R_HOME,R_CHECK,R_ZERO,R_MOVE,R_TRACK,R_LOCK,R_PARK };
#define RACK_OBSERVE_DEG 116.5f  /* 11 teeth, 34-tooth pinion */
#define RACK_ACC 300U
#define RACK_TIMEOUT 8000U
static struct {
    uint8_t active,state,busy,cleared,enabled,running,turning,query;
    float zero,goal,yaw,locked;
    uint32_t since,rx,after,last,errors,epoch,started,write_at,last_query;
    uint32_t drive_since;
    uint8_t batch,calibrated;
} rack;

static void rack_abort(void) {
    if(!rack.active) return;
    if(rack.state==R_HOME) X_V2_Origin_Interrupt(6U);
    X_V2_Stop_Now(6U,false);
    rack.active=0;
    raw_stage="STOP";
}
static void rack_begin(uint32_t now) {
    rack.yaw=COMP_WORK_DEG;
    rack.since=rack.after=rack.last=now;
    rack.started=0;
    rack.active=1; rack.state=R_MODE;
    rack.cleared=rack.enabled=rack.busy=rack.running=rack.turning=0;
    rack.errors=feedback[1].errors;
    rack_cfg=rack_home=rack_flags=rack_ack=0;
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
        rack.query=(rack.query+1U)%7U;
        X_V2_Read_Sys_Params(6U,!rack.query?S_FLAG:(rack.query&1U)?S_CPOS:S_VEL);
    }
}
static uint8_t rack_bad(uint32_t now) {
    axis_feedback_t a;
    if(feedback[1].errors!=rack.errors) return 1;
    if(rack.state<R_MOVE) return 0;
    if(!fresh_axis(&a,1,&now) || a.epoch!=rack.epoch || (rack_flags&12U) ||
       (rack_flags && !(rack_flags&1U))) return 1;
    raw_reach10=(int)roundf((rack.zero-a.pos)*10.f);
    if(rack.state==R_LOCK && fabsf(a.pos-rack.locked)>3.f) return 1;
    if(rack.state==R_PARK && fabsf(a.pos-rack.goal)>3.f) return 1;
    return 0;
}
static void rack_position(float goal,uint32_t now) {
    rack.goal=goal;
    rack.since=now;rack.state=R_MOVE;
    raw_stage=ast==A_RESTORE_RAW?"RESTORE":"OBSERVE";
    X_V2_Traj_Pos_Control(6U,rack.goal<=0.f?0U:1U,RACK_ACC,RACK_ACC,
                         30.f,fabsf(rack.goal),1U,false);
}
static void rack_stop_track(uint32_t now,const moto_info_t *gm) {
    if(rack.running) X_V2_Stop_Now(6U,false);
    if(rack.turning) {
        rack.yaw=gm->rotor_angle*(360.f/8192.f);
        gimbal_track_angle(rack.yaw);
    }
    if(rack.running || rack.turning) rack.after=now;
    rack.turning=rack.running=0;
}
/* Task06 consumes capture times, never the count of scheduler polls.
 * Empty/ambiguous frames interrupt stability and cannot prove a new dwell. */
#define RAW_STABLE_MS 100U
#define RAW_DRIFT_PX 5
#define RAW_FRAME_GAP_MS 300U
#define RAW_CHANGE_MS 1500U
static struct {
    uint8_t color,following,armed,have_frame;
    uint16_t seq;
    uint32_t first,last,other;
    int16_t dx,dy;
} dwell;

static uint8_t restore_raw(void) {
    return aq.action==STOW && aq.phase==P_RAW && aq.item<2U &&
           rack.calibrated && rack.batch==aq.batch;
}
static void rack_watch(uint32_t now) {
    memset(&dwell,0,sizeof(dwell));
    rack.state=R_TRACK;rack.last=rack.after=now;rack.started=0;
    raw_stage=rack.calibrated?"WAIT CHANGE":"CAL STABLE";
}
static uint8_t stable_cap(const raw_aim_t *v) {
    if(!dwell.color || dwell.color!=v->color || v->capture-dwell.last>RAW_FRAME_GAP_MS ||
       abs(v->dx-dwell.dx)>RAW_DRIFT_PX || abs(v->dy-dwell.dy)>RAW_DRIFT_PX) {
        dwell.color=v->color;dwell.first=v->capture;
        dwell.dx=v->dx;dwell.dy=v->dy;
    }
    dwell.seq=v->seq;dwell.last=v->capture;dwell.have_frame=1;
    return v->capture-dwell.first>=RAW_STABLE_MS;
}
static int rack_step(uint32_t now,const moto_info_t *gm) {
    uint16_t flags;
    axis_feedback_t a;
    raw_aim_t v;
    float dt,rate,actual;
    if(rack.state!=R_TRACK && now-rack.since>=RACK_TIMEOUT) return -0x81031;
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
        taskENTER_CRITICAL();flags=rack_flags;rack_flags=0;taskEXIT_CRITICAL();
        if(!flags) return now-rack.since>=500U?-0x81033:0;
        if(flags&8U) {
            if(rack.cleared) return -0x81034;
            rack.cleared=1;X_V2_Reset_Clog_Pro(6U);return 0;
        }
        if(!(flags&1U)) {
            if(rack.enabled) return -0x81034;
            rack.enabled=1;X_V2_En_Control(6U,true,false);return 0;
        }
        rack.state=R_ZERO;rack.since=now;return 0;
    case R_ZERO:
        if(now-rack.since>500U) return -0x81033;
        if(!fresh_axis(&a,1,&now) || (int32_t)(a.pos_tick-rack.since)<=0 ||
           (int32_t)(a.vel_tick-rack.since)<=0 || fabsf(a.rpm)>2.f) return 0;
        rack.zero=a.pos;rack.epoch=a.epoch;
        /* Initialisation only establishes zero. Stay retracted through QR. */
        rack.goal=a.pos;rack.state=R_PARK;raw_stage="ZERO";return 1;
    case R_MOVE:
        if(!fresh_axis(&a,1,&now)) return -0x81036;
        if((int32_t)(a.pos_tick-rack.since)<=0 || (int32_t)(a.vel_tick-rack.since)<=0 ||
           fabsf(a.pos-rack.goal)>1.f || fabsf(a.rpm)>2.f) return 0;
        rack.state=R_PARK;raw_stage="PARK";return 1;
    case R_TRACK: break;
    default:return -0x81037;
    }
    taskENTER_CRITICAL();v=raw_aim;taskEXIT_CRITICAL();
    dt=fminf(.04f,(now-rack.last)*.001f);rack.last=now;
    if(dwell.armed && now-dwell.other>RAW_CHANGE_MS) dwell.armed=0;
    if(!v.valid || v.request!=aq.id || now-v.capture>350U || (int32_t)(v.capture-rack.after)<=0 ||
       (dwell.have_frame && (int32_t)(v.capture-dwell.last)<0)) {
        rack_stop_track(now,gm);
        dwell.color=dwell.following=0;rack.started=0;raw_stage="WAIT BLOCK";return 0;
    }
    if(!fresh_axis(&a,1,&now)) return -0x81036;
    uint8_t fresh=!dwell.have_frame || (v.seq!=dwell.seq && (int32_t)(v.capture-dwell.last)>0);
    uint8_t centered=abs(v.dx)<=4 && abs(v.dy)<=6;
    if(rack.calibrated) {
        /* No more image-driven motor commands until the next batch. */
        if(!fresh) return 0;
        if(!centered || !gimbal_is_target_reached(gm->rotor_angle,gm->rotor_speed) ||
           fabsf(a.pos-rack.locked)>1.f || fabsf(a.rpm)>2.f) {
            dwell.color=0;raw_stage="WAIT CENTER";return 0;
        }
        if(!stable_cap(&v)) {raw_stage="STABLE 100";return 0;}
        if(v.color!=aq.color) {
            dwell.armed=1;dwell.other=v.capture;raw_stage="WAIT TARGET";return 0;
        }
        if(!dwell.armed) {raw_stage="WAIT CHANGE";return 0;}
        dwell.armed=0;rack.state=R_LOCK;raw_stage="PICK";return 1;
    }
    if(dwell.following && (v.color!=dwell.following || v.capture-dwell.last>RAW_FRAME_GAP_MS)) {
        rack_stop_track(now,gm);dwell.following=dwell.color=0;rack.started=0;
        raw_stage="CAL RETRY";return 0;
    }
    if(!dwell.following) {
        if(!fresh || !stable_cap(&v)) {raw_stage="CAL STABLE";return 0;}
        dwell.following=v.color;rack.started=now;
    } else if(fresh && !centered) {
        dwell.last=v.capture;dwell.seq=v.seq;dwell.color=0;
    }
    if(now-rack.started>=RACK_TIMEOUT) return -0x81025;
    if(abs(v.dx)>4) {
        if(rack.running) {rack_stop_track(now,gm);return 0;}
        actual=gm->rotor_angle*(360.f/8192.f);
        rate=fmaxf(-30.f,fminf(30.f,-10.f*360.f/8192.f*v.dx));
        const float lead=48.f*360.f/8192.f;
        rack.yaw=fmaxf(actual-lead,fminf(actual+lead,rack.yaw+rate*dt));
        if(rack.yaw<=0.f || rack.yaw>=360.f) return -0x81038;
        gimbal_track_angle(rack.yaw);rack.turning=1;raw_stage="GM X";return 0;
    }
    if(rack.turning) {rack_stop_track(now,gm);return 0;}
    if(!gimbal_is_target_reached(gm->rotor_angle,gm->rotor_speed)) {
        rack_stop_track(now,gm);return 0;
    }
    if(abs(v.dy)>6) {
        float rpm=fminf(24.f,fabsf((float)v.dy));
        if(!rack.running) rack.drive_since=now;
        if(now-rack.drive_since>=RACK_TIMEOUT) return -0x81031;
        /* Allow for 100 ms of feedback latency and braking at RACK_ACC. */
        if(v.dy<0 && rack.zero-a.pos<=rpm*.6f+3.f*rpm*rpm/RACK_ACC) return -0x81039;
        if(!rack.running || now-rack.write_at>=30U) {
            X_V2_Vel_LC_Control(6U,v.dy>0?0U:1U,RACK_ACC,rpm,false,6000U);
            rack.write_at=now;rack.running=1;
        }
        raw_stage="ID6 Y";return 0;
    }
    if(rack.running) {rack_stop_track(now,gm);return 0;}
    if((int32_t)(a.vel_tick-rack.after)<=0 || (int32_t)(a.pos_tick-rack.after)<=0 ||
       fabsf(a.rpm)>2.f) return 0;
    if(!fresh || !stable_cap(&v)) {raw_stage="CAL CHECK";return 0;}
    rack.yaw=gm->rotor_angle*(360.f/8192.f);
    gimbal_track_angle(rack.yaw);
    rack.locked=a.pos;rack.calibrated=1;
    /* A non-target already centred at calibration is valid evidence.
     * A target used for calibration is never picked during that dwell. */
    dwell.armed=(v.color!=aq.color);dwell.other=v.capture;
    raw_stage=dwell.armed?"WAIT TARGET":"WAIT CHANGE";
    return 0;
}
