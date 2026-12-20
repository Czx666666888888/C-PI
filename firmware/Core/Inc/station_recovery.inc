/* Task04 only. Keep the original request, ledger and OPS frame.
 * Faults while recovering are terminal. Do not turn link failures into retries. */

/* A fresh attempt must have time to observe the target after the return. */
static inline void restart_station_watch(const mission_request_t *q,uint32_t now) {
    if(stack_watch.active && q->action==ALIGN_SLOT) {
        stack_watch.start=now;stack_watch.elapsed=0;stack_watch.leg=0;
        stack_watch.valid=stack_watch.gap=stack_watch.memory=0;stack_watch.step="REACQUIRE";
    }
}
static uint8_t retry_station(mission_error_t error,uint32_t code,uint32_t now) {
    mission_request_t q=g_mission.request;
    float x,y;
    uint32_t old;
    uint8_t offset=code==0x74008U && error==ME_NAV && q.kind==MC_ARM &&
        station_xy(&q) && c_guard.tracking && !work_hold && window_fault.reason &&
        !strcmp(window_fault.reason,"XY OFFSET");
    if(!g_mission.awaiting || recovery.nav.code || recovery.arm.code || !g_ops_pose.valid ||
       !pi_link_heartbeat_online() || !q.id) return 0;
    if(code==0x74005U && error==ME_CONFIG && q.kind==MC_NAV) {
        /* Only a previously validated exit or hub. Never repair a bad route. */
        if(!q.cross_zone && q.item==2U && (q.phase==P_C_PLACE || q.phase==P_T_PLACE)) {
            competition_point_t h=cfg()->points[q.phase==P_C_PLACE?CP_W:CP_N];
            q.x=h.x;q.y=h.y;
        } else {
            if(!c_guard.hold_id || !((!q.cross_zone && (station_goal(&q) ||
               (q.phase==P_T_PLACE && q.slot==CP_N))) ||
               (q.cross_zone && ((q.phase==P_T_PLACE && q.slot==CP_WN) ||
                                  (q.phase==P_RAW && q.batch==1U && g_mission.pc &&
                                   g_mission.program[g_mission.pc-1U].action==ARM_STOW &&
                                   c_guard.phase==P_T_PLACE && c_guard.item==0U))))) return 0;
            q.x=c_guard.hold_x;q.y=c_guard.hold_y;
        }
        if(!route_axis(&g_mission.request,q.x,q.y)) return 0;
    } else if(!offset && code==0x74008U && error==ME_NAV && q.kind==MC_ARM) {
        if(!work_hold || work_hold!=c_guard.hold_id || !window_fault.reason ||
           (strcmp(window_fault.reason,"HOLD DRIFT") && strcmp(window_fault.reason,"YAW"))) return 0;
        q.x=c_guard.hold_x;q.y=c_guard.hold_y;
    } else if((code==0x75003U && error==ME_TARGET) ||
              (code>=VIEW_X && code<=VIEW_YAW && error==ME_NAV)) {
        if(q.kind!=MC_OBSERVE && !(q.kind==MC_ARM && q.action==ARM_VIEW)) return 0;
    } else if(offset || (code==0x73009U && error==ME_TARGET) ||
              ((code==0x81023U || code==0x81025U) && error==ME_ARM)) {
        if(q.kind!=MC_ARM || !station_xy(&q) || !need_align ||
           (align_finished && !(offset && align_finished==2U))) return 0;
        if(q.action==ALIGN_SLOT) {
            /* ALIGN_SLOT carries no XY of its own. Use the matching observation. */
            if(!g_mission.pc) return 0;
            q=g_mission.program[g_mission.pc-1U];
            if(q.kind!=MC_OBSERVE || q.action!=OBS_SLOT || q.phase!=g_mission.phase || q.item!=g_mission.item ||
               q.batch!=g_mission.batch || q.slot!=g_mission.request.slot || !recall_stop(&q)) return 0;
        }
    } else return 0;
    field_pose(&x,&y);
    if(!isfinite(x) || !isfinite(y) || !isfinite(q.x) || !isfinite(q.y) ||
       !isfinite(q.yaw_deg) || !isfinite(field_heading()) ||
       (!offset && hypotf(x-q.x,y-q.y)>(code==0x74005U || code==0x74008U?.10f:.25f)) ||
       fabsf(remainderf(field_heading()-q.yaw_deg,360.f))>10.f) return 0;
    recovery.x=q.x;recovery.y=q.y;recovery.yaw=q.yaw_deg;
    recovery.error=error;recovery.safe=recovery.moving=0;
    /* Displacement triggers a return even beyond the ordinary 100/250 mm
     * recovery gates. Do not consume fault retries or extend the arm deadline. */
    if(offset) {
        c_guard.returning=1;c_guard.returns++;c_guard.offset=hypotf(x-q.x,y-q.y);
        if(recovery.nav.request!=g_mission.request.id)
            recovery.nav.attempts=0;
        recovery.nav.request=g_mission.request.id;
        recovery.nav.since=now;recovery.nav.last=code;recovery.nav.code=code;
    } else if(!retry_start(&recovery.nav,code,now)) return 0;
    c_guard.xy_resume=0;
    recovery.align_request=0;
    old=g_ops_goal.request_id;
    if(xy_started) visual_xy_runtime_cancel();
    recovery.goal=(g_ops_goal.request_id!=old || (old && g_ops_goal.command==2U &&
        g_ops_nav.ack_id!=old))?g_ops_goal.request_id:ops_nav_stop();
    recovery.at=now;
    return recovery.goal!=0;
}
static uint8_t recovery_service(uint32_t now) {
    uint32_t code=recovery.nav.code;
    mission_request_t q=g_mission.request;
    float x,y;
    if(recovery.arm.code) return 1;
    if(!code) {fault(ME_ARM,recovery.align_request,now);return 1;}
    if(g_ops_goal.request_id!=recovery.goal || now-recovery.nav.since>=8000U ||
       (g_ops_nav.ack_id!=recovery.goal && now-recovery.at>=500U)) {
        fault(recovery.error,code,now);return 1;
    }
    if(g_ops_nav.ack_id!=recovery.goal) return 1;
    field_pose(&x,&y);
    if(!isfinite(x) || !isfinite(y) || !isfinite(field_heading()) ||
       (!c_guard.returning && hypotf(x-recovery.x,y-recovery.y)>(code==0x74005U || code==0x74008U?.10f:.25f)) ||
       fabsf(remainderf(field_heading()-recovery.yaw,360.f))>10.f) {
        fault(recovery.error,code,now);return 1;
    }
    if(c_guard.returning) c_guard.offset=hypotf(x-recovery.x,y-recovery.y);
    if(!recovery.moving) {
        if(g_ops_nav.state!=OPS_NAV_STOPPED) {fault(ME_NAV,0x75007,now);return 1;}
        if(!recovery.safe || now-recovery.at<100U) return 1;
        memset(&view_ops,0,sizeof(view_ops));memset(&c_search,0,sizeof(c_search));
        xy_stop=work_hold=xy_started=c_guard.tracking=0;
        q.x=recovery.x;q.y=recovery.y;
        recovery.goal=station_hold(&q);recovery.at=now;
        if(!recovery.goal) {fault(ME_REQUEST,0x73005,now);return 1;}
        recovery.moving=1;return 1;
    }
    if(!recovery.safe) {fault(recovery.error,code,now);return 1;}
    if(g_ops_nav.state==OPS_NAV_RUNNING) return 1;
    if(g_ops_nav.state!=OPS_NAV_HOLDING) {fault(ME_NAV,0x73006,now);return 1;}
    if(hypotf(x-recovery.x,y-recovery.y)>.005f ||
       fabsf(remainderf(field_heading()-recovery.yaw,360.f))>2.f) return 1;
    if(code==0x74005U) {
        if(!route_axis(&q,x,y)) {fault(ME_CONFIG,code,now);return 1;}
        recovery.reissue=1;
    } else if(code==0x74008U && !c_guard.returning) {
        c_guard.hold_id=work_hold=recovery.goal;hold_at=now;
    } else {
        view_ops.id=recovery.goal;view_ops.at=now;
        sample.mask=selector_set=0;xy_wait_at=now;
        if(q.kind==MC_OBSERVE) reset_selector(&q);
        else if(q.action==ARM_VIEW) recovery.reissue=arm_received_id!=q.id;
        else {
            if(c_guard.returning) {restart_station_watch(&q,now);c_guard.xy_resume=1;}
            c_guard.origin_valid=0;c_guard.hold_id=0;align_finished=2;
        }
    }
    if(!c_guard.returning) g_mission.submitted=request_watch_at=now;
    c_guard.returning=0;
    recovery.moving=0;retry_done(&recovery.nav,now);
    return 0;
}
