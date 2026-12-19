/* Task04 owns the stack search and all STOP/HOLD handshakes. The origin is
 * always the recorded first layer, never a previous search endpoint. */
static inline void stack_begin(const mission_request_t *q,uint32_t now) {
    stack_watch_t t={0};
    t.active=1;t.start=now;t.slot=q->slot;t.item=q->item;t.color=q->color;
    t.x=q->x;t.y=q->y;t.step="WAIT BLOCK";
    taskENTER_CRITICAL();stack_watch=t;taskEXIT_CRITICAL();
}
static uint8_t stack_station(const mission_request_t *q) {
    return stack_watch.active && base_view(q) && q->slot==stack_watch.slot &&
        q->item==stack_watch.item && q->color==stack_watch.color &&
        (q->action==OBS_SLOT || q->action==ALIGN_SLOT);
}
static void stack_sample(const mission_request_t *q,uint32_t now) {
    static pi_localization_t loc;
    pi_target_t t;
    uint32_t best=UINT32_MAX;
    uint8_t i;
    stack_watch.elapsed=now-stack_watch.start;
    if(stack_watch.elapsed>STACK_WAIT_MS) stack_watch.elapsed=STACK_WAIT_MS;
    pi_link_get_localization(&loc);
    stack_watch.seen=0;
    if(loc.valid && now-loc.last_rx_tick+loc.age_ms<=CPI_PI_LOC_CONTROL_TIMEOUT_MS &&
       (int32_t)(loc.last_rx_tick-loc.age_ms-stack_watch.start)>0) {
        for(i=0;i<loc.block_count;i++) {
            uint32_t d=pi_grip_distance_sq(loc.blocks[i].dx,loc.blocks[i].dy);
            if(d<best) {best=d;stack_watch.seen=loc.blocks[i].color;}
        }
    }
    pi_link_get_alignment_target(&t,1U);
    stack_watch.valid=t.valid && t.task==PI_TASK_BLOCK && t.task_generation==expected_generation &&
        t.color==q->color && (int32_t)(t.last_rx_tick-t.age_ms-xy_wait_at)>0;
    if(stack_watch.valid) {stack_watch.seen=t.color;stack_watch.dx=t.dx;stack_watch.dy=t.dy;}
    stack_watch.gap=pi_link_block_paused();
}
static void stack_goal(const mission_request_t *q,float offset,uint32_t now) {
    mission_request_t goal=*q;
    goal.x=stack_watch.x+offset;goal.y=stack_watch.y;
    view_ops.id=station_hold(&goal);view_ops.at=now;
    if(!view_ops.id) fault(ME_REQUEST,0x73005U,now);
}
static void stack_search(const mission_request_t *q,uint32_t now) {
    static pi_localization_t loc;
    uint32_t elapsed=stack_watch.elapsed;
    uint8_t leg=elapsed>=1800U?3U:elapsed>=950U?2U:elapsed>=350U?1U:0U;
    if(stack_watch.gap || view_ops.stop) return;
    pi_link_get_localization(&loc);
    /* No exploratory motion without a fresh packet from this observation. */
    if(!loc.valid || now-loc.last_rx_tick+loc.age_ms>CPI_PI_LOC_CONTROL_TIMEOUT_MS ||
       (int32_t)(loc.last_rx_tick-loc.age_ms-stack_watch.start)<=0) {
        stack_watch.step="WAIT FRAME";
        if(stack_watch.leg && stack_watch.leg<3U) {
            if(!view_release(now)) return;
            stack_watch.leg=3;stack_goal(q,0.f,now);
        }
        return;
    }
    if(!leg || leg<=stack_watch.leg) return;
    if(!view_release(now)) return;
    stack_watch.leg=leg;
    stack_watch.step=leg==1U?"SEARCH +X":leg==2U?"SEARCH -X":"CENTER";
    stack_goal(q,leg==1U?.020f:leg==2U?-.020f:0.f,now);
}
static uint8_t stack_centered(const mission_request_t *q,uint32_t now) {
    float x,y;
    const placement_t *p;
    stack_watch.memory=1;stack_watch.step="RETURN OPS";
    if(q->slot>=3U || !q->color || q->color>6U) {fault(ME_INVENTORY,0x74010,now);return 0;}
    p=&placed_t[0][q->slot];
    if(!p->valid || p->color!=q->color || p->x!=stack_watch.x || p->y!=stack_watch.y ||
       g_mission.store_slot_by_color[q->color]!=q->slot+1U) {
        fault(ME_INVENTORY,0x74010,now);return 0;
    }
    if(view_ops.stop || !g_ops_pose.valid || !task_active(PI_TASK_BLOCK)) return 0;
    if(stack_watch.leg==1U || stack_watch.leg==2U) {
        if(!view_release(now)) return 0;
        stack_watch.leg=3;
    }
    if(!view_ops.id && g_ops_goal.command==2U && g_ops_nav.ack_id!=g_ops_goal.request_id) {
        view_ops.stop=g_ops_goal.request_id;view_ops.at=now;return 0;
    }
    if(!view_ops.id) {stack_goal(q,0.f,now);return 0;}
    if(g_ops_goal.request_id!=view_ops.id || g_ops_nav.ack_id!=view_ops.id ||
       g_ops_nav.state!=OPS_NAV_HOLDING) return 0;
    field_pose(&x,&y);
    return hypotf(x-p->x,y-p->y)<=.005f &&
        fabsf(remainderf(field_heading()-q->yaw_deg,360.f))<=cfg()->start_yaw_tolerance_deg;
}
static void stack_finish_memory(const mission_request_t *q,uint32_t now) {
    stack_watch.memory=1;
    if(xy_started || xy_stop || work_hold) {
        uint32_t previous=g_ops_goal.request_id;
        if(xy_started) visual_xy_runtime_cancel();
        view_ops.stop=xy_stop?xy_stop:(g_ops_goal.request_id!=previous?g_ops_goal.request_id:ops_nav_stop());
        view_ops.at=now;view_ops.id=0;
        xy_started=0;xy_stop=work_hold=c_guard.hold_id=0;c_guard.tracking=0;
        stack_watch.step="STOP XY";
        if(!view_ops.stop) fault(ME_REQUEST,0x73003U,now);
        return;
    }
    if(!g_visual_y.hold_ready) {stack_watch.step="WAIT GM";return;}
    if(!stack_centered(q,now)) return;
    c_guard.hold_x=stack_watch.x;c_guard.hold_y=stack_watch.y;
    c_guard.hold_id=work_hold=view_ops.id;view_ops.id=0;hold_at=now;
    stack_watch.step="MEM OK";align_finished=1;
}
