/* Software order/evidence contract only. Does NOT simulate hardware. */
#include "competition.h"
#include "competition_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static struct {float x_m,y_m,yaw_deg;} g_ops_pose;
static const competition_config_t *cfg(void) {return &g_competition_config;}
static uint32_t ops_nav_move_to(float x,float y,float yaw) {
    g_ops_pose.x_m=x;g_ops_pose.y_m=y;g_ops_pose.yaw_deg=remainderf(yaw,360.f);return 1;
}
static uint32_t ops_nav_move_to_limited(float x,float y,float yaw,float speed,uint32_t timeout) {
    assert(speed==cfg()->work_speed_mps && timeout==30000);
    return ops_nav_move_to(x,y,yaw);
}
static uint32_t work_hold;
#include "field_actual.inc"
static void check_r_turn(void) {
    competition_rect_t vertical=cfg()->gray[1],cross=cfg()->gray[2];
    const float margin=.002f;
    float x,y;
    field_pose(&x,&y);
    float radius=hypotf(fmaxf(cfg()->body_front_m,cfg()->body_back_m),
                        fmaxf(cfg()->body_left_m,cfg()->body_right_m));
    float dx=vertical.xmax-margin-x;
    float dy=fminf(cross.ymax-y,y-cross.ymin)-margin;
    assert(dx>0 && dy>0 && hypotf(dx,dy)>radius);
    assert(x-radius>=fmaxf(vertical.xmin,cross.xmin)+margin && x+radius<=cross.xmax-margin);
    assert(y-radius>=vertical.ymin+margin && y+radius<=vertical.ymax-margin);
}
static void field_test(void) {
    float x,y;
    ops_nav_move_to(3,-2,90);capture_start();
    assert(whole_vehicle_home() && vehicle_legal());
    move_field(0,.05f,0);
    assert(fabsf(g_ops_pose.x_m-3.05f)<.00001f && g_ops_pose.y_m==-2 && vehicle_legal());
    move_field_slow(-1.05f,.05f,0);
    assert(fabsf(g_ops_pose.y_m+.95f)<.00001f && vehicle_legal());
    g_ops_pose.y_m=-2.012f;
    assert(!whole_vehicle_home());
    assert(road_limit_exceeded()==cfg()->enforce_road);
    if(cfg()->enforce_road) assert(road_failure.side==1 && road_failure.x_mm==12);
    else assert(road_failure.x_mm==0); /* bypassed without computing a violation */
    ops_nav_move_to(-1.2f,2.8f,179);capture_start();
    move_field(cfg()->points[CP_R].x,cfg()->points[CP_R].y,90);field_pose(&x,&y);
    assert(fabsf(x+1.85f)<.00001f && fabsf(y-1.08f)<.00001f && fabsf(field_heading()-90)<.001f);
    assert(vehicle_legal() && !whole_vehicle_home());
    /* Visual correction on both axes: pivot here and drive directly to W. */
    for(unsigned batch=0;batch<2;batch++) {
        mission_request_t q={.kind=MC_ARM,.phase=P_RAW,.action=PICK_RAW,.batch=batch};
        float corrected_x=x+(batch?.08f:-.08f),corrected_y=y+(batch?-.08f:.08f);
        move_field(corrected_x,corrected_y,90);
        assert(action_window(&q));
        q.action=STOW;assert(action_window(&q));
        q.phase=P_SCAN;q.action=ARM_SCAN;assert(!action_window(&q));
        q.kind=MC_NAV;q.slot=CP_RLINE;q.phase=P_RAW;
        q.x=cfg()->points[CP_RLINE].x;q.y=cfg()->points[CP_RLINE].y;
        assert(!route_axis(&q,corrected_x,corrected_y));
        assert(q.x==cfg()->points[CP_RLINE].x);
        q.phase=P_C_PLACE;q.cross_zone=1;q.slot=CP_R_TURN;q.yaw_deg=cfg()->raw_yaw_deg;
        q.x=cfg()->points[CP_R_TURN].x;q.y=cfg()->points[CP_R_TURN].y;q.item=1;
        assert(!route_axis(&q,corrected_x,corrected_y));
        q.item=2;assert(route_axis(&q,corrected_x,corrected_y));
        q.kind=MC_TURN;q.yaw_deg=180;
        assert(!turn_window(&q,3+6*batch,x,y));
        assert(q.x==cfg()->points[CP_R].x && q.y==1.00f);
        float turn_y=q.y;
        assert(!turn_window(&q,3+6*batch,corrected_x,corrected_y));
        assert(turn_window(&q,3+6*batch,x,turn_y));
        assert(!turn_window(&q,2+6*batch,x,turn_y));
        q.yaw_deg=0;assert(!turn_window(&q,3+6*batch,x,turn_y));
        q.kind=MC_NAV;q.slot=CP_W;q.yaw_deg=180;
        q.x=cfg()->points[CP_W].x;q.y=cfg()->points[CP_W].y;
        assert(!route_axis(&q,x,.95f));
        assert(!route_axis(&q,x,y));
        assert(route_axis(&q,x,turn_y) && q.x==-.20f && q.y==1.05f);
    }
    {
        mission_request_t q={.phase=P_C_PLACE,.action=ALIGN_SLOT,.yaw_deg=270};
        g_mission.cslots[0][0]=0;
        move_field(-.20f,1.00f,270);
        c_guard.tracking=1;field_pose(&c_guard.start_x,&c_guard.start_y);
        move_field(-.12f,1.12f,274); /* beyond both former station limits */
        assert(action_window(&q) && c_guard.offset>.14f);
        move_field(-.12f,1.12f,277);
        assert(!action_window(&q) && !strcmp(window_fault.reason,"YAW"));
        move_field(-.12f,1.12f,270);field_pose(&c_guard.hold_x,&c_guard.hold_y);
        c_guard.tracking=0;c_guard.hold_id=1;
        q.action=TAKE;assert(!action_window(&q));work_hold=1;
        assert(action_window(&q));q.action=PLACE_C;assert(action_window(&q));
        move_field(-.12f,1.15f,270);
        assert(action_window(&q));
        q.action=ALIGN_SLOT;
        assert(!action_window(&q) && !strcmp(window_fault.reason,"HOLD DRIFT"));
        const uint8_t actions[]={TAKE,PLACE_C,PICK_C,STOW,TAKE,PLACE_T,STACK_T};
        const uint8_t phases[]={P_C_PLACE,P_C_PLACE,P_C_PICK,P_C_PICK,P_T_PLACE,P_T_PLACE,P_T_PLACE};
        for(unsigned i=0;i<sizeof(actions);i++) {
            q.phase=phases[i];q.action=actions[i];
            move_field(-.09f,1.16f,270); /* 30,40 mm -> 50 mm */
            assert(action_window(&q));
            move_field(-.12f,1.171f,270);
            assert(!action_window(&q) && !strcmp(window_fault.reason,"HOLD DRIFT"));
            move_field(-.08f,1.16f,270); /* 40,40 mm -> 56.6 mm */
            assert(!action_window(&q) && !strcmp(window_fault.reason,"HOLD DRIFT"));
        }
        q.phase=P_C_PLACE;q.action=PLACE_C;
        puts("PASS C/T transfer drift: 50 mm radial accepted, 51 mm rejected, alignment unchanged");
        work_hold=0;
        q.kind=MC_NAV;q.slot=CP_C2;
        c_guard.phase=P_C_PLACE;c_guard.item=1;
        assert(route_axis(&q,-.12f,1.12f) && !route_axis(&q,-.12f,1.15f));
        c_guard.item=0;assert(!route_axis(&q,-.12f,1.12f));
        q.action=ALIGN_SLOT;c_guard.tracking=1;
        move_field(-.20f,1.00f,270); /* 288 mm round trip, zero displacement */
        assert(action_window(&q) && c_guard.offset<.00001f);
        move_field(-.05f,1.20f,270);
        assert(action_window(&q) && fabsf(c_guard.offset-.25f)<.00001f);
        move_field(-.05f,1.202f,270);
        assert(!action_window(&q) && !strcmp(window_fault.reason,"XY OFFSET"));
        assert(window_fault.offset>.251f);
    }
    {
        mission_request_t q={.kind=MC_ARM,.phase=P_C_PLACE,.action=PLACE_C,.slot=0,.color=1};
        g_mission.colors[0][0]=1;
        g_mission.cslots[0][0]=0;
        c_guard.hold_x=-.12f;c_guard.hold_y=.96f;
        remember_stop(&q);
        q.kind=MC_ARM;q.phase=P_C_PICK;q.action=PICK_C;
        assert(recall_stop(&q) && q.x==-.12f && q.y==.96f);
        q.batch=1;g_mission.colors[1][0]=1;assert(!recall_stop(&q));
        q.batch=0;q.kind=MC_ARM;q.action=PICK_C;q.slot=0;q.yaw_deg=270;
        memset(&c_guard,0,sizeof(c_guard));
        move_field(-.15f,.93f,270);
        assert(action_window(&q));
        c_guard.hold_x=-.15f;c_guard.hold_y=.93f;c_guard.hold_id=work_hold=3;
        q.action=STOW;assert(action_window(&q));work_hold=0;
        q.phase=P_T_PLACE;q.action=PLACE_T;q.yaw_deg=0;
        assert(numbered_ring(&(mission_request_t){.phase=P_T_PLACE,.action=ALIGN_SLOT}));
        c_guard.hold_x=-.96f;c_guard.hold_y=1.84f;
        remember_stop(&q);
        g_mission.colors[1][1]=1;g_mission.store_slot_by_color[1]=1;
        q.batch=1;q.item=1;q.kind=MC_NAV;q.slot=CP_T1;
        assert(recall_stop(&q) && q.x==-.96f && q.y==1.84f);
        q.kind=MC_OBSERVE;q.action=OBS_SLOT;q.slot=0;
        assert(recall_stop(&q) && !numbered_ring(&q));
        g_mission.colors[1][1]=5;assert(!recall_stop(&q));
    }
    printf("PASS relative OPS, transit limit %s, independent S2 parking check\n",cfg()->enforce_road?"ON":"OFF");
}
static mission_t m;
static uint32_t tick=100;
static mission_request_t next(void) {
    mission_request_t q;assert(mission_next(&m,++tick,&q));return q;
}
static void complete(mission_request_t q,const char *code) {
    mission_result_t r;memset(&r,0,sizeof(r));r.id=q.id;r.received=r.done=r.mechanical=1;
    if(q.kind==MC_OBSERVE) r.observed=1;
    if(q.kind==MC_QR) memcpy(r.qr,code,16);
    mission_accept(&m,&r,++tick);
}
static void init(void) {mission_init(&m,tick);mission_ready(&m,tick);}
static void whole(const char *code) {
    mission_request_t q,unused;float x=0,y=0,yaw=g_competition_config.chassis_yaw_deg;
    static const float turn_yaw[]={90,180,270,0,90,180,270,0};
    static const unsigned pivots[]={CP_K,CP_R_TURN,CP_W,CP_WN,CP_J,CP_R_TURN,CP_W,CP_WN};
    unsigned surveys=0,checks=0,first_approach=0,returns=0;
    unsigned raw=0,cp[2]={0},ck[2]={0},flat=0,stack=0,qr=0,navs=0,turns=0;
    FILE *f=fopen(".local/competition-sequence.csv","w");assert(f);
    fprintf(f,"request,batch,item,phase,kind,action,slot,color,x_m,y_m,yaw_deg,picks,places\n");
    init();
    memset(placed_c,0,sizeof(placed_c));memset(placed_t,0,sizeof(placed_t));
    ops_nav_move_to(1.25f,-.75f,137);capture_start();
    for(unsigned n=0;n<224;n++) {
        if(!mission_next(&m,++tick,&q)) {assert(m.state==M_COMPLETE);break;}
        /* Exercise dispatch with distinct synthetic stops, separately from
         * the nominal route geometry checked below. */
        g_mission=m;
        mission_request_t resolved=q;
        assert(recall_stop(&resolved));
        if(q.phase==P_C_PICK && (q.kind==MC_NAV || q.action==PICK_C)) {
            assert(resolved.x==-.25f-.01f*q.batch && resolved.y==.90f+.13f*q.item);
            if(q.kind==MC_NAV) assert(q.item && q.slot!=CP_W);
            if(q.action==PICK_C && !q.item) {
                mission_request_t last=m.program[m.pc-1];
                assert(last.action==PLACE_C && last.slot==q.slot && last.color==q.color);
            }
        } else if(q.phase==P_T_PLACE && q.batch && !q.cross_zone &&
                  ((q.kind==MC_NAV && q.slot!=CP_N) || q.action==ARM_VIEW || q.action==OBS_SLOT)) {
            assert(resolved.x==-.87f-.14f*(m.store_slot_by_color[m.colors[1][q.item]]-1));
            assert(resolved.y==1.86f);
        }
        assert(!mission_next(&m,tick,&unused)); /* exactly one outstanding */
        if(!n) assert(q.kind==MC_ARM && q.action==ARM_HOME);
        else if(!raw) {
            assert(m.arm_stowed);
            if(q.kind==MC_ARM) {
                assert(q.action==PICK_RAW && first_approach==2 && qr==1);
                assert(m.program[m.pc-1].kind==MC_NAV && m.program[m.pc-1].slot==CP_R);
            }
        }
        if(q.kind==MC_QR) {
            qr++;assert(qr==1 && yaw==0 && m.arm_stowed);
            assert(m.program[m.pc-1].kind==MC_NAV && m.program[m.pc-1].slot==CP_Q);
        }
        if(q.phase==P_T_PLACE && q.cross_zone) assert(q.slot!=CP_J);
        if(q.kind==MC_NAV) {
            if((!q.cross_zone && (q.phase==P_C_PLACE || q.phase==P_C_PICK || q.phase==P_T_PLACE)) ||
               (q.phase==P_T_PLACE && q.slot==CP_WN)) {
                if(!q.cross_zone && q.item==2 && q.phase!=P_C_PICK)
                    assert(route_axis(&resolved,x,y));
                else {
                    assert(m.program[m.pc-1].action==ARM_STOW);
                    assert(route_axis(&resolved,c_guard.hold_x,c_guard.hold_y));
                    assert(!route_axis(&resolved,c_guard.hold_x+.03f,c_guard.hold_y));
                }
                if(q.phase==P_C_PLACE) assert(q.slot!=CP_W);
                if(q.slot==CP_N) assert(m.program[m.pc+1].slot==CP_J);
            }
            if(q.phase==P_T_PLACE && q.slot==CP_WN) {
                unsigned next=m.pc+1U;
                competition_point_t last=cfg()->points[CP_C1+m.cslots[q.batch][2]];
                assert(x==last.x && y==last.y);
                assert(m.picks==6U+6U*q.batch && q.cross_zone);
                assert(m.program[m.pc-1].phase==P_C_PICK && m.program[m.pc-2].action==STOW);
                if(cfg()->c_yaw_deg!=cfg()->t_yaw_deg) {
                    assert(q.yaw_deg==270 && m.program[next].kind==MC_TURN);
                    assert(m.program[next].slot==CP_WN);
                    next++;
                }
                assert(m.program[next].kind==MC_NAV && m.program[next].slot==CP_N);
                assert(m.program[next].yaw_deg==0 && m.program[next+1].kind==MC_NAV);
                assert(m.program[next+2].action==ARM_VIEW && m.program[next+3].action==OBS_SLOT);
            }
            if(q.phase==P_C_PLACE && q.slot==CP_R_TURN) {
                assert(q.batch==returns && raw==3U*(returns+1U) && q.item==2 && q.cross_zone);
                assert(m.program[m.pc-1].action==ARM_STOW && m.program[m.pc-2].action==STOW);
                assert(q.x==-1.85f && q.y==1.00f && q.yaw_deg==cfg()->raw_yaw_deg);
                returns++;
            }
            if(q.phase==P_RAW && raw==0) {
                assert(first_approach<2U);
                assert(q.slot==(first_approach==0U?CP_K:CP_R));
                if(!first_approach) assert(qr==1 && q.yaw_deg==cfg()->chassis_yaw_deg);
                if(first_approach==1U) assert(q.yaw_deg==cfg()->raw_yaw_deg);
                first_approach++;
            }
            assert(m.arm_stowed && m.hand.known && !m.hand.color);
            if(q.phase==P_RAW && q.slot==CP_R) {
                assert(x==-1.90f && q.x==-1.85f && q.y==1.08f && route_axis(&q,x,y));
                assert(!route_axis(&q,x+.05f,y));
            } else if(q.phase==P_C_PLACE && q.slot==CP_W) {
                assert(x==-1.85f && y==1.00f && q.x==-.20f && q.y==1.05f && route_axis(&q,x,y));
            } else assert(fabsf(x-q.x)<.0001f || fabsf(y-q.y)<.0001f);
            x=q.x;y=q.y;navs++;
            assert(q.yaw_deg==yaw);
            float fx,fy;
            move_field(q.x,q.y,q.yaw_deg);field_pose(&fx,&fy);
            assert(fabsf(fx-x)<.00001f && fabsf(fy-y)<.00001f);
            assert(fabsf(remainderf(field_heading()-yaw,360.f))<.001f && vehicle_legal());
        }
        if(q.kind==MC_TURN) {
            assert(m.arm_stowed && !m.hand.color);
            assert(turns<sizeof(pivots)/sizeof(pivots[0]) && q.slot==pivots[turns]);
            if(q.phase==P_C_PLACE) {
                assert(q.yaw_deg-yaw==90);
                if(q.slot==CP_R_TURN) {
                    assert(m.program[m.pc-1].kind==MC_NAV && m.program[m.pc-1].slot==CP_R_TURN);
                    assert(m.program[m.pc+1].kind==MC_NAV && m.program[m.pc+1].slot==CP_W);
                    assert(m.program[m.pc+1].cross_zone && m.program[m.pc+2].kind==MC_TURN);
                } else {
                    assert(q.slot==CP_W && m.program[m.pc+1].kind==MC_NAV);
                    assert(m.program[m.pc+1].slot==CP_C1+m.cslots[q.batch][2]);
                }
            }
            if(q.phase==P_C_PLACE || q.phase==P_T_PLACE) {
                assert(remainderf(q.yaw_deg-yaw,360.f)==90);
                for(unsigned deg=0;deg<=90;deg++) {
                    g_ops_pose.yaw_deg=137+yaw+deg;
                    if(q.slot==CP_R_TURN) check_r_turn(); else assert(vehicle_legal());
                }
                g_ops_pose.yaw_deg=137+yaw;
            }
            assert(turn_window(&q,m.picks,x,y) && !turn_window(&q,m.picks,x+.011f,y));
            assert(fabsf(x-q.x)<.0001f && fabsf(y-q.y)<.0001f);
            if(!turns) {
                float initial=g_ops_pose.yaw_deg;
                unsigned outside=0;
                for(unsigned deg=0;deg<=90;deg++) {
                    g_ops_pose.yaw_deg=initial+deg;
                    if(!vehicle_legal()) outside++;
                }
                g_ops_pose.yaw_deg=initial;
                if(outside) printf("WARNING K turn: %u of 91 sampled headings outside configured road margin\n",outside);
            }
            assert(turns<sizeof(turn_yaw)/sizeof(turn_yaw[0]) && q.yaw_deg==turn_yaw[turns]);
            yaw=q.yaw_deg;turns++;
            g_ops_pose.yaw_deg+=remainderf(yaw-field_heading(),360.f);
            assert(vehicle_legal());
        }
        if(q.kind==MC_OBSERVE) {
            assert(m.at_view && !m.arm_stowed && m.hand.known && !m.hand.color && x==q.x && y==q.y);
            assert(m.pc>=2 && m.program[m.pc-1].action==ARM_VIEW);
            assert(m.program[m.pc-2].kind==MC_NAV);
            if(q.action==OBS_ROW) {
                assert(q.phase==P_T_PLACE && m.program[m.pc-2].slot==CP_N);
                assert(surveys==q.batch);surveys++;
            } else {
                assert(q.action==OBS_SLOT && m.program[m.pc+1].action==ALIGN_SLOT);
                assert(m.program[m.pc+1].slot==q.slot && m.program[m.pc+2].action==TAKE);
                assert(m.program[m.pc+3].slot==q.slot && m.program[m.pc+3].color==q.color);
                if(q.phase==P_C_PLACE) {
                    unsigned slot=code[8*q.batch+4+q.item]-'1';
                    assert(q.slot==slot && q.color==code[8*q.batch+q.item]-'0');
                    assert(m.program[m.pc+2].slot==2U-q.item);
                    assert(fabsf(q.y-(.90f+.15f*slot))<.0001f);
                }
                assert(!surveys);checks++;
            }
        }
        if(q.kind==MC_ARM) {
            if(q.action==PICK_RAW) {assert(q.color==(unsigned)(code[q.batch*8+q.item]-'0'));assert(q.item==raw%3 && !m.car[2U-q.item].color);raw++;}
            if(q.action==STOW || q.action==TAKE) {
                unsigned index=q.phase==P_RAW?raw-1U:q.phase==P_C_PICK?ck[q.batch]-1U:
                               q.phase==P_C_PLACE?cp[q.batch]:q.batch?stack:flat;
                unsigned slot=q.action==STOW?2U-index%3U:index%3U;
                assert(q.slot==slot && q.item==2U-slot);
                assert(competition_car_path(q.slot).slot_deg==30.0f*slot);
                assert(q.color==code[q.batch*8+q.item]-'0');
                if(q.action==TAKE) assert(m.car[slot].color==q.color);
            }
            if(q.action==PLACE_C) {assert(q.item==2U-cp[q.batch]);assert(q.slot==(unsigned)(code[q.batch*8+4+q.item]-'1'));cp[q.batch]++;}
            if(q.action==PICK_C) {assert(cp[q.batch]==3 && q.item==ck[q.batch]);ck[q.batch]++;}
            if(q.action==PLACE_T) {assert(ck[0]==3 && q.slot==code[4+q.item]-'1');flat++;assert(!m.store_slot_by_color[q.color]);}
            if(q.action==STACK_T) {
                assert(flat==3 && ck[1]==3);assert(m.store_slot_by_color[q.color]==q.slot+1U);
                if(!strcmp(code,"156+123+516+231")) {
                    unsigned slots[3]={1,0,2};assert(q.slot==slots[q.item]); /* indexed by QR item, visited T3/T1/T2 */
                }
                stack++;
            }
        }
        mission_result_t wrong={0};wrong.id=q.id+1;wrong.received=wrong.done=wrong.mechanical=wrong.material=1;
        unsigned pc=m.pc;mission_accept(&m,&wrong,tick);assert(m.pc==pc && m.awaiting);
        complete(q,code);assert(m.state==M_RUNNING && m.pc==pc+1);
        if(q.action==PLACE_C || q.action==PLACE_T || q.action==STACK_T || q.action==PICK_C) {
            c_guard.phase=q.phase;c_guard.batch=q.batch;c_guard.item=q.item;c_guard.hold_id=q.id;
            c_guard.hold_x=x+.035f;c_guard.hold_y=y-.042f;
        }
        if(q.action==PLACE_C || q.action==PLACE_T || q.action==STACK_T) {
            c_guard.hold_x=q.action==PLACE_C?-.25f-.01f*q.batch:-.87f-.14f*q.slot;
            c_guard.hold_y=q.action==PLACE_C?.90f+.13f*q.item:1.86f;
            remember_stop(&q);
        }
        unsigned picks=m.picks,places=m.places;complete(q,code);assert(m.pc==pc+1 && m.picks==picks && m.places==places);
        fprintf(f,"%lu,%u,%u,%u,%u,%u,%u,%u,%.3f,%.3f,%.1f,%u,%u\n",(unsigned long)q.id,q.batch+1,q.item+1,q.phase,q.kind,q.action,q.slot+1,q.color,q.x,q.y,yaw,m.picks,m.places);
    }
    fclose(f);
    assert(whole_vehicle_home() && g_ops_pose.x_m==1.25f && g_ops_pose.y_m==-.75f && g_ops_pose.yaw_deg==137);
    assert(returns==2 && first_approach==2 && !surveys && checks==12 && navs==37);
    assert(m.state==M_COMPLETE && qr==1 && raw==6 && flat==3 && stack==3 && cp[0]==3 && cp[1]==3 && ck[0]==3 && ck[1]==3);
    assert(m.picks==12 && m.places==12 && x==0 && y==0 && m.arm_stowed);
    for(unsigned i=0;i<3;i++) assert(m.bottom[i].known && m.top[i].known && m.bottom[i].color==m.top[i].color && !m.car[i].color && !m.c[i].color);
    assert(m.log_count<MISSION_LOG_SIZE);
    for(unsigned i=0;i<m.log_count;i++) assert(!m.log[i].material);
    assert(yaw==0 && turns==(g_competition_config.raw_yaw_deg==0?0U:8U));
    printf("whole %s: %u requests, %u legs, %u turns, P12/D12 PASS\n",code,m.length,navs,turns);
}
static mission_request_t advance_to(uint8_t action,uint8_t batch) {
    for(unsigned n=0;n<224;n++) {mission_request_t q=next();if(q.kind==MC_ARM && q.action==action && q.batch==batch)return q;complete(q,"156+123+516+231");}
    assert(0);return m.request;
}
int main(void) {
    field_test();
    const char *bad[]={"156+123+516+23","156+123+516+231x","156-123+516+231","116+123+516+231","156+113+516+231","156+124+516+231","156+123+716+231","156+123+426+231","156+123+551+231","156+123+516+230"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++) {memset(&m,0,sizeof(m));assert(!mission_parse_code(&m,bad[i],(uint8_t)strlen(bad[i])));assert(!m.code[0]);}
    assert(!competition_limit_reached(0U,0U) && !competition_limit_reached(UINT32_MAX,0U));
    assert(!competition_limit_reached(999U,1000U) && competition_limit_reached(1000U,1000U));
    assert(competition_config_error()==(g_competition_config.verified?0U:0x10001U));
    puts("strict QR / configuration and verification gate PASS");
    whole("234+312+423+213");whole("156+123+516+231");
    init();mission_request_t q=advance_to(PICK_RAW,0);mission_result_t r={0};r.id=q.id;r.received=r.done=1;
    mission_accept(&m,&r,++tick);assert(m.state==M_FAILED && m.error==ME_UNCONFIRMED && !m.picks && !m.hand.known);
    complete(q,"156+123+516+231");assert(m.state==M_FAILED && !m.picks);puts("missing mechanical completion / late success cannot resume PASS");
    init();q=advance_to(PLACE_T,0);r=(mission_result_t){0};r.id=q.id;r.received=r.done=1;
    mission_accept(&m,&r,++tick);assert(m.state==M_FAILED && !m.store_slot_by_color[q.color] && !m.bottom[q.slot].known);puts("failed bottom never registers colour map PASS");
    init();q=advance_to(PICK_RAW,1);unsigned pc=m.pc,count=m.picks;
    for(unsigned i=0;i<100;i++) assert(!mission_next(&m,++tick,&q));
    assert(m.pc==pc && m.picks==count && !m.hand.color);puts("second raw waits without fake refill or resubmission PASS");
    mission_fail(&m,ME_LINK,123,++tick);mission_ready(&m,tick);assert(m.state==M_FAILED && m.raw_error==123);puts("link loss latches original failure PASS");
    init();q=next();complete(q,"156+123+516+231");m.hand.color=1;assert(!mission_next(&m,++tick,&q) && m.error==ME_INVENTORY);puts("cross-zone hand cargo blocks PASS");
    init();q=advance_to(STACK_T,1);
    /* Roll back only the harness dispatch to test the invariant before sending. */
    m.awaiting=0;m.store_slot_by_color[q.color]=0;
    assert(!mission_next(&m,++tick,&q) && m.error==ME_INVENTORY);puts("stack requires action colour map PASS");
    init();
    do {q=next();if(q.kind!=MC_OBSERVE) complete(q,"156+123+516+231");} while(q.kind!=MC_OBSERVE);
    assert(q.action==OBS_SLOT && q.item==2 && q.color==6 && q.slot==2);
    assert(m.program[m.pc+2].action==TAKE && m.program[m.pc+2].slot==0);
    r=(mission_result_t){.id=q.id,.received=1,.done=1,.mechanical=1};
    mission_accept(&m,&r,++tick);
    assert(m.state==M_FAILED && m.error==ME_TARGET && m.car[0].color==6 && m.car[1].color==5 && m.car[2].color==1 && m.hand.known && !m.hand.color);
    puts("unconfirmed slot cannot start TAKE PASS");
    puts("hardware UNVERIFIED; simulated motion and vision, no material confirmations");return 0;
}
