#include "competition_config.h"
#include <math.h>

/* Shared teaching sheet. Motor5/6 signed encoder degrees, NOT mm.
 * UNSET fails validation even when encoder zero is a legitimate teach point.
 * Replace each UNSET once. Leave verification off until tested on hardware. */
#define UNSET           1000000.0f
/* Align both physical marks BEFORE powering the drives. The drives zero at
 * power-up; feedback alone cannot verify the marks. No software re-zero. */
#define REACH_HOME      0.0f
#define REACH_RAW       UNSET
#define REACH_CAR       UNSET
#define REACH_GROUND    UNSET
#define REACH_STACK     REACH_GROUND
#define REACH_QR        REACH_HOME
#define LIFT_SAFE       UNSET
#define LIFT_HOME       0.0f
#define LIFT_RAW        UNSET
#define LIFT_CAR        UNSET
#define LIFT_GROUND     UNSET
#define LIFT_STACK      UNSET
#define LIFT_QR         LIFT_HOME

/* Moving camera: share hand windows only after verifying all views.
 * Replace {0} with {xmin,xmax,ymin,ymax,1} in LOCALIZATION dx/dy.
 * A profile can override either hand window directly if its view differs. */
#define HAND_BEFORE     {0}
#define HAND_AFTER      {0}
#define RAW_BEFORE      {0}
#define RAW_AFTER       {0}
#define CAR_BEFORE      {0}
#define CAR_AFTER       {0}
#define GROUND_BEFORE   {0}
#define GROUND_AFTER    {0}
#define TOP_BEFORE      {0}
#define TOP_AFTER       {0}
#define BASE_BEFORE     {0}
#define BASE_AFTER      {0}

competition_car_path_t competition_car_path(uint8_t slot) {
    static const competition_car_path_t paths[3]={{0.0f,0},{30.0f,1},{60.0f,1}};
    return paths[slot]; /* caller validates A/B/C */
}
const competition_config_t g_competition_config={
    .verified=0U,
    .match_limit_ms=0U, /* REQUIRED: judge-confirmed duration, never inferred */
    .action_timeout_ms=10000U,
    .raw_wait_ms=30000U, /* waiting for turntable target; bounded by match limit */
    .work_speed_mps=.05f,
    .origin_x=0, .origin_y=0, .field_yaw_deg=0, .chassis_yaw_deg=0,
    .raw_yaw_deg=0,.c_yaw_deg=0,.t_yaw_deg=0, /* UNTAUGHT; J-only transitions */
    .start_tolerance_m=.02f, .start_yaw_tolerance_deg=2.0f,
    .body_front_m=0,.body_back_m=0,.body_left_m=0,.body_right_m=0, /* measure from OPS/body reference */
    .home_half_x_m=.15f,.home_half_y_m=.15f,
    .gray_count=0U,.gray={{0}}, /* teach legal gray/S2 corridors incl. blue exit overlap; never infer from point centres */
    .retract_deg=REACH_HOME, .clearance_lift_deg=LIFT_SAFE,
    .id6_min_deg=UNSET, .id6_max_deg=UNSET, .lift_min_deg=UNSET, .lift_max_deg=UNSET,
    .grip_open_deg=0, .grip_close_deg=-80, .grip_settle_ms=0U,
    .points={
        /* S2, E2, Q, K, R (teach actual turntable Y), W */
        {0,0},{0,.05f},{-1.05f,.05f},{-2,.05f},{-2,1.05f},{-.20f,1.05f},
        /* C1/C2/C3, N, T1/T2/T3, J, R centre line, W->N corner */
        {-.20f,.90f},{-.20f,1.05f},{-.20f,1.20f},{-1.05f,1.90f},
        {-.90f,1.90f},{-1.05f,1.90f},{-1.20f,1.90f},{-1.05f,1.05f},
        {-2,1.05f},{-.20f,1.90f}
    },
    /* Each row: reach, contact, carry, hand, surface, base,
     *           post_hand, post_surface, post_base. Only STACK uses base. */
    .poses={
        {REACH_HOME,   LIFT_HOME,   LIFT_SAFE}, /* folded */
        {REACH_RAW,    LIFT_RAW,    LIFT_SAFE, HAND_BEFORE,RAW_BEFORE,{0},HAND_AFTER,RAW_AFTER,{0}},
        {REACH_CAR,    LIFT_CAR,    LIFT_SAFE, HAND_BEFORE,CAR_BEFORE,{0},HAND_AFTER,CAR_AFTER,{0}}, /* A/B/C */
        {REACH_GROUND, LIFT_GROUND, LIFT_SAFE, HAND_BEFORE,GROUND_BEFORE,{0},HAND_AFTER,GROUND_AFTER,{0}}, /* C1..3, T1..3 */
        {REACH_STACK,  LIFT_STACK,  LIFT_SAFE, HAND_BEFORE,TOP_BEFORE,BASE_BEFORE,HAND_AFTER,TOP_AFTER,BASE_AFTER},
        {REACH_QR,     LIFT_QR,     LIFT_SAFE} /* defaults to folded; verify QR visibility */
    },
    .raw_window={0}, /* enabled,color(overridden),min_dx,max_dx,min_dy,max_dy,continuity_px */
    .regrasp_window={0}
};
static uint8_t finite_value(float x) { return (uint8_t)(x==x && x>-1000000.0f && x<1000000.0f); }
static uint8_t roi_valid(competition_roi_t r) {
    return (uint8_t)(r.valid && r.xmin<r.xmax && r.ymin<r.ymax &&
      r.xmin>=-320 && r.xmax<=320 && r.ymin>=-240 && r.ymax<=240);
}
static uint8_t separate(competition_roi_t a,competition_roi_t b) {
    return (uint8_t)(a.xmax<b.xmin || b.xmax<a.xmin || a.ymax<b.ymin || b.ymax<a.ymin);
}
uint32_t competition_config_error(void) {
    const competition_config_t *c=&g_competition_config;uint8_t i;
    static const uint8_t edges[][2]={
        {CP_S2,CP_E2},{CP_E2,CP_Q},{CP_Q,CP_K},{CP_K,CP_R},{CP_R,CP_RLINE},
        {CP_RLINE,CP_W},{CP_W,CP_C1},{CP_W,CP_C2},{CP_W,CP_C3},{CP_W,CP_WN},
        {CP_WN,CP_N},{CP_N,CP_T1},{CP_N,CP_T2},{CP_N,CP_T3},{CP_N,CP_J},
        {CP_J,CP_RLINE},{CP_J,CP_Q}};
    if(!finite_value(c->work_speed_mps)||c->work_speed_mps<.03f || c->work_speed_mps>.07f) return 0x20007;
    if(!c->match_limit_ms || c->match_limit_ms>3600000U || c->action_timeout_ms<500U ||
       c->action_timeout_ms>30000U || c->raw_wait_ms<200U || c->raw_wait_ms>c->match_limit_ms) return 0x20001;
    if(!finite_value(c->origin_x)||!finite_value(c->origin_y)||!finite_value(c->field_yaw_deg)||
       !finite_value(c->chassis_yaw_deg)||!finite_value(c->raw_yaw_deg)||!finite_value(c->c_yaw_deg)||
       !finite_value(c->t_yaw_deg)||fabsf(c->origin_x)>20 || fabsf(c->origin_y)>20 ||
       c->start_tolerance_m<=0 || c->start_tolerance_m>.02f || c->start_yaw_tolerance_deg<=0 ||
       c->start_yaw_tolerance_deg>3) return 0x20002;
    if(!finite_value(c->id6_min_deg)||!finite_value(c->id6_max_deg)||!finite_value(c->lift_min_deg)||
       !finite_value(c->lift_max_deg)||!finite_value(c->retract_deg)||!finite_value(c->clearance_lift_deg)||
       c->id6_min_deg>=c->id6_max_deg || c->lift_min_deg>=c->lift_max_deg ||
       c->retract_deg<c->id6_min_deg || c->retract_deg>c->id6_max_deg ||
       c->clearance_lift_deg<c->lift_min_deg || c->clearance_lift_deg>c->lift_max_deg) return 0x20003;
    if(c->grip_open_deg==c->grip_close_deg || c->grip_open_deg < -90 || c->grip_open_deg>90 ||
       c->grip_close_deg < -90 || c->grip_close_deg>90 || c->grip_settle_ms<200U || c->grip_settle_ms>3000U) return 0x20004;
    if(!finite_value(c->body_front_m)||!finite_value(c->body_back_m)||!finite_value(c->body_left_m)||
       !finite_value(c->body_right_m)||!finite_value(c->home_half_x_m)||!finite_value(c->home_half_y_m)||
       c->body_front_m<=0 || c->body_back_m<=0 || c->body_left_m<=0 || c->body_right_m<=0 ||
       c->body_front_m+c->body_back_m>.30f || c->body_left_m+c->body_right_m>.30f ||
       c->home_half_x_m<=0 || c->home_half_y_m<=0 || c->home_half_x_m>.15f || c->home_half_y_m>.15f) return 0x20005;
    if(!c->gray_count || c->gray_count>12U) return 0x20006;
    for(i=0;i<c->gray_count;i++) {
        competition_rect_t r=c->gray[i];
        if(!finite_value(r.xmin)||!finite_value(r.xmax)||!finite_value(r.ymin)||!finite_value(r.ymax)||
           r.xmin>=r.xmax || r.ymin>=r.ymax) return 0x21000U+i;
    }
    for(i=0;i<CP_COUNT;i++) if(!finite_value(c->points[i].x)||!finite_value(c->points[i].y)) return 0x30000U+i;
    for(i=0;i<sizeof(edges)/sizeof(edges[0]);i++) {
        competition_point_t a=c->points[edges[i][0]],b=c->points[edges[i][1]];
        if(fabsf(a.x-b.x)>.0001f && fabsf(a.y-b.y)>.0001f) return 0x31000U+i;
    }
    /* Keep the taught topology single-axis and stay within the authorized QR/R search windows. */
    if(c->points[CP_Q].x < -1.15f || c->points[CP_Q].x > -.95f ||
       c->points[CP_Q].y<.03f || c->points[CP_Q].y>.07f ||
       c->points[CP_R].y<.95f || c->points[CP_R].y>1.15f) return 0x30020;
    for(i=0;i<AP_COUNT;i++) {
        const competition_pose_t *p=&c->poses[i];
        if(!finite_value(p->extend_deg)||p->extend_deg<c->id6_min_deg||p->extend_deg>c->id6_max_deg ||
           !finite_value(p->contact_lift_deg)||p->contact_lift_deg<c->lift_min_deg||p->contact_lift_deg>c->lift_max_deg ||
           !finite_value(p->carry_lift_deg)||p->carry_lift_deg<c->lift_min_deg||p->carry_lift_deg>c->lift_max_deg) return 0x40000U+i;
        if(i && i!=AP_QR && (!roi_valid(p->hand) || !roi_valid(p->surface) || !separate(p->hand,p->surface))) return 0x50000U+i;
        if(i && i!=AP_QR && (!roi_valid(p->post_hand) || !roi_valid(p->post_surface) || !separate(p->post_hand,p->post_surface))) return 0x52000U+i;
        if(i==AP_STACK && (!roi_valid(p->base) || !separate(p->base,p->surface) || !separate(p->base,p->hand))) return 0x51000U+i;
        if(i==AP_STACK && (!roi_valid(p->post_base) || !separate(p->post_base,p->post_surface) || !separate(p->post_base,p->post_hand))) return 0x53000U+i;
    }
    if(!c->raw_window.enabled || !c->regrasp_window.enabled || !c->raw_window.continuity_px ||
       !c->regrasp_window.continuity_px || c->raw_window.min_dx>=c->raw_window.max_dx ||
       c->raw_window.min_dy>=c->raw_window.max_dy || c->regrasp_window.min_dx>=c->regrasp_window.max_dx ||
       c->regrasp_window.min_dy>=c->regrasp_window.max_dy) return 0x60002;
    return c->verified==1U?0U:0x10001U;
}
void competition_field_to_ops(float x,float y,float *ox,float *oy) {
    const competition_config_t *c=&g_competition_config;
    float a=c->field_yaw_deg*.0174532925199433f,co=cosf(a),si=sinf(a);
    *ox=c->origin_x+co*x+si*y;*oy=c->origin_y-si*x+co*y;
}
