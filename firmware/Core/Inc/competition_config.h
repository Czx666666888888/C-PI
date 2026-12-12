#ifndef COMPETITION_CONFIG_H
#define COMPETITION_CONFIG_H
#include <stdint.h>
#include "pi_link.h"
typedef struct { float x,y; } competition_point_t;
typedef struct { float xmin,xmax,ymin,ymax; } competition_rect_t;
typedef enum { CP_S2,CP_E2,CP_Q,CP_K,CP_R,CP_W,CP_C1,CP_C2,CP_C3,
               CP_N,CP_T1,CP_T2,CP_T3,CP_J,CP_RLINE,CP_WN,CP_COUNT } competition_point_id_t;
typedef enum { AP_HOME,AP_RAW,AP_CAR,AP_GROUND,AP_STACK,AP_QR,AP_COUNT } competition_pose_id_t;
#define COMP_WORK_DEG 210.0f
/* Outbound via zero, slot contact, return via zero, normal hold. */
typedef struct { float slot_deg; uint8_t via_zero; } competition_car_path_t;
competition_car_path_t competition_car_path(uint8_t slot);
typedef struct { int16_t xmin,xmax,ymin,ymax; uint8_t valid; } competition_roi_t;
typedef struct {
    float extend_deg, contact_lift_deg, carry_lift_deg;
    competition_roi_t hand, surface, base;
    competition_roi_t post_hand, post_surface, post_base; /* distinct inspection view after retraction */
} competition_pose_t;
typedef struct {
    uint8_t verified; /* final physical checklist completed */
    uint32_t match_limit_ms, action_timeout_ms, raw_wait_ms;
    float work_speed_mps; /* QR search and R approach only; preserves controller parameters */
    float origin_x,origin_y, field_yaw_deg, chassis_yaw_deg;
    float raw_yaw_deg,c_yaw_deg,t_yaw_deg; /* absolute OPS heading; change only at J */
    float start_tolerance_m, start_yaw_tolerance_deg;
    float body_front_m,body_back_m,body_left_m,body_right_m;
    float home_half_x_m,home_half_y_m; /* measured legal blue rectangle about S2 */
    uint8_t gray_count;
    competition_rect_t gray[12]; /* measured legal road rectangles (gray + S2 blue), FIELD metres */
    float retract_deg, clearance_lift_deg;
    float id6_min_deg,id6_max_deg,lift_min_deg,lift_max_deg;
    int16_t grip_open_deg,grip_close_deg;
    uint32_t grip_settle_ms;
    competition_point_t points[CP_COUNT];
    competition_pose_t poses[AP_COUNT];
    pi_selection_t raw_window, regrasp_window;
} competition_config_t;
extern const competition_config_t g_competition_config;
uint32_t competition_config_error(void); /* 0=valid; precise first missing field */
void competition_field_to_ops(float x,float y,float *ox,float *oy);
#endif
