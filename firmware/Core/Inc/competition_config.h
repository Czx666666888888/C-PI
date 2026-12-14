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
typedef struct {
    float extend_deg, contact_lift_deg, carry_lift_deg;
} competition_pose_t;
typedef struct {
    uint8_t verified; /* enable this configuration for a run, not a record of hardware results */
    uint32_t match_limit_ms, action_timeout_ms, raw_wait_ms;
    float work_speed_mps; /* QR search and R approach only; preserves controller parameters */
    float qr_search_x[2]; /* first and second QR search endpoints */
    float chassis_yaw_deg; /* S2 is the local zero heading */
    float raw_yaw_deg,c_yaw_deg,t_yaw_deg; /* relative to KEY heading; change only at J */
    float start_yaw_tolerance_deg; /* station observation tolerance */
    float body_front_m,body_back_m,body_left_m,body_right_m;
    float home_half_x_m,home_half_y_m; /* measured legal blue rectangle about S2 */
    uint8_t enforce_road; /* 0 skips transit bounds only, not S2 parking */
    uint8_t gray_count;
    competition_rect_t gray[12]; /* legal corridors incl. blue transit, FIELD metres */
    float retract_deg, clearance_lift_deg;
    int16_t grip_open_deg,grip_close_deg;
    uint32_t grip_settle_ms;
    competition_point_t points[CP_COUNT];
    competition_pose_t poses[AP_COUNT];
} competition_config_t;
extern const competition_config_t g_competition_config;
static inline uint8_t competition_limit_reached(uint32_t elapsed_ms,uint32_t limit_ms) {
    return (uint8_t)(limit_ms!=0U && elapsed_ms>=limit_ms);
}
uint32_t competition_config_error(void); /* 0=valid; precise first missing field */
#endif
