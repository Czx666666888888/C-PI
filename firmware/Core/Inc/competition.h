#ifndef CPI_COMPETITION_H
#define CPI_COMPETITION_H
#include <stdint.h>

/* Pure scheduler: metres, field +X forward/+Y right, CCW degrees.
 * One outstanding request. ACK is transport only; DONE requires mechanical completion.
 * Cargo follows completed actions without independent confirmation. No resume after an error. */
typedef enum { M_OFF, M_WAIT_READY, M_RUNNING, M_COMPLETE, M_FAILED } mission_state_t;
typedef enum { P_START, P_SCAN, P_RAW, P_C_PLACE, P_C_PICK, P_T_PLACE, P_HOME } mission_phase_t;
typedef enum { MC_NAV, MC_QR, MC_ARM, MC_TURN, MC_OBSERVE } mission_kind_t;
typedef enum { ARM_HOME, PICK_RAW, STOW, TAKE, PLACE_C, PICK_C, PLACE_T, STACK_T, ARM_STOW, ARM_SCAN, OBS_ROW, OBS_SLOT, ARM_VIEW, ALIGN_SLOT } mission_action_t;
typedef enum { ME_NONE, ME_CONFIG, ME_LINK, ME_TIMEOUT, ME_REQUEST, ME_INVENTORY,
               ME_UNCONFIRMED, ME_NAV, ME_ARM, ME_TARGET, ME_ABORT } mission_error_t;
/* known means the ledger is usable. It never asserts physical presence. */
typedef struct { uint8_t color, known; } mission_stock_t;
typedef struct {
    uint32_t id;
    uint8_t kind, action, slot, color, batch, item, phase, cross_zone;
    float x, y, yaw_deg;
} mission_request_t;
typedef struct {
    uint32_t id, raw_error;
    uint8_t received, done, mechanical, material; /* received is child request receipt, NOT grasp */
    uint8_t observed; /* 1 vision, 2 verified OPS stack fallback. Neither proves cargo. */
    char qr[16];
} mission_result_t;
typedef struct {
    uint32_t tick, id, raw_error;
    uint8_t batch, item, phase, action, received, mechanical, material, observed;
} mission_event_t;
#define MISSION_LOG_SIZE 128U /* includes observation poses and empty-hand XY requests */
#define MISSION_PROGRAM_SIZE 224U
typedef struct {
    mission_state_t state;
    mission_error_t error;
    uint32_t raw_error, started, submitted, next_id, completed_id;
    uint16_t pc, length, log_count;
    uint8_t batch, item, phase, awaiting, arm_stowed, at_view;
    uint8_t child_received, child_mechanical, child_material;
    uint8_t colors[2][3], cslots[2][3], store_slot_by_color[7];
    char code[16];
    mission_stock_t car[3], c[3], bottom[3], top[3], hand;
    uint16_t picks, places; /* field actions only, unverified cargo: 12 picks / 12 places */
    float build_yaw;
    mission_request_t request, program[MISSION_PROGRAM_SIZE];
    mission_event_t log[MISSION_LOG_SIZE];
} mission_t;
extern mission_t g_mission;
/* Strict 15-byte code; each batch is distinct colours, slots permutation 1..3,
 * batches must contain identical colour sets (required for same-colour stack). */
uint8_t mission_parse_code(mission_t *m, const char *code, uint8_t length);
void mission_init(mission_t *m, uint32_t now);
void mission_fail(mission_t *m, mission_error_t error, uint32_t raw, uint32_t now);
void mission_ready(mission_t *m, uint32_t now);
uint8_t mission_next(mission_t *m, uint32_t now, mission_request_t *request);
void mission_accept(mission_t *m, const mission_result_t *result, uint32_t now);
/* Hardware adapter: Task04 and Task06, respectively. No motor I/O in core. */
void competition_init(uint32_t now);
void competition_poll(uint32_t now, uint8_t chassis_ready);
uint8_t competition_drive_permitted(uint32_t now);
void competition_arm_init(void);
int16_t competition_arm_poll(uint32_t now);
void competition_arm_query_id5(uint32_t now);
/* Nonzero pins the startup diagnostic page instead of cycling. */
uint8_t competition_format_oled(char rows[8][22]);
#endif
