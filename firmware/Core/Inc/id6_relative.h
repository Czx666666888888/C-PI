#ifndef ID6_RELATIVE_H
#define ID6_RELATIVE_H
#include <stdint.h>
#include <math.h>

/* Task06 only. The caller checks freshness and continuity of both CAN streams. */
typedef struct {
    float initial, zero;
    uint32_t enabled_at;
    uint8_t valid;
} id6_relative_t;

static inline void id6_relative_begin(id6_relative_t *r,float pos,uint32_t now) {
    r->initial=pos;
    r->enabled_at=now;
    r->valid=0U;
}

/* -1 disturbed, 0 settling, 1 latched. Never zero again during a correction. */
static inline int id6_relative_step(id6_relative_t *r,float pos,float rpm,
                                    uint32_t pos_tick,uint32_t vel_tick) {
    if(r->valid) return 1;
    if(fabsf(pos-r->initial)>2.0f || fabsf(rpm)>2.0f) return -1;
    if((int32_t)(pos_tick-r->enabled_at)<200 || (int32_t)(vel_tick-r->enabled_at)<200) return 0;
    r->zero=pos;
    r->valid=1U;
    return 1;
}

static inline float id6_relative_deg(const id6_relative_t *r,float pos) {
    return pos-r->zero;
}
#endif
