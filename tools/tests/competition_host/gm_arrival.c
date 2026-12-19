#include "6020_pid.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>

uint8_t gm6020_get_feedback(moto_info_t *info, uint32_t *epoch) {
    (void)info;
    if(epoch) *epoch=1U;
    return 1U;
}

static uint16_t encoder(int degrees) {
    return (uint16_t)(((degrees+360)%360*8192+180)/360);
}

static void through_zero(int slot) {
    gimbal_goto_via_zero((float)slot,1);
    for(int a=-150;a<slot;a++) {
        assert(gimbal_update(encoder(a),0)>0);
        if(a==0) assert(!gimbal_is_target_reached(encoder(a),0));
    }
    assert(gimbal_is_target_reached(encoder(slot),0));
    assert(gimbal_update(encoder(slot+16),0)<0); /* overshoot: no second lap */
    gimbal_goto_via_zero(210.0f,0);
    for(int a=slot;a>-150;a--) {
        assert(gimbal_update(encoder(a),0)<0);
        if(a==0) assert(!gimbal_is_target_reached(encoder(a),0));
    }
    assert(gimbal_is_target_reached(encoder(210),0));
    assert(gimbal_update(encoder(194),0)>0);
}

int main(void) {
    gimbal_PID_init();
    through_zero(30);
    through_zero(60);
    puts("PASS GM continuous 210 -> 30/60 -> 210, through zero both ways, overshoot recovery");
    gimbal_goto_zero();
    /* 3 degrees spans 68.27 encoder counts on either side of zero. */
    assert(gimbal_is_target_reached(68,80));
    assert(gimbal_is_target_reached(8192-68,-80));
    assert(!gimbal_is_target_reached(69,0));
    assert(!gimbal_is_target_reached(8192-69,0));
    assert(!gimbal_is_target_reached(0,81));
    gimbal_goto_angle(60.0f);
    assert(gimbal_is_target_reached(1433,0));
    assert(!gimbal_is_target_reached(1434,0));
    gimbal_goto_angle(210.f);
    gimbal_track_angle(208.f);
    assert(gimbal_update(encoder(210),0)<0);
    gimbal_stop();
    gimbal_track_angle(60.f);
    assert(!gimbal_update(encoder(210),0));
    assert(!gimbal_is_target_reached(1365,0));
    puts("PASS competition GM6020 arrival +/-3 deg, wrap, speed and disarm");
    return 0;
}
