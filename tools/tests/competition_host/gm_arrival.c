#include "6020_pid.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>

uint8_t gm6020_get_feedback(moto_info_t *info, uint32_t *epoch) {
    (void)info;
    if(epoch) *epoch=1U;
    return 1U;
}

int main(void) {
    gimbal_PID_init();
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
    gimbal_stop();
    assert(!gimbal_is_target_reached(1365,0));
    puts("PASS competition GM6020 arrival +/-3 deg, wrap, speed and disarm");
    return 0;
}
