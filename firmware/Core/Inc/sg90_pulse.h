#ifndef SG90_PULSE_H
#define SG90_PULSE_H
#include <stdint.h>

/* Command range and measured PWM endpoints are independent. Keep the old
 * 500 us endpoint until a wider close stroke has been physically calibrated. */
#define SG90_MIN_ANGLE_DEG (-120)
#define SG90_MAX_ANGLE_DEG 90
#define SG90_MIN_US 500
#define SG90_CENTER_US 1500
#define SG90_MAX_US 2500

static inline uint16_t sg90_pulse_us(int16_t angle) {
    int32_t pulse;
    if(angle<SG90_MIN_ANGLE_DEG) angle=SG90_MIN_ANGLE_DEG;
    if(angle>SG90_MAX_ANGLE_DEG) angle=SG90_MAX_ANGLE_DEG;
    pulse=SG90_CENTER_US+(int32_t)angle*1000/90;
    if(pulse<SG90_MIN_US) pulse=SG90_MIN_US;
    if(pulse>SG90_MAX_US) pulse=SG90_MAX_US;
    return (uint16_t)pulse;
}
#endif
