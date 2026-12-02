/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define SG90_MAX_ANGLE_DEG 90 /* 允许角度绝对值，度 */
#define SG90_CENTER_US 1500 /* 中位脉宽，us，TIM1保持1us计数 */
#define SG90_SPAN_US 1000 /* ±90度对应的单侧脉宽跨度，us */
#define SG90_SCALE_DEG 90 /* 脉宽标定角度，度；独立于允许角度限位 */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "SG90.h"
#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include "gpio.h"

void SG90_Init(void)
{
    /* TIM1 CH1 on PE9: configured at 50Hz PWM in CubeMX.
       PSC=167, Period=19999 → 168MHz/(168*20000)=50Hz
       Pulse range: 1000(1ms=-90°) ~ 1500(1.5ms=0°) ~ 2000(2ms=+90°) */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SG90_CENTER_US);
}

void SG90_SetAngle(int16_t angle)
{
    if (angle > SG90_MAX_ANGLE_DEG) angle = SG90_MAX_ANGLE_DEG;
    if (angle < -SG90_MAX_ANGLE_DEG) angle = -SG90_MAX_ANGLE_DEG;
    uint16_t pulse = (uint16_t)(SG90_CENTER_US + ((int32_t)angle * SG90_SPAN_US) / SG90_SCALE_DEG);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}
