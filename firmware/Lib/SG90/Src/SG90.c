#include "sg90_pulse.h"
#include "SG90.h"
#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include "gpio.h"

void SG90_Init(void)
{
    /* TIM1 CH1 on PE9: configured at 50Hz PWM in CubeMX.
       PSC=167, Period=19999 → 168MHz/(168*20000)=50Hz
       Pulse endpoints are defined in sg90_pulse.h. */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SG90_CENTER_US);
}

/* Dedicated KEY test: preload the requested pulse before enabling output,
 * so the initial 1500 us center pulse is never sent. TIM1 is idle here. */
HAL_StatusTypeDef SG90_StartAtAngle(int16_t angle)
{
    SG90_SetAngle(angle);
    htim1.Instance->EGR = TIM_EGR_UG;
    return HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
}

void SG90_SetAngle(int16_t angle)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sg90_pulse_us(angle));
}
