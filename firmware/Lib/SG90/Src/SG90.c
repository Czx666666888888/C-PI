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

/* Competition only, once before TIM1 starts. Latch the requested first
 * pulse instead of letting the CubeMX neutral preload reach the claw. */
uint8_t SG90_StartAtAngle(int16_t angle)
{
    SG90_SetAngle(angle);
    if(HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE)!=HAL_OK) return 0U;
    return (uint8_t)(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1)==HAL_OK);
}

void SG90_SetAngle(int16_t angle)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sg90_pulse_us(angle));
}
