/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef SG90_H
#define SG90_H

#include "main.h"
#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
// Function prototypes
void SG90_Init(void);
HAL_StatusTypeDef SG90_StartAtAngle(int16_t angle);
void SG90_SetAngle(int16_t angle);

#endif // SG90_H
