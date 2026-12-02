/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * SG90_SetAngle(angle)输入度，软件钳位±90；初始PWM比较值1500，中位；当前换算实际为1500+angle*1000/90。
 * 按现有TIM1的1us计数，当前公式对应500..2500us，不是正文旧注释声称的1000..2000us；这里只说明实际代码，不修改行程。
 * 具体夹爪三档角度在freertos.c的TOWER_GRIP_ANGLE_*；PWM频率由tim.c配置，修改换算须与计数时钟和舵机行程一致。
 */
#ifndef SG90_H
#define SG90_H

#include "main.h"
#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
// Function prototypes
void SG90_Init(void);
void SG90_SetAngle(int16_t angle);

#endif // SG90_H