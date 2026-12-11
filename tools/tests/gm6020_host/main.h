#pragma once
#include <stdint.h>
#include <stdbool.h>
#define __IO volatile
#define __DMB() ((void)0)
#include "stm32f4xx_hal_can.h"
uint32_t HAL_GetTick(void);
extern uint32_t host_primask;
static inline uint32_t __get_PRIMASK(void) { return host_primask; }
static inline void __disable_irq(void) { host_primask=1; }
static inline void __set_PRIMASK(uint32_t mask) { host_primask=mask; }
