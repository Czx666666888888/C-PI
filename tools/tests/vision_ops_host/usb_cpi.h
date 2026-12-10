#pragma once
#include <stdint.h>
#define __DMB() ((void)0)
uint32_t HAL_GetTick(void);
int USB_CPI_TrySend(const uint8_t *data, uint16_t length);
uint8_t USB_CPI_IsConfigured(void);
