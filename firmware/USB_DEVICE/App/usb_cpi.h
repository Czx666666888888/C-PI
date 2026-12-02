/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef USB_CPI_H
#define USB_CPI_H
#include "main.h"
void USB_CPI_Init(void);
int USB_CPI_Send(const uint8_t *data, uint16_t length);
/* MAIN_Task only: 0=queued, 1=unavailable/error, 2=busy. Never waits. */
int USB_CPI_TrySend(const uint8_t *data, uint16_t length);
uint8_t USB_CPI_IsConfigured(void);
#endif
