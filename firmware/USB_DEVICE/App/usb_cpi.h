/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * usb_cpi.c中USB_CPI_Send忙等待上限10ms、osDelay(1)ms为任务发送等待时序，TrySend不等待。
 * rx_memory/tx_memory各16个uint32_t即64字节，依USB FS端点包长；class_memory按CDC类结构自动算，不能独立缩小。
 * line_coding默认115200/8N1仅是CDC主机元数据，不改变USB总线速度；实际Pi协议时序/超时见pi_link.c。
 */
#ifndef USB_CPI_H
#define USB_CPI_H
#include "main.h"
void USB_CPI_Init(void);
int USB_CPI_Send(const uint8_t *data, uint16_t length);
/* MAIN_Task only: 0=queued, 1=unavailable/error, 2=busy. Never waits. */
int USB_CPI_TrySend(const uint8_t *data, uint16_t length);
uint8_t USB_CPI_IsConfigured(void);
#endif
