/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本文件是项目USB适配配置，非底盘调参入口；USBD_DEBUG_LEVEL控制日志，接口/配置/类数量须匹配CDC描述符。
 * usbd_conf.c内USB中断优先级、FIFO容量和端点配置受FreeRTOS中断上限及USB库约束；PA11/PA12、VBUS感测为当前硬件配置。
 * USBD_SELF_POWERED/LPM和字符串容量见usbd_conf.h，修改须同步描述符及实际供电；本次只补说明，不改USB库或引脚。
 */
#ifndef CPI_USBD_CONF_H
#define CPI_USBD_CONF_H
#include "stm32f4xx_hal.h"
#include <string.h>
#define USE_USB_FS
#define USBD_MAX_NUM_INTERFACES 2U
#define USBD_MAX_NUM_CONFIGURATION 1U
#define USBD_MAX_STR_DESC_SIZ 256U
#define USBD_SELF_POWERED 1U
#define USBD_DEBUG_LEVEL 0U
#define USBD_LPM_ENABLED 0U
#define USBD_MAX_SUPPORTED_CLASS 1U
void *USB_CPI_Alloc(uint32_t size);
void USB_CPI_Free(void *ptr);
#define USBD_malloc USB_CPI_Alloc
#define USBD_free USB_CPI_Free
#define USBD_memset memset
#define USBD_memcpy memcpy
#define USBD_Delay HAL_Delay
#define USBD_UsrLog(...)
#define USBD_ErrLog(...)
#define USBD_DbgLog(...)
#endif
