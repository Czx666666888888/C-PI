/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本文件没有独立导航增益；CPI_OPS_NAV_ENABLE在robot_control_config.h选择USART1的OPS/历史CRSF接收。
 * USART1 OPS为115200 8N1，须与OPS platform.c的USART2一致；历史CRSF波特率不同，不能同时接入。
 * USART3接收接口保留但当前Pi使用USB CDC，MAIN_Task不启动此串口；DBUS不能按普通TTL接线。
 * 初始化中的BaudRate/引脚/中断优先级属于外设配置，调整需双方和硬件一致，本次不改。
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart3;

extern UART_HandleTypeDef huart6;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART3_UART_Init(void);
void MX_USART6_UART_Init(void);

/* USER CODE BEGIN Prototypes */
void OPS_UART_ServiceReceive(void);
void PI_UART_ServiceReceive(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

