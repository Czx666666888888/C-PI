#pragma once
#include <stdint.h>
#define USART1 ((void *)1)
#define USART3 ((void *)3)
#define USART6 ((void *)6)
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
#define HAL_UART_STATE_READY 0
#define HAL_UART_STATE_BUSY_RX 1
#define HAL_UART_STATE_BUSY_TX 2
typedef int HAL_StatusTypeDef;
typedef struct {void *Instance;uint32_t RxState,gState;} UART_HandleTypeDef;
extern UART_HandleTypeDef huart1,huart3,huart6;
int HAL_UART_Receive_IT(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_Receive_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_AbortReceive(UART_HandleTypeDef *);
void host_clear_uart_errors(UART_HandleTypeDef *);
#define __HAL_UART_CLEAR_OREFLAG(h) host_clear_uart_errors(h)
