#include "pi_transport.h"
#include "usart.h"
#include "pi_link.h"
#include <string.h>

/* Dedicated UART6 buffers: pi_link rebuilds its packet while a previous TX is busy. */
#if CPI_PI_UART6_ENABLE
static uint8_t rx_byte;
static uint8_t tx_buffer[64];
#endif
static volatile uint8_t recover;
volatile uint32_t g_pi_uart6_rx_bytes, g_pi_uart6_rx_errors;

uint8_t PI_UART6_IsReady(void) {
    return (uint8_t)(CPI_PI_UART6_ENABLE && huart6.Instance==USART6 && !recover &&
                    huart6.RxState==HAL_UART_STATE_BUSY_RX);
}
void PI_UART6_RxError(void) {
    recover=1U;g_pi_uart6_rx_errors++;
    pi_link_rx_error_isr();
    pi_link_disconnect_isr(); /* Retire old task/target session, no motion auto-resume. */
}
void PI_UART6_ServiceReceive(void) {
#if CPI_PI_UART6_ENABLE
    if(huart6.Instance!=USART6) return;
    if(recover) {
        if(HAL_UART_AbortReceive(&huart6)!=HAL_OK) return;
        __HAL_UART_CLEAR_OREFLAG(&huart6);
        recover=0U;
    }
    if(huart6.RxState==HAL_UART_STATE_READY && HAL_UART_Receive_IT(&huart6,&rx_byte,1U)!=HAL_OK)
        PI_UART6_RxError();
#endif
}
void PI_UART6_RxComplete(void) {
#if CPI_PI_UART6_ENABLE
    uint8_t byte=rx_byte;
    g_pi_uart6_rx_bytes++;
    if(HAL_UART_Receive_IT(&huart6,&rx_byte,1U)!=HAL_OK) { PI_UART6_RxError();return; }
    pi_link_rx_byte_isr(byte);
#endif
}
int PI_UART6_TrySend(const uint8_t *data, uint16_t length) {
#if CPI_PI_UART6_ENABLE
    HAL_StatusTypeDef result;
    if(!PI_UART6_IsReady() || !data || !length || length>sizeof(tx_buffer)) return 1;
    if(huart6.gState!=HAL_UART_STATE_READY) return 2;
    memcpy(tx_buffer,data,length);
    result=HAL_UART_Transmit_IT(&huart6,tx_buffer,length);
    return result==HAL_OK?0:result==HAL_BUSY?2:1;
#else
    (void)data;(void)length;return 1;
#endif
}
