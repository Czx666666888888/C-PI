#ifndef PI_TRANSPORT_H
#define PI_TRANSPORT_H
#include <stdint.h>
#include "robot_control_config.h"
/* MAIN_Task only; nonblocking TX: 0=accepted, 2=busy, 1=error/not ready.
 * IsReady means RX armed, NOT proof that a Pi is connected; heartbeat gates motion. */
void PI_UART6_ServiceReceive(void);
uint8_t PI_UART6_IsReady(void);
int PI_UART6_TrySend(const uint8_t *data, uint16_t length);
void PI_UART6_RxComplete(void); /* USART6 RX callback only */
void PI_UART6_RxError(void);    /* USART6 error callback only */
extern volatile uint32_t g_pi_uart6_rx_bytes, g_pi_uart6_rx_errors;
#if CPI_PI_UART6_ENABLE
#define PI_TRANSPORT_NAME "U6"
#define PI_Transport_IsReady PI_UART6_IsReady
#define PI_Transport_TrySend PI_UART6_TrySend
#else
#include "usb_cpi.h"
#define PI_TRANSPORT_NAME "USB"
#define PI_Transport_IsReady USB_CPI_IsConfigured
#define PI_Transport_TrySend USB_CPI_TrySend
#endif
#endif
