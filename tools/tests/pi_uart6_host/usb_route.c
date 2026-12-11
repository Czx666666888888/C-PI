#include <assert.h>
#include <stdint.h>
#include "robot_control_config.h"
static unsigned received,disconnected;
static int hUsbDeviceFS;
static uint32_t rx_memory[16];
#define USBD_OK 0
void pi_link_disconnect_isr(void) {disconnected++;}
void pi_link_rx_byte_isr(uint8_t b) {(void)b;received++;}
static void USBD_CDC_SetRxBuffer(int *h,uint8_t *p) {(void)h;(void)p;}
static void USBD_CDC_ReceivePacket(int *h) {(void)h;}
#include "usb_route_actual.inc"
int main(void) {
 uint8_t b[3]={1,2,3};uint32_t n=3;cdc_receive(b,&n);cdc_deinit();
 assert(received==(CPI_PI_UART6_ENABLE?0U:3U));assert(disconnected==(CPI_PI_UART6_ENABLE?0U:1U));return 0;
}
