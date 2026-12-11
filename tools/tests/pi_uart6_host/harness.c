#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"
#include "pi_transport.h"
#include "pi_link.h"
static uint32_t tick=1000;
static uint16_t seq=1, wire_len;
static uint8_t *rx_ptr,*wire_ptr;
static int receive_fail,transmit_result,abort_fail,tx_count,ops_bytes,ops_errors;
static uint8_t s_uart1_rx_byte,s_pi_rx_byte;
static uint8_t s_ops_rx_recover,s_pi_rx_recover;
UART_HandleTypeDef huart1={USART1,0,0},huart3={USART3,0,0},huart6={USART6,0,0};
volatile control_mode_t g_control_mode;
volatile uint8_t g_auto_red_grab_done;
uint32_t HAL_GetTick(void) {return tick;}
uint8_t USB_CPI_IsConfigured(void) {return 0;} /* No USB cable; UART must still function. */
int USB_CPI_TrySend(const uint8_t *d,uint16_t n) {(void)d;(void)n;assert(!"UART mode must not use USB TX");return 1;}
void ops_nav_rx_byte_isr(uint8_t b,uint32_t t) {(void)b;(void)t;ops_bytes++;}
void ops_nav_rx_error_isr(void) {ops_errors++;}
void host_clear_uart_errors(UART_HandleTypeDef *h) {(void)h;}
int HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {
 assert(n==1);if(h!=&huart6)return 0;
 if(receive_fail){receive_fail=0;return HAL_ERROR;}rx_ptr=p;h->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;
}
int HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {(void)h;(void)p;(void)n;return HAL_OK;}
int HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
 if(abort_fail)return HAL_ERROR;
 h->RxState=HAL_UART_STATE_READY;return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {
 assert(h==&huart6);if(transmit_result)return transmit_result;
 assert(h->gState==HAL_UART_STATE_READY);wire_ptr=p;wire_len=n;tx_count++;h->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK;
}
#include "uart_dispatch_actual.inc"
static uint16_t crc16(const uint8_t *p,unsigned n) {
 uint16_t c=65535;while(n--){c^=(uint16_t)*p++<<8;for(unsigned i=0;i<8;i++)c=(uint16_t)((c<<1)^((c&32768)?0x1021:0));}return c;
}
static void tx_complete(void) {huart6.gState=HAL_UART_STATE_READY;}
static void byte_in(uint8_t b) {
 assert(rx_ptr && huart6.RxState==HAL_UART_STATE_BUSY_RX);*rx_ptr=b;huart6.RxState=HAL_UART_STATE_READY;
 HAL_UART_RxCpltCallback(&huart6);
}
static void frame(unsigned kind,const uint8_t *p,unsigned n,int bad) {
 uint8_t b[255]={0xa5,0x5a,1};uint16_t c;
 b[3]=kind;b[4]=seq;b[5]=seq>>8;seq++;b[6]=n;memcpy(b+7,p,n);c=crc16(b,n+7);
 b[n+7]=c;b[n+8]=c>>8;if(bad)b[n+8]^=1;
 tx_complete();for(unsigned i=0;i<n+9;i++)byte_in(b[i]);pi_link_process();
}
static void hb(void) {const uint8_t p[4]={0};frame(1,p,4,0);}
static void loc(int age,int bad) {
 uint8_t p[9]={0,0,1,0,1,50,0,40,0};p[0]=age;p[1]=age>>8;frame(7,p,9,bad);
}
static void setup(void) {
 pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);
 assert(!PI_UART6_IsReady());PI_UART6_ServiceReceive();assert(PI_UART6_IsReady());hb();
 assert(pi_link_heartbeat_online());assert(pi_link_request_task(PI_TASK_BLOCK));tx_complete();pi_link_process();
 assert(g_pi_task_info.state==PI_TASK_WAIT_ACK);
 assert(wire_ptr && wire_len>=10 && wire_ptr[3]==5 && wire_ptr[7]==2);
 uint8_t ack[5]={(uint8_t)g_pi_task_info.request_seq,(uint8_t)(g_pi_task_info.request_seq>>8),2,2,0};
 frame(8,ack,5,0);assert(g_pi_task_info.state==PI_TASK_ACTIVE);
 for(unsigned i=0;i<3;i++){tick+=50;loc(0,0);}
 pi_target_t t;pi_link_get_control_target(&t);assert(t.valid && t.dx==50 && t.dy==40);
}
static void no_resume(void) {
 pi_target_t t;hb();pi_link_get_control_target(&t);assert(!t.valid && g_pi_task_info.state!=PI_TASK_ACTIVE);
}
int main(int argc,char **argv) {
 assert(argc==2);const char *mode=argv[1];
 if(!strcmp(mode,"tx_copy") || !strcmp(mode,"tx_status") || !strcmp(mode,"rx_start")) {
  PI_UART6_ServiceReceive();assert(PI_UART6_IsReady());
  if(!strcmp(mode,"rx_start")) {
   receive_fail=1;huart6.RxState=HAL_UART_STATE_READY;PI_UART6_ServiceReceive();assert(!PI_UART6_IsReady());
   abort_fail=1;PI_UART6_ServiceReceive();assert(!PI_UART6_IsReady());abort_fail=0;
   PI_UART6_ServiceReceive();assert(PI_UART6_IsReady());
  } else {
   uint8_t a[65]={1,2,3},b[3]={4,5,6};
   assert(PI_UART6_TrySend(a,65)==1 && PI_UART6_TrySend(0,3)==1 && PI_UART6_TrySend(a,0)==1);
   transmit_result=HAL_BUSY;assert(PI_UART6_TrySend(a,3)==2);transmit_result=HAL_ERROR;
   assert(PI_UART6_TrySend(a,3)==1);transmit_result=HAL_OK;
   assert(PI_UART6_TrySend(a,3)==0);a[0]=99;assert(wire_len==3 && wire_ptr[0]==1);
   assert(PI_UART6_TrySend(b,3)==2 && wire_ptr[0]==1);tx_complete();
   assert(PI_UART6_TrySend(b,3)==0 && wire_ptr[0]==4);
  }
 } else {
  setup();
  if(!strcmp(mode,"protocol")) {
   char rows[8][22];pi_link_format_oled(rows,tick);assert(!strncmp(rows[0],"U6:",3));
   assert(g_pi_uart6_rx_bytes>50 && tx_count>0);
  } else if(!strcmp(mode,"timeout")) {
   tick+=1500;tx_complete();pi_link_process();pi_target_t t;pi_link_get_control_target(&t);
   assert(!t.valid && g_pi_task_info.state==PI_TASK_DISCONNECTED);no_resume();
  } else if(!strcmp(mode,"rx_error") || !strcmp(mode,"rx_rearm")) {
   uint32_t errors=g_pi_rx_errors;
   if(!strcmp(mode,"rx_error"))HAL_UART_ErrorCallback(&huart6);
   else {receive_fail=1;byte_in(0xa5);}
   assert(!PI_UART6_IsReady() && g_pi_rx_errors>errors && g_pi_uart6_rx_errors);
   pi_target_t t;pi_link_get_control_target(&t);assert(!t.valid);
   PI_UART6_ServiceReceive();tx_complete();pi_link_process();assert(PI_UART6_IsReady());no_resume();
  } else if(!strcmp(mode,"crc") || !strcmp(mode,"sequence") || !strcmp(mode,"age")) {
   pi_target_t before,after;pi_link_get_control_target(&before);
   tick+=10;
   if(!strcmp(mode,"crc"))loc(0,1);
   else if(!strcmp(mode,"age"))loc(500,0);
   else {seq=1;loc(0,0);}
   pi_link_get_control_target(&after);assert(after.last_rx_tick==before.last_rx_tick);
  } else if(!strcmp(mode,"ops_separate")) {
   uint32_t count=g_pi_uart6_rx_bytes;s_uart1_rx_byte=0x5c;HAL_UART_RxCpltCallback(&huart1);
   assert(ops_bytes==1 && count==g_pi_uart6_rx_bytes);HAL_UART_ErrorCallback(&huart1);assert(ops_errors);
  } else assert(!"unknown case");
 }
 printf("%s PASS\n",mode);return 0;
}
