/* No hardware: reuse the host UART HAL and actual USART callback dispatcher. */
#define main unused_uart6_test_main
#include "../pi_uart6_host/harness.c"
#undef main
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
int main(void) {
#ifdef _WIN32
 _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
#endif
 pi_filter_config_t cfg={320,240,12};pi_link_configure_filter(&cfg);PI_UART6_ServiceReceive();hb();
 for(unsigned code=0;code<4;code++) {
  assert(pi_link_request_task((pi_task_code_t)code));tx_complete();pi_link_process();
  assert(g_pi_task_info.state==PI_TASK_WAIT_ACK && wire_ptr && wire_len);
  uint8_t n[2]={(uint8_t)wire_len,(uint8_t)(wire_len>>8)}, response[255];
  assert(fwrite(n,1,2,stdout)==2 && fwrite(wire_ptr,1,wire_len,stdout)==wire_len);fflush(stdout);
  assert(fread(n,1,2,stdin)==2);unsigned length=n[0]|((unsigned)n[1]<<8);
  assert(length<=sizeof(response) && fread(response,1,length,stdin)==length);
  tx_complete();for(unsigned i=0;i<length;i++)byte_in(response[i]);pi_link_process();
  assert(g_pi_task_info.state==PI_TASK_ACTIVE && g_pi_task_info.active_known && g_pi_task_info.active_task==code);
 }
 return 0;
}
