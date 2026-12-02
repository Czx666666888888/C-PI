"""Compile actual task/UART callback bodies with synthetic HAL/RTOS.
Checks protocol routing and single task ownership, not physical pin connectivity.
"""
import ctypes
from pathlib import Path
import shutil
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[2]


class OpsWiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which('gcc'):
            raise unittest.SkipTest('GCC is required')
        out = ROOT/'.local/ops-wiring-tests'
        out.mkdir(exist_ok=True)
        freertos = (ROOT/'firmware/Core/Src/freertos.c').read_text(encoding='utf-8')
        tasks = ''
        for n in (4, 6):
            start = freertos.index(f'void StartTask0{n}(void const * argument)\n{{')
            end = freertos.index(f'  /* USER CODE END StartTask0{n} */', start)
            tasks += freertos[start:end]+'\n}\n'
        uart = (ROOT/'firmware/Core/Src/usart.c').read_text(encoding='utf-8')
        uart = uart.split('/* USER CODE BEGIN 1 */', 1)[1].split('/* USER CODE END 1 */', 1)[0]
        code = r'''
#include <setjmp.h>
#include <stdbool.h>
#include "robot_control_config.h"
#include "pi_link.h"
#include "ops_navigation.c"
#define USART1 ((void*)1)
#define USART3 ((void*)3)
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
typedef struct { void *Instance; int RxState; } UART_HandleTypeDef;
static UART_HandleTypeDef huart1={USART1,0},huart3={USART3,0};
static uint8_t s_uart1_rx_byte,s_pi_rx_byte;
static volatile uint8_t s_ops_rx_recover,s_pi_rx_recover;
static uint32_t tick;
static int abort_calls,it_calls,pi_bytes,pi_errors,fail_rx;
uint32_t HAL_GetTick(void){return tick;}
static int HAL_UART_Receive_IT(UART_HandleTypeDef*h,uint8_t*p,int n){
 (void)p;(void)n;it_calls++;h->RxState=1;return fail_rx?1:0;
}
static int HAL_UART_Receive_DMA(UART_HandleTypeDef*h,uint8_t*p,int n){(void)p;(void)n;h->RxState=1;return 0;}
static int HAL_UART_AbortReceive(UART_HandleTypeDef*h){abort_calls++;h->RxState=0;return 0;}
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)(h))
static void pi_link_rx_byte_isr(uint8_t b){(void)b;pi_bytes++;}
static void pi_link_rx_error_isr(void){pi_errors++;}
'''
        # Avoid conflicting extern declarations; the PI callbacks remain inert counters.
        code = code.replace('static void pi_link_rx_', 'void pi_link_rx_')
        code += uart
        code += r'''
volatile control_mode_t g_control_mode;
static uint8_t g_tower_mode_active,g_chassis_ready=1;
static int hcan1,external_mode,iteration,script,failed,nonzero,gm_nonzero;
static float last_x,last_y,last_z;
static jmp_buf escape;
static void chassis_set_external_pose_control(int enable){external_mode=enable;}
static void chassis_set_target(float x,float y,float z){last_x=x;last_y=y;last_z=z;if(x||y||z)nonzero++;}
static void set_GM6020_motor_voltage(void*h,int voltage){(void)h;if(voltage)gm_nonzero++;}
static void feed_pose(void){
 uint8_t p[14]={0x5c};p[13]=crc8(p,13);
 for(int i=0;i<14;i++)ops_nav_rx_byte_isr(p[i],tick);
}
static void osDelay(int ms){
 tick+=(uint32_t)ms;
 if(script==1){
  switch(iteration++){
   case 0: if(last_x||last_y||last_z)failed++;feed_pose();feed_pose();break;
   case 1: if(last_x||last_y||last_z)failed++;g_ops_goal.y_m=.2f;g_ops_goal.command=1;g_ops_goal.request_id=1;break;
   case 2: if(last_x<=0||last_y!=0)failed++;ops_nav_rx_error_isr();break;
   case 3: if(last_x||last_y||last_z)failed++;feed_pose();feed_pose();break;
   case 4: if(last_x||last_y||last_z)failed++;g_ops_goal.x_m=-.2f;g_ops_goal.y_m=0;g_ops_goal.request_id=2;break;
   case 5: if(last_y>=0||last_x!=0)failed++;g_chassis_ready=0;break;
   case 6: if(last_x||last_y||last_z)failed++;g_chassis_ready=1;feed_pose();feed_pose();break;
   default: if(last_x||last_y||last_z)failed++;longjmp(escape,1);
  }
 }else if(script==3){
  switch(iteration++){
   case 0: if(last_x||last_y||last_z)failed++;feed_pose();feed_pose();break;
   case 1: if(g_ops_goal.request_id)failed++;tick+=90;feed_pose();break;
   case 2: if(g_ops_goal.request_id)failed++;tick+=90;feed_pose();break;
   case 3: if(last_x||last_y||last_z||!g_ops_debug_y10cm_request_id)failed++;break;
   case 4: if(last_x<=0||last_x>.1001f||last_y||last_z||g_ops_nav.target_x_m||fabsf(g_ops_nav.target_y_m-.1f)>1e-6f)failed++;ops_nav_rx_error_isr();break;
   case 5: if(last_x||last_y||last_z)failed++;feed_pose();feed_pose();break;
   default: if(last_x||last_y||last_z||g_ops_goal.request_id!=1||g_ops_debug_key_state!=2)failed++;longjmp(escape,1);
  }
 }else if(++iteration==2)longjmp(escape,1);
}
'''
        code += tasks
        code += r'''
int test_actual_ops_task(void){
 script=1;g_ops_goal.max_speed_mps=.15f;g_ops_goal.max_wz_radps=.4f;g_ops_goal.timeout_ms=10000;
 if(!setjmp(escape))StartTask04(0);
 return failed||!external_mode||g_control_mode!=CONTROL_MODE_AUTO||nonzero!=2;
}
int test_key_task(void){
 head=tail=0;rx_fault_epoch=seen_fault_epoch=0;used=have_pose=streak=running=arming=settling=relative_pending=0;
 key_waiting=key_stable=0;g_ops_debug_y10cm_trigger=g_ops_debug_y10cm_request_id=0;
 memset((void*)&g_ops_pose,0,sizeof(g_ops_pose));memset((void*)&g_ops_nav,0,sizeof(g_ops_nav));
 memset((void*)&g_ops_goal,0,sizeof(g_ops_goal));
 tick=iteration=failed=nonzero=0;script=3;g_chassis_ready=1;
 if(!setjmp(escape))StartTask04(0);
 return failed||nonzero!=1;
}
int test_actual_disabled_tower(void){
 script=2;iteration=0;
 if(!setjmp(escape))StartTask06(0);
 return gm_nonzero||g_tower_mode_active;
}
int test_actual_uart_callbacks(void){
 float x,y,z;uint8_t p[14]={0x5c};
 head=tail=0;seen_fault_epoch=rx_fault_epoch=0;used=have_pose=streak=running=arming=0;
 memset((void*)&g_ops_pose,0,sizeof(g_ops_pose));g_ops_goal.request_id=g_ops_nav.ack_id;
 p[13]=crc8(p,13);tick=100;
 for(int n=0;n<2;n++)for(int i=0;i<14;i++){
  s_uart1_rx_byte=p[i];HAL_UART_RxCpltCallback(&huart1);
 }
 ops_nav_step(tick,1,&x,&y,&z);
 if(!g_ops_pose.valid||g_ops_pose.frames!=2)return 1;
 HAL_UART_ErrorCallback(&huart1);
 if(!s_ops_rx_recover)return 2;
 OPS_UART_ServiceReceive();
 if(s_ops_rx_recover||abort_calls!=1||it_calls<29)return 3;
 ops_nav_step(tick,1,&x,&y,&z);if(g_ops_pose.valid)return 4;
 s_pi_rx_byte=42;HAL_UART_RxCpltCallback(&huart3);HAL_UART_ErrorCallback(&huart3);
 if(pi_bytes!=1||pi_errors!=1||!s_pi_rx_recover)return 5;
 return 0;
}
'''
        source = out/'harness.c'
        source.write_text(code, encoding='utf-8')
        dll = out/'ops_wiring.dll'
        subprocess.run(['gcc', '-std=c99', '-shared', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                        '-I'+str(ROOT/'tests/firmware/stubs'), '-I'+str(ROOT/'firmware/Core/Inc'),
                        '-I'+str(ROOT/'firmware/Core/Src'), str(source), '-o', str(dll), '-lm'], check=True)
        cls.c = ctypes.CDLL(str(dll))

    def test_actual_uart_task_owns_motion_and_stops_on_fault(self):
        self.assertEqual(self.c.test_actual_ops_task(), 0)

    def test_key_gate_task_submits_once_and_fault_does_not_restart(self):
        self.assertEqual(self.c.test_key_task(), 0)

    def test_tower_task_does_not_actuate_in_ops_mode(self):
        self.assertEqual(self.c.test_actual_disabled_tower(), 0)

    def test_uart1_routes_ops_and_uart3_callback_is_preserved(self):
        self.assertEqual(self.c.test_actual_uart_callbacks(), 0)


if __name__ == '__main__':
    unittest.main()
