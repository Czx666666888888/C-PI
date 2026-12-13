/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define CHASSIS_LOOP_DT_S      0.002f /* 底盘更新dt，s；与底盘任务周期同步 */
#define CHASSIS_FORWARD_SPEED  0.25f /* 历史蓝色动作速度，m/s */

/* ── 遥控(CRSF)通道映射: 按遥控器通道顺序调整 (0 起) ──
 * 实测通道值:
 *   CH0 左右平移    居中=0992
 *   CH1 前进/后退   居中=0992
 *   CH2 油门/转速   停=0174, 满=1811 (非回中)
 *   CH3 旋转        居中=0992
 *   CH4 夹爪舵机    三段拨杆(191/997/1792)
 *   CH5 电机6       三段拨杆(191/997/1792) */
#define REMOTE_CH_STRAFE    0    /* 左右平移方向 (vy) */
#define REMOTE_CH_FORWARD   1    /* 前进/后退方向 (vx) */
#define REMOTE_CH_THROTTLE  2    /* 油门: 全局速度 174=停 1811=满速 */
#define REMOTE_CH_ROTATE    3    /* 旋转 (wz) */
#define REMOTE_CH_ARM       4    /* 通道5: 夹爪舵机三段拨杆 (原解锁开关, 已废弃) */

#define REMOTE_SIGN_VX      1.0f  /* 前进方向反了改 -1.0f */
#define REMOTE_SIGN_VY      1.0f
#define REMOTE_SIGN_WZ      -1.0f /* 自转方向: 摇杆左→车体左转(逆时针) */

#define REMOTE_MAX_VX       1.2f  /* 与底盘上限 g_max_vx 一致 */
#define REMOTE_MAX_VY       1.2f /* 历史遥控横移限速，m/s */
#define REMOTE_MAX_WZ       4.0f /* 历史遥控角速限制，rad/s */
#define REMOTE_DEADZONE     0.05f /* 历史遥控归一化死区，无量纲 */
#define REMOTE_LINK_TIMEOUT_MS  500   /* 掉线判据 */

/* 油门(非回中)零点和量程 */
#define REMOTE_THROTTLE_MIN     174
#define REMOTE_THROTTLE_RANGE   1637   /* = CRSF_CH_MAX(1811) - 174 */
#define REMOTE_THROTTLE_DEADZONE  40   /* 油门死区: <174+40 视为完全停止(防蠕动) */

/* ── 塔吊(塔吊)遥控: CH7 开关切换模式, 油门→升降(电机#5), CH3→旋转(6020) ── */
#define REMOTE_CH_MODE        6    /* CH7 开关: 拨动后切换塔吊模式 */
#define REMOTE_MODE_THRESHOLD 1500 /* >1500 视为塔吊模式 */

#define TOWER_LIFT_MOTOR_ADDR  5U        /* 升降电机(张大头 X_V2 #5)地址 */
#define TOWER_LIFT_MAX_RPM     750.0f    /* 升降最大转速(RPM): 原 500 提高到 1.5 倍 */
#define TOWER_LIFT_ACC_RPMPS   500U      /* 升降加减速(RPM/s) */
#define TOWER_LIFT_DIR_UP      0U        /* 前进(升)方向: 0=CW, 1=CCW。方向反了把 UP/DOWN 两值互换 */
#define TOWER_LIFT_DIR_DOWN    1U        /* 后退(降)方向 */
#define TOWER_ROTATE_MAX_RPM   120.0f    /* 6020 旋转最大转速 */
#define TOWER_ROTATE_SIGN      -1.0f     /* 旋转方向反了改 +1.0f */
#define TOWER_HOLD_ANGLE_KP    0.8f      /* 锁位外环: 位置误差→转速指令 (RPM/count) */
#define TOWER_HOLD_DAMP        0.5f      /* 锁位外环速度阻尼 (转速指令 RPM / 实测 RPM) */
#define TOWER_HOLD_MAX_SPEED   150.0f    /* 锁位最大纠偏转速 (RPM) */
#define TOWER_HOLD_ERR_MAX     2048.0f   /* 锁位位置误差钳位(±90°) */

/* ── 夹爪舵机(SG90, PE9/TIM1_CH1): CH5(通道5=idx4) 三段拨杆 → 三档角度 ──
 * 实测拨杆三值: 0191 / 0997 / 1792。阈值取相邻两档中点。 */
#define TOWER_GRIP_CH_INDEX    REMOTE_CH_ARM  /* 通道5 = idx4 (复用 REMOTE_CH_ARM) */
#define TOWER_GRIP_LOW_TH      600    /* <600  判为下段 191 */
#define TOWER_GRIP_HIGH_TH     1300   /* >1300 判为上段 1792 */
#define TOWER_GRIP_ANGLE_LOW   (-80)  /* 下段 191 → 夹爪闭合(抓取) */
#define TOWER_GRIP_ANGLE_MID   (-40)  /* 中位 997 → 夹爪半开 */
#define TOWER_GRIP_ANGLE_HIGH  (0)    /* 上段 1792 → 夹爪张开 */

/* ── 电机6(张大头 X_V2 电机 #6): 通道6=idx5 三段拨杆 → 三态控制 ──
 * 遥控器把三段拨杆映射到通道6, 实测值同通道5: 0191 / 0997 / 1792。
 *   0191 → 正方向缓速;  0997 → 停止并自锁;  1792 → 反方向缓速。
 * 该通道代码里原为空闲, 与夹爪舵机(通道5)互不影响。 */
#define REMOTE_CH_MOTOR6      5U   /* 通道6 = idx5 (空闲通道) */
#define MOTOR6_ADDR           6U   /* CAN 总线电机地址 */
#define MOTOR6_SLOW_RPM       20.0f  /* 缓速转速(RPM): 啮合阻力不均匀, 已降三次(200→60→30→20),
                                          速度越低扭矩余量越大, 齿条遇紧点越不易被拖慢 */
#define MOTOR6_ACC_RPMPS      100U   /* 加减速(RPM/s): 缓加速, 起步更平稳 */
#define MOTOR6_MAX_CURRENT_MA 6000U  /* 闭环模式最大电流(mA), 与底盘四轮一致(可调) */
#define MOTOR6_DIR_FWD        0U   /* 正方向: 0=CW, 1=CCW。方向反了把 FWD/REV 两值互换 */
#define MOTOR6_DIR_REV        1U   /* 反方向 */
#define MOTOR6_SW_LOW_TH      600U  /* <600  判为下段 191 → 正方向 */
#define MOTOR6_SW_HIGH_TH     1300U /* >1300 判为上段 1792 → 反方向 */

/* 通道原始值(中位 992)归一化到 [-1,1], 带死区 */
#define REMOTE_NORM(ch, out)                                         \
    do {                                                             \
        int32_t _d = (int32_t)(ch) - CRSF_CH_CENTER;                 \
        float   _v = (float)_d / REMOTE_STICK_SCALE;                             \
        if (_v >  1.0f) { _v =  1.0f; }                              \
        if (_v < -1.0f) { _v = -1.0f; }                              \
        if (_v > -REMOTE_DEADZONE && _v < REMOTE_DEADZONE) { _v = 0.0f; } \
        (out) = _v;                                                  \
    } while (0)

/* 油门(非回中)归一化: 174+死区以下→0.0, 1811→1.0 */
#define REMOTE_THROTTLE_NORM(ch, out)                                 \
    do {                                                              \
        int32_t _t = (int32_t)(ch) - REMOTE_THROTTLE_MIN - REMOTE_THROTTLE_DEADZONE; \
        float   _v = (float)_t / (float)(REMOTE_THROTTLE_RANGE - REMOTE_THROTTLE_DEADZONE); \
        if (_v < 0.0f) { _v = 0.0f; }                                 \
        if (_v > 1.0f) { _v = 1.0f; }                                 \
        (out) = _v;                                                   \
    } while (0)
#define TASK_CHASSIS_PERIOD_MS 2 /* 底盘任务间隔，ms；与CHASSIS_LOOP_DT_S同步 */
#define TASK_NAV_PERIOD_MS 10 /* 导航/历史遥控任务间隔，ms */
#define TASK_PI_PERIOD_MS 2 /* Pi通信任务间隔，ms */
#define TASK_OLED_PERIOD_MS 50 /* OLED刷新间隔，ms */
#define TASK_HEADING_KP 3.0f /* 内部航向环初始化P增益 */
#define TASK_ROTATION_HOLD_KP 1.5f /* 内部旋转中心保持P，1/s */
#define BLUE_ACTION_LIMIT_MS 1000U /* 历史蓝色前进最长持续，ms */
#define TASK_DEFAULTTASK_PRIORITY osPriorityNormal /* 任务优先级 */
#define TASK_DEFAULTTASK_STACK 256 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_CHASSIS_TASK_PRIORITY osPriorityHigh /* 任务优先级 */
#define TASK_CHASSIS_TASK_STACK 512 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_OUTPUT_TASK_PRIORITY osPriorityLow /* 任务优先级 */
#define TASK_OUTPUT_TASK_STACK 128 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_UART_RX_TASK_PRIORITY osPriorityAboveNormal /* 任务优先级 */
#define TASK_UART_RX_TASK_STACK 256 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_MAIN_TASK_PRIORITY osPriorityNormal /* 任务优先级 */
#define TASK_MAIN_TASK_STACK 256 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_TOWER_TASK_PRIORITY osPriorityNormal /* 任务优先级 */
#define TASK_TOWER_TASK_STACK 256 /* 栈容量，单位依CMSIS-RTOS实现 */
#define TASK_CAN_RECOVERY_MS 10 /* CAN停止后的恢复等待，ms */
#define TASK_TOWER_PERIOD_MS 10 /* 塔吊任务间隔，ms */
#define TASK_TOWER_DISABLED_MS 20 /* OPS模式下塔吊禁用分支间隔，ms */
#define TASK_CAN_ERROR_MS 20 /* CAN错误等待，ms */
#define TASK_INIT_SETTLE_MS 50 /* 底盘初始化阶段等待，ms */
#define TASK_OUTPUT_PERIOD_MS 1000 /* 输出空闲任务周期，ms */
#define TASK_UNUSED_PERIOD_MS 2 /* 预留任务间隔，ms */
#define REMOTE_STICK_SCALE 820.0f /* 遥控摇杆归一化量程，原始count */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "chassis.h"
#include "chassis_can.h"
#include "X_V2.h"
#include "visual_y_align.h"
#include "visual_xy_test.h"
#include "pi_transport.h"
#include "can.h"
#include "bsp_can.h"
#include "6020_pid.h"
#include "OLED.h"
#include "bsp_adc.h"
#include "ist8310driver.h"
#include "BMI088driver.h"
#include "crsf.h"
#include "SG90.h"
#include "sg90_pulse.h"
#include "pi_link.h"
#include "robot_control_config.h"
#include "ops_navigation.h"
#include "competition.h"
#include "id6_position_test.h"
#include <string.h>
#include "usart.h"
#if CPI_SG90_POSITION_TEST
static volatile uint8_t sg90_test_status;
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static volatile uint8_t g_chassis_ready = 0U; /* 完成原底盘初始化后才允许蓝色前进。 */
volatile control_mode_t g_control_mode = CONTROL_MODE_AUTO;
volatile uint8_t g_auto_red_grab_done = 0U;
volatile uint8_t g_tower_mode_active = 0U; /* 塔吊模式激活: 1=底盘任务停发CAN, 交 TOWER_Task 独占总线 */
extern pid_struct_t gimbal_yaw_speed_pid;  /* 6020 速度环 PID (塔吊旋转用) */
volatile int16_t g_6020_voltage_cmd = 0;   /* 最近一拍下发给 6020 的电压指令(诊断: OLED 塔吊模式第3行) */
/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId Chassis_TaskHandle;
osThreadId Output_TaskHandle;
osThreadId UART_RX_TaskHandle;
osThreadId MAIN_TaskHandle;
osThreadId TOWER_TaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* GM6020 辅助函数 — 暂时禁用，恢复 TOWER_Task 时解开 */
#if 0
static void gimbal_hold_control(uint32_t ms);
static void gimbal_wait_reached(uint32_t timeout_ms);
#endif
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);
void StartTask04(void const * argument);
void StartTask05(void const * argument);
void StartTask06(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, TASK_DEFAULTTASK_PRIORITY, 0, TASK_DEFAULTTASK_STACK);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of Chassis_Task */
  osThreadDef(Chassis_Task, StartTask02, TASK_CHASSIS_TASK_PRIORITY, 0, TASK_CHASSIS_TASK_STACK);
  Chassis_TaskHandle = osThreadCreate(osThread(Chassis_Task), NULL);

  /* definition and creation of Output_Task */
  osThreadDef(Output_Task, StartTask03, TASK_OUTPUT_TASK_PRIORITY, 0, TASK_OUTPUT_TASK_STACK);
  Output_TaskHandle = osThreadCreate(osThread(Output_Task), NULL);

  /* definition and creation of UART_RX_Task */
  osThreadDef(UART_RX_Task, StartTask04, TASK_UART_RX_TASK_PRIORITY, 0, TASK_UART_RX_TASK_STACK);
  UART_RX_TaskHandle = osThreadCreate(osThread(UART_RX_Task), NULL);

  /* definition and creation of MAIN_Task */
  osThreadDef(MAIN_Task, StartTask05, TASK_MAIN_TASK_PRIORITY, 0, TASK_MAIN_TASK_STACK);
  MAIN_TaskHandle = osThreadCreate(osThread(MAIN_Task), NULL);

  /* definition and creation of TOWER_Task */
  osThreadDef(TOWER_Task, StartTask06, TASK_TOWER_TASK_PRIORITY, 0, TASK_TOWER_TASK_STACK);
  TOWER_TaskHandle = osThreadCreate(osThread(TOWER_Task), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* --- OLED 底盘轮速诊断 ---
   * Line1: RC=链路(Y/N) B=累计字节 F=有效帧
   * Line2~3: 目标轮速 T0~T3(代码期望下发的底盘坐标系转速, 带符号)
   * Line4~5: 实测轮速 M0~M3(编码器回传)
   * Line6: 轮速离散度 = max|w| - min|w| (RPM)
   * 判断: 目标≠0 而实测=0 → 电机没转(接线/使能/地址); 目标=0 → 遥控没给指令
   * Line8: CAN 接收诊断 */

#if !CPI_KEY_ACTUATOR_TEST && !CPI_GM6020_POSITION_TEST && !CPI_VISUAL_XY_TEST && !CPI_COMPETITION_ENABLE
  float    wrpm[4];
  float    wcmd[4];
  char     line[22];
#endif
  uint8_t  i;

  char pi_rows[8][22];

  OLED_Clear();

  for(;;)
  {
#if CPI_KEY_ACTUATOR_TEST
#if CPI_SG90_POSITION_TEST
    memset(pi_rows,0,sizeof(pi_rows));
    snprintf(pi_rows[0],22,"SG90 ONLY");
    snprintf(pi_rows[1],22,"CMD %+d deg",(int)CPI_SG90_TEST_DEG);
    snprintf(pi_rows[2],22,"PWM %u us",(unsigned)sg90_pulse_us(CPI_SG90_TEST_DEG));
    snprintf(pi_rows[3],22,"%s",sg90_test_status==0U?"WAIT PWM":
             sg90_test_status==1U?"PWM ON":"PWM START ERROR");
    snprintf(pi_rows[4],22,"NO ANGLE FEEDBACK");
#else
    axis_format_oled(pi_rows);
#if CPI_ID5_POSITION_TEST
    if(!g_id5_test.error) {
      moto_info_t gm;
      if(gm6020_get_feedback(&gm,0))
        snprintf(pi_rows[1],22,"GM %.1f %s",(double)gm.rotor_angle*360.0/8192.0,
                 g_id5_test.gm_ready?"HOLD":"WAIT");
      else snprintf(pi_rows[1],22,"GM WAIT FEEDBACK");
    }
#endif
#endif
    for(i=0;i<8U;i++) {
      uint8_t col=(uint8_t)strlen(pi_rows[i]);
      while(col<21U) pi_rows[i][col++]=' ';
      pi_rows[i][21]=0;
      OLED_ShowString_6x8((uint8_t)(i+1U),1U,pi_rows[i]);
    }
    osDelay(TASK_OLED_PERIOD_MS);
#elif CPI_COMPETITION_ENABLE
    {
      static uint8_t last_page=255U;
      uint8_t page=(uint8_t)((HAL_GetTick()/3000U)%3U);
      competition_format_oled(pi_rows);
      if(page!=last_page) {OLED_Clear();last_page=page;}
      if(page==0U && g_mission.code[0]) {
        char top[9],bottom[9];
        memcpy(top,g_mission.code,8U);top[8]=0;
        memcpy(bottom,g_mission.code+8U,7U);bottom[7]=' ';bottom[8]=0;
        OLED_ShowString(1U,1U,top);OLED_ShowString(2U,1U,bottom);
      } else if(page==1U) {
        char count[9];
        snprintf(count,sizeof(count),"PICK %2u ",g_mission.picks);OLED_ShowString(1U,1U,count);
        snprintf(count,sizeof(count),"DROP %2u ",g_mission.places);OLED_ShowString(2U,1U,count);
      } else for(i=0U;i<8U;i++) {
        uint8_t col;
        OLED_ShowString_6x8((uint8_t)(i+1U),1U,pi_rows[i]);
        for(col=(uint8_t)strlen(pi_rows[i]);col<21U;col++) OLED_ShowChar_6x8((uint8_t)(i+1U),(uint8_t)(col+1U),' ');
      }
    }
    osDelay(TASK_OLED_PERIOD_MS);
    continue;
#elif CPI_GM6020_POSITION_TEST || CPI_VISUAL_XY_TEST
    /* Test page takes precedence over the Pi page; use fresh CAN feedback,
     * never the target angle or a cached test-task observation. */
    {
      moto_info_t feedback;
      uint8_t valid = gm6020_get_feedback(&feedback, 0);
      uint32_t angle_cdeg = ((uint32_t)feedback.rotor_angle * 36000U + 4096U) / 8192U;
      snprintf(pi_rows[0], 22, "GM6020 FB:%s", valid ? "OK" : "LOST");
      if (valid) {
        snprintf(pi_rows[1], 22, "ANGLE:%3lu.%02lu deg",
                 (unsigned long)(angle_cdeg / 100U), (unsigned long)(angle_cdeg % 100U));
        snprintf(pi_rows[2], 22, "RAW:%4u RPM:%+6d",
                 (unsigned)feedback.rotor_angle, (int)feedback.rotor_speed);
      } else {
        snprintf(pi_rows[1], 22, "ANGLE:---.-- deg");
        snprintf(pi_rows[2], 22, "RAW:---- RPM:------");
      }
#if CPI_VISUAL_XY_TEST
      /* Keep complete OPS error counters visible in every joint-test state. */
      snprintf(pi_rows[0], 22, "FE:%lu GM:%s", (unsigned long)g_ops_nav.frame_errors, valid ? "OK" : "LOST");
      snprintf(pi_rows[2], 22, "RX:%lu", (unsigned long)g_ops_nav.rx_errors);
      if(!g_ops_nav.rx_errors && g_visual_y.state!=VISUAL_Y_IDLE) {
        char en[3]="--", fd[3]="--";
        if(g_visual_y.flags_queries && g_visual_y.motor_rpm!=0.0f && g_visual_y.feedback_rpm==0.0f) {
          uint8_t flags=g_visual_y.drive_flags;
          if(g_visual_y.flags_seen && HAL_GetTick()-g_visual_y.flags_tick<750U)
            snprintf(pi_rows[2],22,"3A:%02X EN:%u ST:%u P:%u",(unsigned)flags,
                     (unsigned)(flags&1U),(unsigned)((flags>>2)&1U),(unsigned)((flags>>3)&1U));
          else snprintf(pi_rows[2],22,"3A:-- Q:%lu",(unsigned long)g_visual_y.flags_queries);
        } else {
          if(g_visual_y.enable_replies) snprintf(en,sizeof(en),"%02X",(unsigned)g_visual_y.enable_status);
          if(g_visual_y.position_replies) snprintf(fd,sizeof(fd),"%02X",(unsigned)g_visual_y.position_status);
          snprintf(pi_rows[2],22,"RX:0 F3:%s FD:%s %04lu",en,fd,
                   (unsigned long)(g_visual_y.step_commands%10000U));
        }
      }
      snprintf(pi_rows[3], 22, "XY:%lu %s E:%lu", (unsigned long)g_visual_xy.state,
               g_visual_xy.loss && (g_visual_xy.state==VISUAL_XY_WAIT_HOLD || g_visual_xy.state==VISUAL_XY_RUNNING) ? "WAIT" :
               g_visual_xy.state==VISUAL_XY_WAIT_HOLD ? "210" :
               g_visual_xy.state==VISUAL_XY_RUNNING ?
                 (!g_visual_y.hold_ready ? "210" : g_visual_xy.aligned ? "HOLD" :
                  CPI_KEY_CHASSIS_XY ? "XY" : g_visual_y_motion_gate ? "Y" :
                  g_visual_y.y_busy ? "STOP Y" : "X") :
               g_visual_xy.state==VISUAL_XY_REACHED ? "DONE" : "-",
               (unsigned long)g_visual_xy.reason);
#else
      snprintf(pi_rows[3], 22, "STATE:%lu KEY:%lu",
               (unsigned long)g_gm6020_test.state, (unsigned long)g_gm6020_key_test_state);
#endif
      for (i = 4U; i < 8U; ++i) pi_rows[i][0] = '\0';
#if CPI_VISUAL_Y_ALIGN_ENABLE
#if CPI_VISUAL_XY_TEST && CPI_KEY_CHASSIS_XY
      snprintf(pi_rows[4],22,"dx:%+d dy:%+d",(int)g_visual_xy.dx,(int)g_visual_xy.dy);
      snprintf(pi_rows[5],22,"VX:%+.0f VY:%+.0f mm/s",(double)(1000.0f*g_ops_nav.vx_forward_mps),
               (double)(1000.0f*g_ops_nav.vy_left_mps));
      snprintf(pi_rows[6],22,"OPS:%u GM:%u",(unsigned)g_ops_pose.valid,(unsigned)g_visual_y.hold_ready);
      snprintf(pi_rows[7],22,"BASE XY %lu ms",(unsigned long)g_visual_xy.elapsed_ms);
#else
      if (g_visual_y.state != VISUAL_Y_IDLE) {
#if CPI_VISUAL_XY_TEST
        snprintf(pi_rows[4],22,"dx:%+d dy:%+d",(int)g_visual_xy.dx,(int)g_visual_xy.dy);
        if(g_visual_y.feedback_seen &&
           (uint32_t)(HAL_GetTick()-g_visual_y.feedback_tick)<CPI_VISUAL_Y_MOTOR_TIMEOUT_MS)
          snprintf(pi_rows[5],22,"STEP:%+.0f FB:%+.1f",(double)g_visual_y.step_deg,
                   (double)g_visual_y.feedback_rpm);
        else
          snprintf(pi_rows[5],22,"STEP:%+.0f FB:--",(double)g_visual_y.step_deg);
        if(g_visual_y.zero_valid) {
          snprintf(pi_rows[6],22,"ZERO %+.1f deg",(double)g_visual_y.zero_deg);
          snprintf(pi_rows[7],22,"REL %+.1f deg",(double)g_visual_y.relative_deg);
        } else {
          snprintf(pi_rows[6],22,"ZERO --");
          snprintf(pi_rows[7],22,"Y:%lu %lu ms",(unsigned long)g_visual_y.state,(unsigned long)g_visual_y.elapsed_ms);
        }
#else
        snprintf(pi_rows[4], 22, "Y:%lu dy:%+d", (unsigned long)g_visual_y.state, (int)g_visual_y.dy);
        snprintf(pi_rows[5], 22, "ID6:%+.1f RPM", (double)g_visual_y.motor_rpm);
        snprintf(pi_rows[6], 22, "D:%+.1f S:%.1f", (double)g_visual_y.motor_offset_deg,
                 (double)g_visual_y.motor_total_deg);
        snprintf(pi_rows[7], 22, "Y TIME:%lu ms", (unsigned long)g_visual_y.elapsed_ms);
#endif
      }
#endif
#endif
#if CPI_VISUAL_XY_TEST
      if (g_visual_xy.state == VISUAL_XY_WAIT_LINK ||
          (g_visual_xy.state == VISUAL_XY_TIMEOUT && g_visual_xy.reason == 1U)) {
        uint32_t flags = g_visual_xy.wait_flags;
        snprintf(pi_rows[4], 22, "PI:%u ACK:%u T:%u", (unsigned)(flags&1U),
                 (unsigned)((flags>>1)&1U), (unsigned)((flags>>2)&1U));
        snprintf(pi_rows[5], 22, "OPS:%u BASE:%u", (unsigned)((flags>>4)&1U), (unsigned)((flags>>3)&1U));
        snprintf(pi_rows[6], 22, "F:%lu AGE:%lu", (unsigned long)g_ops_pose.frames, (unsigned long)g_ops_pose.age_ms);
#if CPI_PI_UART6_ENABLE
        snprintf(pi_rows[7], 22, "U6:%lu W:%lu", (unsigned long)g_pi_uart6_rx_bytes,
                 (unsigned long)g_visual_xy.elapsed_ms);
#else
        snprintf(pi_rows[7], 22, "WAIT:%lu ms", (unsigned long)g_visual_xy.elapsed_ms);
#endif
      }
#endif
#if CPI_VISUAL_XY_TEST
      /* Failure snapshot overrides Y STOPPED and waiting diagnostics. */
      (void)visual_xy_test_format_pi_fault(&pi_rows[4]);
#endif
      for (i = 0U; i < 8U; ++i) {
        uint8_t col = 0U;
        while (col < 21U && pi_rows[i][col] != '\0') ++col;
        while (col < 21U) pi_rows[i][col++] = ' ';
        pi_rows[i][21] = '\0';
        OLED_ShowString_6x8((uint8_t)(i + 1U), 1U, pi_rows[i]);
      }
      osDelay(TASK_OLED_PERIOD_MS);
      continue;
    }
#else
    if (g_pi_online) {
      pi_link_format_oled(pi_rows, HAL_GetTick());
      for (i = 0U; i < 8U; ++i)
        OLED_ShowString_6x8((uint8_t)(i + 1U), 1U, pi_rows[i]);
      osDelay(TASK_OLED_PERIOD_MS);
      continue;
    }
    chassis_get_wheel_rpm(wrpm);
    chassis_get_wheel_cmd_rpm(wcmd);

    /* Line 1: 诊断状态 */
    snprintf(line, sizeof(line), "RC:%c B:%lu F:%lu",
             crsf_is_linked(REMOTE_LINK_TIMEOUT_MS) ? 'Y' : 'N',
             (unsigned long)crsf_byte_count(),
             (unsigned long)crsf_frame_count());
    OLED_ShowString_6x8(1, 1, line);
    for (i = 0; line[i] != '\0'; i++);
    for (; i < 21U; i++) { OLED_ShowChar_6x8(1, (uint8_t)(1U + i), ' '); }

    /* Line 2~3: 目标轮速(前左 前右 后左 后右)。
     * 塔吊模式下底盘停转, 借用这两行显示 6020 诊断:
     *   C=0x208 回包计数(为0→6020不在总线上/没供电/线松),
     *   sp=实测转速, V=本拍电压指令, d=0x1FF TX超时丢弃计数(>0→命令没发出去)。 */
    if (g_tower_mode_active)
    {
      snprintf(line, sizeof(line), "G C:%04u sp:%+4d", (unsigned)can_cnt, (int)motor_yaw_info.rotor_speed);
      OLED_ShowString_6x8(2, 1, line);
      for (i = 0; line[i] != '\0'; i++);
      for (; i < 21U; i++) { OLED_ShowChar_6x8(2, (uint8_t)(1U + i), ' '); }

      snprintf(line, sizeof(line), "G V:%+5d d:%04u", (int)g_6020_voltage_cmd, (unsigned)g_6020_tx_drop_count);
      OLED_ShowString_6x8(3, 1, line);
      for (i = 0; line[i] != '\0'; i++);
      for (; i < 21U; i++) { OLED_ShowChar_6x8(3, (uint8_t)(1U + i), ' '); }
    }
    else
    {
      snprintf(line, sizeof(line), "T0:%+4d T1:%+4d", (int)wcmd[0], (int)wcmd[1]);
      OLED_ShowString_6x8(2, 1, line);
      for (i = 0; line[i] != '\0'; i++);
      for (; i < 21U; i++) { OLED_ShowChar_6x8(2, (uint8_t)(1U + i), ' '); }

      snprintf(line, sizeof(line), "T2:%+4d T3:%+4d", (int)wcmd[2], (int)wcmd[3]);
      OLED_ShowString_6x8(3, 1, line);
      for (i = 0; line[i] != '\0'; i++);
      for (; i < 21U; i++) { OLED_ShowChar_6x8(3, (uint8_t)(1U + i), ' '); }
    }

    /* Line 4~5: 实测轮速(编码器回传) */
    snprintf(line, sizeof(line), "M0:%+4d M1:%+4d", (int)wrpm[0], (int)wrpm[1]);
    OLED_ShowString_6x8(4, 1, line);
    for (i = 0; line[i] != '\0'; i++);
    for (; i < 21U; i++) { OLED_ShowChar_6x8(4, (uint8_t)(1U + i), ' '); }

    snprintf(line, sizeof(line), "M2:%+4d M3:%+4d", (int)wrpm[2], (int)wrpm[3]);
    OLED_ShowString_6x8(5, 1, line);
    for (i = 0; line[i] != '\0'; i++);
    for (; i < 21U; i++) { OLED_ShowChar_6x8(5, (uint8_t)(1U + i), ' '); }

    /* Line 6: 轮速离散度(max|w| - min|w|), 直观衡量四轮一致性 */
    {
      float maxv = wrpm[0] < 0.0f ? -wrpm[0] : wrpm[0];
      float minv = maxv;
      for (i = 1U; i < 4U; i++)
      {
        float a = wrpm[i] < 0.0f ? -wrpm[i] : wrpm[i];
        if (a > maxv) maxv = a;
        if (a < minv) minv = a;
      }
      snprintf(line, sizeof(line), "spd:%+4d", (int)(maxv - minv));
      OLED_ShowString_6x8(6, 1, line);
      for (i = 0; line[i] != '\0'; i++);
      for (; i < 21U; i++) { OLED_ShowChar_6x8(6, (uint8_t)(1U + i), ' '); }
    }

    /* Line 7: OPS9 回传坐标，单位为 mm；横线表示尚未收到有效位姿。 */
    if (g_ops_pose.valid)
    {
      snprintf(line, sizeof(line), "X:%+6ld Y:%+6ld",
               (long)(g_ops_pose.x_m * 1000.0f),
               (long)(g_ops_pose.y_m * 1000.0f));
    }
    else
    {
      snprintf(line, sizeof(line), "X:------ Y:------");
    }
    OLED_ShowString_6x8(7, 1, line);
    for (i = 0; line[i] != '\0'; i++);
    for (; i < 21U; i++) { OLED_ShowChar_6x8(7, (uint8_t)(1U + i), ' '); }

    /* Line 8: 电机6诊断 — 回包计数 + 实测转速(带符号, CCW=正/CW=负) + 拨杆通道值。
     * 例 "6:123 +60 m6:1792" = 地址6收到123帧回包, 实测转速+60RPM, 拨杆在上段。 */
    snprintf(line, sizeof(line), "6:%u %+d m6:%04u",
             (unsigned)g_can_rx1_ext_addr_count[6],
             (int)g_motor6_speed_rpm,
             (unsigned)crsf_get_channel(REMOTE_CH_MOTOR6));
    OLED_ShowString_6x8(8, 1, line);
    for (i = 0; line[i] != '\0'; i++);
    for (; i < 21U; i++) { OLED_ShowChar_6x8(8, (uint8_t)(1U + i), ' '); }

    osDelay(TASK_OLED_PERIOD_MS);
#endif /* CPI_GM6020_POSITION_TEST */
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the Chassis_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
  /* --- 底盘控制任务: CAN + 陀螺仪读取 + 底盘速度环, 速度目标由遥控任务下发 --- */

  /* CAN 总线启动（在调度器上下文中执行，避免中断在 FreeRTOS 启动前触发）*/
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

#if CPI_KEY_ACTUATOR_TEST || (CPI_GM6020_POSITION_TEST && !CPI_VISUAL_XY_TEST)
  /* CAN RX remains available to GM6020. Do not enable/update chassis motors. */
  g_chassis_ready = 0U;
  for (;;) { osDelay(TASK_CHASSIS_PERIOD_MS); }
#else

  uint32_t heartbeat_cnt = 0U;
  uint32_t diag_cnt = 0U;
  extern uint32_t g_chassis_can_tx_drop_count;

  /* PH10=LED3 亮一下表示 Chassis_Task 已启动 */
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
  osDelay(TASK_INIT_SETTLE_MS);
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

  chassis_init();

#if CPI_CHASSIS_STRAIGHT_TEST && !CPI_VISUAL_XY_TEST
  /* 航向来自OPS/HWT101，BMI088不初始化、不读取，角速度环仍使用轮速反馈。 */
  chassis_set_gyro_yaw_enable(false);
#elif CPI_OPS_NAV_ENABLE
  /* OPS yaw owns heading correction; do not sample/calibrate BMI088 for motion. */
  chassis_set_gyro_yaw_enable(false);
#else
  /* Legacy non-OPS mode: enable gyro feedback without startup calibration. */
  chassis_set_gyro_yaw_enable(true);

  /* 陀螺仪修正增益(实地可调):
   *   航向保持   —— 平移时锁定航向, 修正"左右平移走斜"；
   *   自转中心保持 —— 原地旋转时锁定空间位置, 修正"打着转飘移"。 */
  chassis_set_heading_hold_gain(TASK_HEADING_KP);
  chassis_set_rotation_hold_gain(TASK_ROTATION_HOLD_KP);
#endif

  /* PH10=LED3 再亮一下表示初始化完成 */
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
  osDelay(TASK_INIT_SETTLE_MS);
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

  /* 用 DWT 周期计数器实测控制周期(实际≈2.3ms, 而非假设的2ms),
     否则陀螺航向积分会系统性偏低, 航向保持/自转中心保持都会失准 */
  uint32_t last_cyc = DWT->CYCCNT;
  g_chassis_ready = 1U;

  for (;;)
  {
    uint32_t now_cyc = DWT->CYCCNT;
    float loop_dt_s = (float)(now_cyc - last_cyc) / (float)SystemCoreClock;
    last_cyc = now_cyc;
    if (loop_dt_s < 0.001f || loop_dt_s > 0.01f)
    {
      loop_dt_s = CHASSIS_LOOP_DT_S;   /* 首拍/异常时兜底, 防止 0 或超长 dt */
    }

    /* ── CAN Bus-Off 检测与恢复 ───────────────── */
    uint32_t can_esr = hcan1.Instance->ESR;
    if (can_esr & CAN_ESR_BOFF)
    {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      HAL_CAN_Stop(&hcan1);
      osDelay(TASK_CAN_RECOVERY_MS);
      __HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_BOF);
      HAL_CAN_Start(&hcan1);
      HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
      HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
      g_chassis_can_tx_drop_count = 0U;
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
      osDelay(TASK_CAN_ERROR_MS);
      continue;
    }
    else if (can_esr & CAN_ESR_EPVF)
    {
      static uint8_t ep_toggle = 0U;
      ep_toggle ^= 1U;
      if (ep_toggle)
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      else
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }
    else if (can_esr & CAN_ESR_EWGF)
    {
      static uint8_t ew_cnt = 0U;
      ew_cnt++;
      if (ew_cnt >= 100U) { HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin); ew_cnt = 0U; }
    }
    /* ── CAN 状态检测结束 ─────────────────────── */

    /* 单读源: 每循环读陀螺仪(供偏航闭环控制用) */
#if !CPI_OPS_NAV_ENABLE
    BMI088_gyro_read(g_imu_gyro);
#endif

    chassis_update(loop_dt_s);

    /* ── 诊断 LED ─────────────────────────────── */
    heartbeat_cnt++;
    if (heartbeat_cnt >= 250U)
    {
      HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
      heartbeat_cnt = 0U;
    }

    diag_cnt++;
    if (diag_cnt >= 500U)
    {
      uint8_t fb_ok = 0U;
      for (uint8_t m = 0U; m < 4U; m++)
      {
        if (g_chassis_motors[m].can_id != 0U) { fb_ok = 1U; break; }
      }
      if (fb_ok)
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
      diag_cnt = 0U;
    }
    /* ── 诊断 LED 结束 ─────────────────────────── */

    osDelay(TASK_CHASSIS_PERIOD_MS);
  }
#endif /* CPI_GM6020_POSITION_TEST */
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the Output_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(TASK_OUTPUT_PERIOD_MS);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the UART_RX_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void const * argument)
{
  /* USER CODE BEGIN StartTask04 */
#if CPI_COMPETITION_ENABLE
  float vx,vy,wz;
  g_control_mode=CONTROL_MODE_AUTO;g_tower_mode_active=0U;
  chassis_set_external_pose_control(true);
  competition_init(HAL_GetTick());
  for(;;) {
    uint32_t now=HAL_GetTick();
    OPS_UART_ServiceReceive();(void)ops_nav_receive_pose(now);
    competition_poll(now,g_chassis_ready);
    ops_nav_step(now,g_chassis_ready,&vx,&vy,&wz);
    if(!competition_drive_permitted(now)) vx=vy=wz=0;
    taskENTER_CRITICAL();chassis_set_target(vx,vy,wz);taskEXIT_CRITICAL();
    osDelay(TASK_NAV_PERIOD_MS);
  }
#elif CPI_VISUAL_XY_TEST
  float vx, vy, wz;
  g_control_mode = CONTROL_MODE_AUTO;
  g_tower_mode_active = 0U;
  chassis_set_external_pose_control(true);
  visual_xy_test_init(HAL_GetTick());
  for (;;)
  {
    uint32_t now = HAL_GetTick();
    OPS_UART_ServiceReceive();
    (void)ops_nav_receive_pose(now);
    visual_xy_test_poll(now, g_chassis_ready);
    ops_nav_step(now, g_chassis_ready, &vx, &vy, &wz);
    visual_xy_test_poll(now, g_chassis_ready);
    if (!visual_xy_test_drive_permitted(now))
    {
      vx = vy = wz = 0.0f;
      g_ops_nav.vx_forward_mps = g_ops_nav.vy_left_mps = g_ops_nav.wz_ccw_radps = 0.0f;
    }
    taskENTER_CRITICAL();
    chassis_set_target(vx, vy, wz);
    taskEXIT_CRITICAL();
    osDelay(TASK_NAV_PERIOD_MS);
  }
#elif CPI_KEY_ACTUATOR_TEST || CPI_GM6020_POSITION_TEST
  g_control_mode = CONTROL_MODE_AUTO;
  for (;;)
  {
    OPS_UART_ServiceReceive();
    (void)ops_nav_receive_pose(HAL_GetTick()); /* Diagnostics only: no goal consumer. */
    osDelay(TASK_NAV_PERIOD_MS);
  }
#elif CPI_CHASSIS_STRAIGHT_TEST
  /* 独占目标写入：本分支只取OPS航向，不执行OPS导航或历史遥控/颜色底盘动作。 */
  g_control_mode = CONTROL_MODE_AUTO;
  g_tower_mode_active = 0U;
  chassis_set_external_pose_control(false);
  for (;;)
  {
    OPS_UART_ServiceReceive();
    (void)ops_nav_receive_pose(HAL_GetTick()); /* 只收帧/CRC/新鲜度，不执行导航。 */
    taskENTER_CRITICAL();
    chassis_set_heading_feedback(g_ops_pose.yaw_rad, g_ops_pose.rx_tick, g_ops_pose.valid);
    chassis_timed_poll(HAL_GetTick(), g_chassis_ready); /* 四向定时/到时停车/失联中止由底盘封装。 */
    taskEXIT_CRITICAL();
    osDelay(TASK_NAV_PERIOD_MS);
  }
#elif CPI_OPS_NAV_ENABLE
  float vx, vy, wz;
  g_control_mode = CONTROL_MODE_AUTO;
  g_tower_mode_active = 0U;
  chassis_set_external_pose_control(true);
#if CPI_OPS_KEY_Y10CM_TEST
  ops_nav_debug_key_start(HAL_GetTick()); /* tasks only start after main's KEY gate */
#endif
  for (;;)
  {
    OPS_UART_ServiceReceive();
    ops_nav_step(HAL_GetTick(), g_chassis_ready, &vx, &vy, &wz);
#if CPI_OPS_KEY_Y10CM_TEST
    ops_nav_debug_key_poll(HAL_GetTick(), g_chassis_ready);
#endif
    ops_nav_debug_poll(); /* explicit one-shot trigger; goal starts next task cycle */
    taskENTER_CRITICAL();
    chassis_set_target(vx, vy, wz);
    taskEXIT_CRITICAL();
    osDelay(TASK_NAV_PERIOD_MS);
  }
#else
  /* --- 遥控接收(CRSF)任务: 解析 ELRS 接收机数据 → 底盘速度指令 ---
   * 数据流: 遥控器 → ELRS 接收机(CRSF) → USART1(PA9=TX, PB7=RX) → crsf.c 解析
   * 本任务周期读取通道值并映射为 chassis_set_target(vx, vy, wz)。
   * 掉线切换自动时归零一次，此后不抢占未来自动程序的底盘目标。 */
  uint16_t ch_thr, ch_fwd, ch_str, ch_rot, ch_mode;
  float thr, nvx, nvy, nwz;
  pi_target_t auto_target;
  uint8_t blue_armed = 1U, blue_running = 0U;
  uint32_t blue_start_tick = 0U;
  static uint8_t motor6_initialized = 0U;  /* 电机6首次使能标志(仅塔吊模式可控, 与底盘驱动分开) */
  for(;;)
  {
    if (!crsf_is_linked(REMOTE_LINK_TIMEOUT_MS))
    {
      /* 手动→自动仅停车一次，自动分支不持续覆盖底盘目标。 */
      if (g_control_mode == CONTROL_MODE_MANUAL)
      {
        chassis_set_target(0.0f, 0.0f, 0.0f);
      }
      /* 电机6仍保留原有掉线停机重发，只有底盘目标改为切换时归零。 */
      if (motor6_initialized) { X_V2_Stop_Now(MOTOR6_ADDR, false); }
      g_control_mode = CONTROL_MODE_AUTO;
      pi_link_get_target(&auto_target);
      if (!auto_target.valid || auto_target.color != 3U)
      {
        if (blue_running) chassis_set_target(0.0f, 0.0f, 0.0f);
        blue_running = 0U;
        blue_armed = 1U;
      }
      else if (g_chassis_ready)
      {
        if (blue_armed)
        {
          blue_start_tick = HAL_GetTick();
          blue_running = 1U;
          blue_armed = 0U;
        }
        if (blue_running)
        {
          if ((uint32_t)(HAL_GetTick() - blue_start_tick) >= BLUE_ACTION_LIMIT_MS)
          {
            chassis_set_target(0.0f, 0.0f, 0.0f);
            blue_running = 0U;
          }
          else
          {
            /* 非阻塞计时；目标失效/变色提前停，同色持续发送不会续时。 */
            chassis_set_target(CHASSIS_FORWARD_SPEED, 0.0f, 0.0f);
          }
        }
      }
      osDelay(TASK_NAV_PERIOD_MS);
      continue;
    }

    blue_running = 0U;
    blue_armed = 1U; /* 取消自动计时，后续底盘目标完全由原手动分支接管。 */
    g_control_mode = CONTROL_MODE_MANUAL; /* 有效遥控始终优先，CH7仍只切塔吊。 */

    /* 塔吊模式(CH7 开关拨动): 底盘完全停止, 交回 TOWER_Task 控制塔吊 */
    ch_mode = crsf_get_channel(REMOTE_CH_MODE);
    if (ch_mode > REMOTE_MODE_THRESHOLD)
    {
      /* 塔吊模式: 底盘停 + 电机6(齿轮齿条)三态速度控制(仅塔吊模式可控, 与底盘驱动分开)。
       *   0191(<600) → 正方向缓速;  0997(中位) → 停止并自锁;  1792(>1300) → 反方向缓速。 */
      chassis_set_target(0.0f, 0.0f, 0.0f);
      {
        uint16_t ch_m6 = crsf_get_channel(REMOTE_CH_MOTOR6);

        if (!motor6_initialized)
        {
          /* 一次性初始化: 使能 + 闭环FOC + 电流上限(6000mA), 周期重发会打断运行致"旋转不连贯" */
          X_V2_En_Control(MOTOR6_ADDR, true, false);
          X_V2_Modify_Ctrl_Mode(MOTOR6_ADDR, false, true);
          X_V2_Modify_FOC_mA(MOTOR6_ADDR, false, MOTOR6_MAX_CURRENT_MA);
          motor6_initialized = 1U;
        }

        if (ch_m6 < MOTOR6_SW_LOW_TH)
        {
          X_V2_Vel_Control(MOTOR6_ADDR, MOTOR6_DIR_FWD, MOTOR6_ACC_RPMPS, MOTOR6_SLOW_RPM, false);
        }
        else if (ch_m6 > MOTOR6_SW_HIGH_TH)
        {
          X_V2_Vel_Control(MOTOR6_ADDR, MOTOR6_DIR_REV, MOTOR6_ACC_RPMPS, MOTOR6_SLOW_RPM, false);
        }
        else
        {
          X_V2_Stop_Now(MOTOR6_ADDR, false);   /* 中位 997: 停止并自锁 */
        }

        /* 读电机6实时转速: X_V2 电机不主动上报, 必须被读才回 0x35 速度帧(OLED 第8行诊断)。 */
        X_V2_Read_Sys_Params(MOTOR6_ADDR, S_VEL);
      }
      osDelay(TASK_NAV_PERIOD_MS);
      continue;
    }

    /* 非塔吊模式: 电机6 停止(防失控), 底盘正常驱动 */
    if (motor6_initialized) { X_V2_Stop_Now(MOTOR6_ADDR, false); }

    ch_thr = crsf_get_channel(REMOTE_CH_THROTTLE);
    ch_fwd = crsf_get_channel(REMOTE_CH_FORWARD);
    ch_str = crsf_get_channel(REMOTE_CH_STRAFE);
    ch_rot = crsf_get_channel(REMOTE_CH_ROTATE);

    REMOTE_THROTTLE_NORM(ch_thr, thr);
    REMOTE_NORM(ch_fwd, nvx);
    REMOTE_NORM(ch_str, nvy);
    REMOTE_NORM(ch_rot, nwz);

    /* 油门(全局速度) × 方向; 旋转也随油门, 油门归零全部停止 */
    chassis_set_target(thr * nvx * REMOTE_SIGN_VX * REMOTE_MAX_VX,
                       thr * nvy * REMOTE_SIGN_VY * REMOTE_MAX_VY,
                       thr * nwz * REMOTE_SIGN_WZ * REMOTE_MAX_WZ);

    osDelay(TASK_NAV_PERIOD_MS);
  }
#endif
  /* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the MAIN_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void const * argument)
{
  /* USER CODE BEGIN StartTask05 */
  const pi_filter_config_t filter = {
    CPI_PI_IMAGE_WIDTH / 2U, CPI_PI_IMAGE_HEIGHT / 2U, CPI_PI_CLUSTER_RADIUS_PX
  };
  pi_link_configure_filter(&filter);
#if !CPI_KEY_ACTUATOR_TEST && !CPI_VISUAL_XY_TEST && !CPI_COMPETITION_ENABLE
  pi_link_enable_auto_qr();
#endif
  pi_link_key_init(HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET, HAL_GetTick());
  /* 复用空闲任务：DMA字节缓冲在这里解析，ACK/STATUS只在任务中发送。 */
  for (;;)
  {
    /* Exactly one Pi input backend; OPS keeps USART1, USART3 is not started. */
#if CPI_PI_UART6_ENABLE
    PI_UART6_ServiceReceive();
#endif
    pi_link_process();
#if !CPI_COMPETITION_ENABLE && !CPI_KEY_ACTUATOR_TEST
    (void)pi_link_key_poll(HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET, HAL_GetTick());
#endif
    osDelay(TASK_PI_PERIOD_MS);
  }
  /* USER CODE END StartTask05 */
}

/* USER CODE BEGIN Header_StartTask06 */
/**
* @brief Function implementing the TOWER_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask06 */
void StartTask06(void const * argument)
{
  /* USER CODE BEGIN StartTask06 */
#if !CPI_KEY_ACTUATOR_TEST && CPI_VISUAL_Y_ALIGN_ENABLE && CPI_OPS_NAV_ENABLE
  uint32_t visual_manual_request = 0U;
  visual_y_align_init();
#endif
#if CPI_SG90_POSITION_TEST
  sg90_test_status=SG90_StartAtAngle(CPI_SG90_TEST_DEG)==HAL_OK ? 1U : 2U;
  for(;;) { osDelay(TASK_TOWER_PERIOD_MS); }
#elif CPI_AXIS_POSITION_TEST
#if CPI_ID5_POSITION_TEST
  visual_y_align_init();
#endif
  axis_test_init();
  for(;;) {
#if CPI_ID5_POSITION_TEST
    int16_t hold_voltage=0;
    uint8_t status=visual_y_chassis_hold(&hold_voltage);
    g_6020_voltage_cmd=hold_voltage;
    set_GM6020_motor_voltage(&hcan1,hold_voltage);
    axis_test_poll(status,g_visual_y.hold_ready);
#else
    axis_test_poll(1U,1U);
#endif
    osDelay(TASK_TOWER_PERIOD_MS);
  }
#elif CPI_COMPETITION_ENABLE
  (void)visual_manual_request;
  g_tower_mode_active=0U;
  competition_arm_init();
  for(;;) {
    g_6020_voltage_cmd=competition_arm_poll(HAL_GetTick());
    set_GM6020_motor_voltage(&hcan1,g_6020_voltage_cmd);
    osDelay(TASK_TOWER_PERIOD_MS);
  }
#elif CPI_VISUAL_XY_TEST
  (void)visual_manual_request;
  g_tower_mode_active = 0U;
  for (;;)
  {
#if CPI_KEY_CHASSIS_XY
    int16_t visual_voltage = 0;
    uint8_t hold_status = visual_y_chassis_hold(&visual_voltage);
    if (hold_status >= 2U) g_visual_xy.hold_fault = hold_status;
#else
    int16_t visual_voltage = 0, prepared_voltage = 0;
    uint8_t visual_owned, hold_status = 0U;
    if (!g_visual_y.hold_owned) hold_status = visual_y_align_prepare_hold(&prepared_voltage);
    if (hold_status >= 2U) g_visual_xy.hold_fault = hold_status;
    visual_owned = visual_y_align_step(HAL_GetTick(),
      (uint8_t)(visual_xy_test_y_permitted(HAL_GetTick()) && !g_visual_xy.hold_fault), &visual_voltage);
    if (!visual_owned) visual_voltage = prepared_voltage;
#endif
    g_6020_voltage_cmd = visual_voltage;
    set_GM6020_motor_voltage(&hcan1, visual_voltage);
    osDelay(TASK_TOWER_PERIOD_MS);
  }
#elif CPI_GM6020_POSITION_TEST
  uint32_t key_started = HAL_GetTick(), key_stable_at = 0U, key_epoch = 0U;
  uint32_t key_initial_request;
  uint32_t key_dwell_at = 0U;
  uint8_t key_seen_feedback = 0U;
  g_tower_mode_active = 0U;
  gimbal_test_init(); /* Scheduler starts only after the physical KEY gate. */
  key_initial_request = g_gm6020_test_command.request_id;
  g_gm6020_key_test_request_id = 0U;
  g_gm6020_key_test_step = 0U;
  g_gm6020_key_test_state = 1U;
  for (;;)
  {
    uint32_t now = HAL_GetTick(), epoch;
#if CPI_VISUAL_Y_ALIGN_ENABLE
    {
      uint8_t was_owned;
      uint32_t manual_request = g_gm6020_test_command.request_id;
      int16_t visual_voltage;
      uint8_t allow_visual;
      if (g_visual_y.hold_owned && manual_request != visual_manual_request)
        visual_y_align_release(); /* Manual gimbal/STOP outranks Y control. */
      was_owned = g_visual_y.hold_owned;
      allow_visual = (uint8_t)(was_owned ||
        ((g_gm6020_key_test_state == 6U || g_gm6020_key_test_state == 4U) &&
         g_gm6020_test.state == GM6020_TEST_REACHED &&
         g_gm6020_test.target_deg == CPI_GM6020_INITIAL_ANGLE_DEG &&
         manual_request == g_gm6020_test.ack_id));
      if (visual_y_align_step(now, allow_visual, &visual_voltage))
      {
        if (!was_owned)
        {
          gimbal_test_release(); /* New owner arms 210deg on NEXT tick. */
          visual_manual_request = manual_request;
          g_gm6020_key_test_state = 4U;
        }
        g_6020_voltage_cmd = visual_voltage;
        set_GM6020_motor_voltage(&hcan1, g_6020_voltage_cmd);
        osDelay(TASK_TOWER_PERIOD_MS);
        continue;
      }
    }
#endif
    if (g_gm6020_key_test_state == 1U)
    {
      if (g_gm6020_test_command.request_id != key_initial_request)
        g_gm6020_key_test_state = 4U; /* Explicit mailbox/STOP takes priority. */
      else if ((uint32_t)(now-key_started) >= 5000U)
        g_gm6020_key_test_state = 3U;
      else if (!gm6020_get_feedback(0, &epoch))
      {
        if (key_seen_feedback) g_gm6020_key_test_state = 4U;
      }
      else if (!key_seen_feedback)
      {
        key_seen_feedback = 1U; key_stable_at = now; key_epoch = epoch;
      }
      else if (epoch != key_epoch)
        g_gm6020_key_test_state = 4U;
      else if ((uint32_t)(now-key_stable_at) >= 200U)
      {
        /* Submit the initial pose ONCE; later steps wait for bounded arrival. */
        g_gm6020_key_test_request_id = gimbal_test_move_initial(CPI_GM6020_KEY_GOAL_TIMEOUT_MS);
        g_gm6020_key_test_state = g_gm6020_key_test_request_id ? 2U : 4U;
      }
    }
    /* Manual requests (including STOP) retire the route before consuming them. */
    if ((g_gm6020_key_test_state == 2U || g_gm6020_key_test_state == 5U ||
         g_gm6020_key_test_state == 6U) &&
        g_gm6020_test_command.request_id != g_gm6020_key_test_request_id)
      g_gm6020_key_test_state = 4U;
    /* Bind the WHOLE route to its initial feedback session, including the gap
     * between queueing a next goal and its acceptance on the next task cycle. */
    if ((g_gm6020_key_test_state == 2U || g_gm6020_key_test_state == 5U ||
         g_gm6020_key_test_state == 6U) &&
        (!gm6020_get_feedback(0, &epoch) || epoch != key_epoch))
    {
      taskENTER_CRITICAL();
      if (g_gm6020_test_command.request_id == g_gm6020_key_test_request_id)
        (void)gimbal_test_stop();
      g_gm6020_key_test_state = 7U;
      taskEXIT_CRITICAL();
    }
    g_6020_voltage_cmd = gimbal_test_step(now);
    if (g_gm6020_key_test_state == 2U || g_gm6020_key_test_state == 5U ||
        g_gm6020_key_test_state == 6U)
    {
      if (g_gm6020_test.ack_id != g_gm6020_key_test_request_id ||
          (g_gm6020_test.state != GM6020_TEST_RUNNING && g_gm6020_test.state != GM6020_TEST_REACHED))
        g_gm6020_key_test_state = 7U;
      else if (g_gm6020_test.state == GM6020_TEST_RUNNING)
      {
        if (g_gm6020_key_test_step < 4U) g_gm6020_key_test_state = 2U;
      }
      else if (g_gm6020_key_test_step == 4U)
        g_gm6020_key_test_state = 6U; /* Same final goal keeps holding indefinitely. */
      else if (g_gm6020_key_test_state != 5U)
      {
        key_dwell_at = now;
        g_gm6020_key_test_state = 5U;
      }
      else if ((uint32_t)(now-key_dwell_at) >= CPI_GM6020_KEY_DWELL_MS)
      {
        uint32_t next = g_gm6020_key_test_step + 1U, request;
        /* Queue and check ownership atomically so STOP cannot be overwritten. */
        taskENTER_CRITICAL();
        request = 0U;
        if (g_gm6020_test_command.request_id == g_gm6020_key_test_request_id)
          request = next == 4U ? gimbal_test_move_initial_reverse(CPI_GM6020_KEY_GOAL_TIMEOUT_MS) :
                                 gimbal_test_move_place((uint8_t)next, CPI_GM6020_KEY_GOAL_TIMEOUT_MS);
        if (request)
        {
          g_gm6020_key_test_step = next;
          g_gm6020_key_test_request_id = request;
          g_gm6020_key_test_state = 2U;
        }
        else g_gm6020_key_test_state = 4U;
        taskEXIT_CRITICAL();
      }
    }
    set_GM6020_motor_voltage(&hcan1, g_6020_voltage_cmd);
    osDelay(TASK_TOWER_PERIOD_MS);
  }
#elif CPI_OPS_NAV_ENABLE
  /* Explicit visual-Y owns ID6/6020 here. StartTask04 remains the sole chassis writer.
   * Idle behaviour is unchanged: no actuator action until an explicit request. */
#if CPI_VISUAL_Y_ALIGN_ENABLE
  (void)visual_manual_request;
#endif
  for (;;)
  {
    int16_t visual_voltage = 0;
    g_tower_mode_active = 0U;
#if CPI_VISUAL_Y_ALIGN_ENABLE
    uint8_t allow_visual = (uint8_t)(!CPI_CHASSIS_STRAIGHT_TEST &&
      g_ops_nav.state != OPS_NAV_RUNNING && g_ops_nav.state != OPS_NAV_ARMING &&
      g_ops_goal.request_id == g_ops_nav.ack_id);
    (void)visual_y_align_step(HAL_GetTick(), allow_visual, &visual_voltage);
#endif
    g_6020_voltage_cmd = visual_voltage;
    set_GM6020_motor_voltage(&hcan1, visual_voltage);
    osDelay(TASK_TOWER_PERIOD_MS);
  }
#else
  /* ── 塔吊遥控任务 ──
   * CH7 开关拨动 → 进入塔吊模式(此时底盘由 StartTask04 完全停止)。
   *   升降: 前进/后退摇杆(CH2 回中 992) → 电机 #5 速度控制(前进=升, 后退=降, 回中=停)。
   *         直接 X_V2_Vel_Control 速度控制, 不依赖位置反馈 → 无积分/无位置环跑飞。
   *   旋转: CH4(原底盘自转摇杆, 回中) → 6020 转速(速度环); 回中=角度环锁死当前位置。
   * 掉线/退出塔吊模式 → 停升降 + 6020 电压归零。 */
  uint16_t ch_mode, ch_fwd, ch_rot;
  float nfwd, nrot;
  float lift_vel_rpm;
  float rot_ref_rpm;
  float ang_err;
  float voltage;
  uint8_t lift_initialized = 0U;
  uint8_t tower_active = 0U;
  uint8_t yaw_feedback_fault = 0U;
  uint32_t yaw_feedback_epoch = 0U, current_yaw_epoch;
  moto_info_t yaw_feedback;
  float   yaw_unwrapped = 0.0f;   /* 连续(解缠绕)角度, 可超 8191 */
  float   hold_unwrapped = 0.0f;  /* 锁位目标(解缠绕角度) */
  int32_t yaw_prev = 0;           /* 上一拍转子角度, 计算增量用 */
  uint8_t rot_mode_active = 0U;   /* 上一拍是否处于摇杆速度模式(用于切换时复位速度环) */
  pi_target_t target;
  uint8_t auto_grip_color = 0U;
  int16_t grip_last_angle = 0;    /* 夹爪舵机上次写入角度(拨杆换档才更新, 减少写比较寄存器) */

  for (;;)
  {
    if (g_control_mode == CONTROL_MODE_AUTO || !crsf_is_linked(REMOTE_LINK_TIMEOUT_MS))
    {
      /* 自动夹爪由本任务统一控制；蓝色底盘动作在UART_RX_Task，升降/6020停止。 */
      if (lift_initialized) { X_V2_Stop_Now(TOWER_LIFT_MOTOR_ADDR, false); }
      set_GM6020_motor_voltage(&hcan1, 0);
      g_6020_voltage_cmd = 0;
      g_tower_mode_active = 0U;
      tower_active = 0U;
      taskENTER_CRITICAL();
      pi_link_get_target(&target);
      if (!target.valid || (target.color != 1U && target.color != 4U))
      {
        auto_grip_color = 0U;
        g_auto_red_grab_done = 0U;
      }
      /* 红色闭合、绿色张开；同色目标只触发一次，手动链路恢复即停止自动操作。 */
      if (g_control_mode == CONTROL_MODE_AUTO && !crsf_is_linked(REMOTE_LINK_TIMEOUT_MS) &&
          target.valid && (target.color == 1U || target.color == 4U))
      {
        if (auto_grip_color != target.color)
        {
          grip_last_angle = (target.color == 1U) ? TOWER_GRIP_ANGLE_LOW : TOWER_GRIP_ANGLE_HIGH;
          SG90_SetAngle(grip_last_angle);
          auto_grip_color = target.color;
        }
        g_auto_red_grab_done = (target.color == 1U) ? 1U : 0U;
      }
      taskEXIT_CRITICAL();
      osDelay(TASK_TOWER_PERIOD_MS);
      continue;
    }
    g_auto_red_grab_done = 0U;
    auto_grip_color = 0U;

    ch_mode = crsf_get_channel(REMOTE_CH_MODE);

    if (ch_mode <= REMOTE_MODE_THRESHOLD)
    {
      /* 非塔吊模式: 停执行器(升降/6020) */
      if (lift_initialized)  { X_V2_Stop_Now(TOWER_LIFT_MOTOR_ADDR, false); }
      set_GM6020_motor_voltage(&hcan1, 0);
      g_tower_mode_active = 0U;
      tower_active = 0U;
      osDelay(TASK_TOWER_PERIOD_MS);
      continue;
    }

    /* Stale 6020 feedback cancels the old hold. Fresh data alone cannot restart
     * rotation: require the rotation stick centred, then latch the new pose. */
    ch_rot = crsf_get_channel(REMOTE_CH_ROTATE);
    REMOTE_NORM(ch_rot, nrot);
    if (!gm6020_get_feedback(&yaw_feedback, &current_yaw_epoch) ||
        (tower_active && current_yaw_epoch != yaw_feedback_epoch))
      yaw_feedback_fault = 1U;
    if (yaw_feedback_fault && (!gm6020_get_feedback(&yaw_feedback, &current_yaw_epoch) ||
                               nrot > 0.01f || nrot < -0.01f))
    {
      if (lift_initialized) X_V2_Stop_Now(TOWER_LIFT_MOTOR_ADDR, false);
      set_GM6020_motor_voltage(&hcan1, 0);
      g_6020_voltage_cmd = 0;
      pid_reset(&gimbal_yaw_speed_pid);
      pid_reset(&gimbal_yaw_angle_pid);
      tower_active = 0U;
      g_tower_mode_active = 0U;
      osDelay(TASK_TOWER_PERIOD_MS);
      continue;
    }
    if (yaw_feedback_fault) {
      yaw_feedback_fault = 0U;
      tower_active = 0U;
    }
    yaw_feedback_epoch = current_yaw_epoch;

    /* ── 塔吊模式 ── */
    if (!lift_initialized)
    {
      /* 首次进入: 使能升降电机 #5 */
      X_V2_En_Control(TOWER_LIFT_MOTOR_ADDR, true, false);
      lift_initialized = 1U;
    }

    if (!tower_active)
    {
      /* 刚进入塔吊模式: 用当前 6020 角度作为回中锁位目标(解缠绕角度) */
      yaw_unwrapped = (float)yaw_feedback.rotor_angle;
      yaw_prev      = (int32_t)yaw_feedback.rotor_angle;
      hold_unwrapped = yaw_unwrapped;
      pid_reset(&gimbal_yaw_speed_pid);
      rot_mode_active = 0U;
      g_tower_mode_active = 1U;
      tower_active = 1U;
    }

    ch_fwd = crsf_get_channel(REMOTE_CH_FORWARD);
    ch_rot = crsf_get_channel(REMOTE_CH_ROTATE);

    /* 升降: 前进/后退摇杆 → 电机 #5 速度 (前进=升, 后退=降, 回中=停) */
    REMOTE_NORM(ch_fwd, nfwd);
    lift_vel_rpm = nfwd * TOWER_LIFT_MAX_RPM;

    if (lift_vel_rpm > 1.0f)
    {
      X_V2_Vel_Control(TOWER_LIFT_MOTOR_ADDR, TOWER_LIFT_DIR_UP, TOWER_LIFT_ACC_RPMPS, lift_vel_rpm, false);
    }
    else if (lift_vel_rpm < -1.0f)
    {
      X_V2_Vel_Control(TOWER_LIFT_MOTOR_ADDR, TOWER_LIFT_DIR_DOWN, TOWER_LIFT_ACC_RPMPS, -lift_vel_rpm, false);
    }
    else
    {
      /* 回中: 急停立即刹住。速度控制的 acc 同时是减速斜率, 回中发 vel=0 会按 acc 继续滑行减速 */
      X_V2_Stop_Now(TOWER_LIFT_MOTOR_ADDR, false);
    }

    /* 旋转: CH4 → 6020。偏离回中=速度环跟随; 回中=角度环锁定当前位置 */
    REMOTE_NORM(ch_rot, nrot);

    /* 解缠绕: 累计角度增量, 正确处理 0/8191 跨越。
     * 锁位误差用连续角度 → 推过 180° 也沿"原路返回", 不会突然反向(刚度突降)。 */
    {
      int32_t cur   = (int32_t)yaw_feedback.rotor_angle;
      int32_t delta = cur - yaw_prev;
      if (delta > 4096)       { delta -= 8192; }
      else if (delta < -4096) { delta += 8192; }
      yaw_unwrapped += (float)delta;
      yaw_prev = cur;
    }

    /* 模式切换(锁位↔摇杆)时复位速度环, 避免旧误差/微分记忆在切换瞬间打冲击 → 短暂失控震荡 */
    {
      uint8_t rot_active = (nrot > 0.01f || nrot < -0.01f) ? 1U : 0U;
      if (rot_active != rot_mode_active)
      {
        pid_reset(&gimbal_yaw_speed_pid);
        rot_mode_active = rot_active;
      }
    }

    if (nrot > 0.01f || nrot < -0.01f)
    {
      /* 摇杆偏离: 速度模式, 并同步把锁位目标更新到当前角度(松杆就锁在这里) */
      rot_ref_rpm = nrot * TOWER_ROTATE_SIGN * TOWER_ROTATE_MAX_RPM;
      voltage = pid_calc(&gimbal_yaw_speed_pid, rot_ref_rpm, (float)yaw_feedback.rotor_speed);
      hold_unwrapped = yaw_unwrapped;
    }
    else
    {
      /* 回中: 级联锁位。外环 位置误差→转速指令, 内环复用速度环(自带阻尼, 不易震荡)。
       * 位置误差用解缠绕角度(无 180° 翻转)。 */
      ang_err = hold_unwrapped - yaw_unwrapped;

      if (ang_err > TOWER_HOLD_ERR_MAX)       { ang_err = TOWER_HOLD_ERR_MAX; }
      else if (ang_err < -TOWER_HOLD_ERR_MAX) { ang_err = -TOWER_HOLD_ERR_MAX; }

      /* 外环速度阻尼: 用实测转速直接压低转速指令, 额外吸振(拨动激振/来回摆) */
      rot_ref_rpm = TOWER_HOLD_ANGLE_KP * ang_err - TOWER_HOLD_DAMP * (float)yaw_feedback.rotor_speed;
      if (rot_ref_rpm > TOWER_HOLD_MAX_SPEED)       { rot_ref_rpm = TOWER_HOLD_MAX_SPEED; }
      else if (rot_ref_rpm < -TOWER_HOLD_MAX_SPEED) { rot_ref_rpm = -TOWER_HOLD_MAX_SPEED; }

      voltage = pid_calc(&gimbal_yaw_speed_pid, rot_ref_rpm, (float)yaw_feedback.rotor_speed);
    }

    g_6020_voltage_cmd = (int16_t)voltage;   /* 诊断: 记录本拍 6020 电压指令 */
    set_GM6020_motor_voltage(&hcan1, (int16_t)voltage);

    /* 夹爪舵机: CH5(通道5) 三段拨杆 → 三档角度。只在换档时写比较寄存器, 避免每拍抖动。 */
    {
      uint16_t ch_grip = crsf_get_channel(TOWER_GRIP_CH_INDEX);
      int16_t  grip_angle;

      if (ch_grip < TOWER_GRIP_LOW_TH)       { grip_angle = TOWER_GRIP_ANGLE_LOW; }
      else if (ch_grip > TOWER_GRIP_HIGH_TH) { grip_angle = TOWER_GRIP_ANGLE_HIGH; }
      else                                   { grip_angle = TOWER_GRIP_ANGLE_MID; }

      if (grip_angle != grip_last_angle)
      {
        SG90_SetAngle(grip_angle);
        grip_last_angle = grip_angle;
      }
    }

    osDelay(TASK_TOWER_PERIOD_MS);
  }
#endif
  /* USER CODE END StartTask06 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ── GM6020 云台辅助函数（对齐 F407VET6） ─────────────────── */

/* GM6020 辅助函数 — 暂时禁用，恢复 TOWER_Task 时解开（下方 #if 0 到 #endif 全部解开） */
#if 0

/* 保持当前位置一段时间的 PID 控制（阻塞式） */
static void gimbal_hold_control(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < ms)
  {
    int16_t yaw_voltage = gimbal_update(motor_yaw_info.rotor_angle,
                                        motor_yaw_info.rotor_speed);
    set_GM6020_motor_voltage(&hcan1, yaw_voltage);
    osDelay(TASK_UNUSED_PERIOD_MS);  /* 500Hz */
  }
}

/* 等待到达目标位置，带超时保护（阻塞式） */
static void gimbal_wait_reached(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < timeout_ms)
  {
    int16_t yaw_voltage = gimbal_update(motor_yaw_info.rotor_angle,
                                        motor_yaw_info.rotor_speed);
    set_GM6020_motor_voltage(&hcan1, yaw_voltage);

    if (gimbal_is_target_reached(motor_yaw_info.rotor_angle,
                                 motor_yaw_info.rotor_speed))
    {
      gimbal_hold_control(200U);  /* 到达稳住 200ms 防过冲 */
      return;
    }
    osDelay(TASK_UNUSED_PERIOD_MS);  /* 500Hz */
  }
}

#endif /* #if 0 — GM6020 辅助函数 */

/* USER CODE END Application */
