/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * bsp_can.c的GM6020_CAN_TX_TIMEOUT_MS为发送邮箱等待上限(ms)；set_GM6020_motor_voltage的v1为协议电压指令值。
 * 接收0x208、发送0x1FF和数据位置绑定当前6020 ID；不是PID参数，调整须同步电机地址/滤波/报文布局。
 * motor_yaw_info、can_cnt、丢包计数是反馈诊断；速度/角度增益在6020_pid.c和freertos.c。
 */
#ifndef __BSP_CAN_H_
#define __BSP_CAN_H_
 
#include "main.h"
#include "can.h"
#include "stm32f4xx.h"
 
typedef struct
{
    uint16_t can_id;//电机ID
    int16_t  set_voltage;//设定的电压值
    uint16_t rotor_angle;//机械角度
    int16_t  rotor_speed;//转速
    int16_t  torque_current;//扭矩电流
    uint8_t  temp;//温度
}moto_info_t;

extern volatile moto_info_t motor_yaw_info;
extern volatile uint16_t can_cnt;
extern volatile uint16_t g_6020_tx_drop_count;  /* 0x1FF 命令超时丢弃计数(诊断) */
 
void can_filter_init(void);
void set_GM6020_motor_voltage(CAN_HandleTypeDef* hcan,int16_t v1);
 
#endif // __BSP_CAN_H_