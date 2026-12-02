/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本头文件没有独立调参值；imu_set_baud输入bit/s，serial_write长度为字节，test_drive位图仅用于显式调试。
 * F_COUNT_X/Y, F_RATE_X/Y, F_TIMING, F_UART_LOSS是故障位编号，不是保护阈值；阈值在ops_config.h。
 * HwSnapshot/ops_ms/ops_clock_hz为硬件快照、ms时基和Hz时钟反馈，计数在VS Code用(int)snap.count[n]查看有符号值。
 */
#ifndef OPS_PLATFORM_H
#define OPS_PLATFORM_H
#include <stdint.h>
#include "stm32f1xx.h"
#define F_COUNT_X 1u
#define F_COUNT_Y 2u
#define F_RATE_X 4u
#define F_RATE_Y 8u
#define F_TIMING 16u
#define F_UART_LOSS 32u
typedef struct {
    uint32_t count[2],raw[2],hardware[2],index[2],dir_edges[2];
    uint32_t faults,uart1_errors,uart2_errors,tx_drops;
    uint8_t step[2],dir[2],idx[2];
} HwSnapshot;
extern volatile uint32_t ops_ms;
extern uint32_t ops_clock_hz;
void platform_init(void);
void hw_sample(void);
void hw_snapshot(HwSnapshot *s);
void hw_clear_faults(void);
void hw_watchdog_feed(void);
void hw_led(uint8_t on);
int uart1_get(void);
int uart2_get(void);
int serial_write(const void *p,uint16_t n);
void imu_set_baud(uint32_t baud);
void test_drive_enable(void);
void test_drive(uint8_t bits);
void test_drive_disable(void);
#endif
