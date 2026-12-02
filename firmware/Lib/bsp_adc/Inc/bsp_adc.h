/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * bsp_adc.c的采样时间ADC_SAMPLETIME_3CYCLES、单次等待10ms、校准200次/最多3次重试及重试间隔1ms可影响读取耗时。
 * 校准样本数200在循环和计算分子两处出现，调整必须同步；voltage_vrefint_proportion是V/count校准结果，会被初始化覆盖。
 * 电池电压倍率10.090909...来自实际分压电阻；内部参考1.2V、温度0.76V/400/25度为换算依据，需实测校准而非运动调参。
 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

void init_vrefint_reciprocal(void);
float get_temperature(void);
float get_battery_voltage(void);

#endif
