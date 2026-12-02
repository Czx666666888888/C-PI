/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

void init_vrefint_reciprocal(void);
float get_temperature(void);
float get_battery_voltage(void);

#endif
