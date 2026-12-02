/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本头文件无独立可调常量；OPS_PI为数学常量。OpsGeometry的标定输入由ops_geometry传入，源头为ops_config.h。
 * 几何角度实参为度、轮径/位置为mm、ppr为count/rev；OpsPose内部x_mm/y_mm为mm、yaw为rad。
 * OpsImuParser.good/bad/yaw_raw等是SDK反馈，不能作为航向目标修改；对外14字节协议布局不属于调参。
 */
#ifndef OPS_CORE_H
#define OPS_CORE_H
#include <stdint.h>
#define OPS_PI 3.14159265358979323846f
typedef struct { float c1,s1,c2,s2,lever1,lever2,mm1,mm2,det,yaw_xy_sign; } OpsGeometry;
typedef struct { float x_mm,y_mm,yaw; } OpsPose;
typedef struct { uint8_t data[11]; uint8_t used; uint32_t good,bad; int16_t yaw_raw; } OpsImuParser;
void ops_geometry(OpsGeometry *g,float a,float b,float rx1,float ry1,float rx2,float ry2,float dia1,float dia2,uint32_t ppr1,uint32_t ppr2);
int ops_integrate(OpsPose *p,const OpsGeometry *g,int32_t n1,int32_t n2,float dtheta);
float ops_wrap(float a);
uint8_t ops_crc8(const uint8_t *data,uint32_t n);
void ops_packet(uint8_t out[14],const OpsPose *p);
int ops_imu_byte(OpsImuParser *p,uint8_t b);
void ops_imu_init(void);
int32_t ops_mod_delta(uint32_t now,uint32_t previous);
#endif
