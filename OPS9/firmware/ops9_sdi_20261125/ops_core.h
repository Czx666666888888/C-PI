/* 本接口文件无独立调参值；实际参数集中在对应.c文件顶部，公共配置见robot_control_config.h或OPS的ops_config.h。 */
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
