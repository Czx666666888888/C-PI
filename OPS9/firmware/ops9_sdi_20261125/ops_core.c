/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 本文件无独立常规标定宏；ops_geometry实参a/b为度、rx/ry/dia为mm、ppr为上升沿计数/圈，由main/ops_config.h传入。
 * OpsGeometry.yaw_xy_sign由应用设置；mm1/mm2=pi*直径/PPR，lever由轮子偏置推导，调整标定入口而非改这些计算结果。
 * ops_integrate中fabs(det)<0.1为几何退化拒绝界限，half<0.0001rad为小角数值分支，属于算法数值条件，本次不改。
 * HWT101普通协议/SDK地址0x50、0x55/0x53角度帧、11字节和校验为设备协议；OPS帧0x5c/14字节/CRC8为两端固定协议。
 * ops_packet内部mm乘0.001转m，yaw保持rad；这些是单位换算，不是调参增益。
 */
#include "ops_core.h"
#include <math.h>
#include <string.h>
#include "vendor/witmotion/wit_c_sdk.h"

static OpsImuParser *sdk_parser;
static void imu_register_update(uint32_t first,uint32_t count)
{
    if(sdk_parser && first<=Yaw && first+count>Yaw){
        sdk_parser->yaw_raw=sReg[Yaw];
        sdk_parser->good++;
    }
}
void ops_imu_init(void)
{
    sdk_parser=0;
    WitInit(WIT_PROTOCOL_NORMAL,0x50);
    WitRegisterCallBack(imu_register_update);
}

void ops_geometry(OpsGeometry *g,float a,float b,float rx1,float ry1,float rx2,float ry2,float dia1,float dia2,uint32_t ppr1,uint32_t ppr2)
{
    a*=OPS_PI/180.0f;b*=OPS_PI/180.0f;
    g->c1=cosf(a);g->s1=sinf(a);g->c2=cosf(b);g->s2=sinf(b);
    g->det=g->c1*g->s2-g->s1*g->c2;
    g->yaw_xy_sign=1.0f; /* Generic mathematical XY; application selects measured convention. */
    g->lever1=-g->c1*ry1+g->s1*rx1;
    g->lever2=-g->c2*ry2+g->s2*rx2;
    g->mm1=ppr1?OPS_PI*dia1/(float)ppr1:0;
    g->mm2=ppr2?OPS_PI*dia2/(float)ppr2:0;
}
float ops_wrap(float a)
{
    while(a>OPS_PI)a-=2*OPS_PI;
    while(a< -OPS_PI)a+=2*OPS_PI;
    return a;
}
int32_t ops_mod_delta(uint32_t now,uint32_t previous)
{
    uint32_t v=now-previous;
    /* Defined arithmetic, including wrap; caller's interval must be <2^31. */
    return v<=0x7fffffffu?(int32_t)v:-(int32_t)(0xffffffffu-v)-1;
}
int ops_integrate(OpsPose *p,const OpsGeometry *g,int32_t n1,int32_t n2,float dtheta)
{
    float travel1,travel2,dx,dy,half,gain,c,s,dxy;
    if(fabsf(g->det)<0.1f || g->mm1<=0 || g->mm2<=0)return 0;
    dxy=g->yaw_xy_sign*dtheta;
    travel1=(float)n1*g->mm1-g->lever1*dxy;
    travel2=(float)n2*g->mm2-g->lever2*dxy;
    dx=(travel1*g->s2-g->s1*travel2)/g->det;
    dy=(g->c1*travel2-travel1*g->c2)/g->det;
    half=dxy*.5f;
    gain=fabsf(half)<0.0001f?1-half*half/6:sinf(half)/half;
    c=cosf(g->yaw_xy_sign*p->yaw+half);s=sinf(g->yaw_xy_sign*p->yaw+half);
    p->x_mm+=gain*(dx*c-dy*s);p->y_mm+=gain*(dx*s+dy*c);p->yaw+=dtheta;
    return 1;
}
uint8_t ops_crc8(const uint8_t *data,uint32_t n)
{
    uint8_t crc=0xff;uint32_t i,j;
    for(i=0;i<n;i++){
        crc^=data[i];for(j=0;j<8;j++)crc=(crc&1u)?(uint8_t)((crc>>1)^0x8c):(uint8_t)(crc>>1);
    }
    return crc;
}
void ops_packet(uint8_t out[14],const OpsPose *p)
{
    float x=p->x_mm*.001f,y=p->y_mm*.001f;
    out[0]=0x5c;memcpy(out+1,&x,4);memcpy(out+5,&y,4);memcpy(out+9,&p->yaw,4);out[13]=ops_crc8(out,13);
}
int ops_imu_byte(OpsImuParser *p,uint8_t b)
{
    uint8_t sum=0;uint32_t i,k;
    if(!p->used && b!=0x55)return 0;
    p->data[p->used++]=b;
    if(p->used<11)return 0;
    for(i=0;i<10;i++)sum=(uint8_t)(sum+p->data[i]);
    if(sum==p->data[10] && p->data[0]==0x55){
        p->used=0;
        if(p->data[1]!=0x53)return 0;
        /* Keep the bounded framing/error diagnostics, but source yaw from the
           actual vendor SDK register callback. Only validated angle frames enter
           the SDK, avoiding its overlapping memcpy resync path on corrupt input. */
        {
            uint32_t before=p->good;
            sdk_parser=p;
            for(i=0;i<11;i++)WitSerialDataIn(p->data[i]);
            sdk_parser=0;
            return p->good!=before;
        }
    }
    p->bad++;
    for(k=1;k<11 && p->data[k]!=0x55;k++){}
    p->used=(uint8_t)(11-k);
    if(p->used)memmove(p->data,p->data+k,p->used);
    return 0;
}
