#include "ops_core.h"
#include <math.h>
#include <string.h>

void ops_geometry(OpsGeometry *g,float a,float b,float rx1,float ry1,float rx2,float ry2,float dia1,float dia2,uint32_t ppr1,uint32_t ppr2)
{
    a*=OPS_PI/180.0f;b*=OPS_PI/180.0f;
    g->c1=cosf(a);g->s1=sinf(a);g->c2=cosf(b);g->s2=sinf(b);
    g->det=g->c1*g->s2-g->s1*g->c2;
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
    float q1,q2,dx,dy,half,gain,c,s;
    if(fabsf(g->det)<0.1f || g->mm1<=0 || g->mm2<=0)return 0;
    q1=(float)n1*g->mm1-g->lever1*dtheta;
    q2=(float)n2*g->mm2-g->lever2*dtheta;
    dx=(q1*g->s2-g->s1*q2)/g->det;
    dy=(g->c1*q2-q1*g->c2)/g->det;
    half=dtheta*.5f;
    gain=fabsf(half)<0.0001f?1-half*half/6:sinf(half)/half;
    c=cosf(p->yaw+half);s=sinf(p->yaw+half);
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
        { uint16_t v=(uint16_t)p->data[6]|((uint16_t)p->data[7]<<8);
          p->yaw_raw=v<32768?(int16_t)v:(int16_t)((int32_t)v-65536); }
        p->good++;return 1;
    }
    p->bad++;
    for(k=1;k<11 && p->data[k]!=0x55;k++){}
    p->used=(uint8_t)(11-k);
    if(p->used)memmove(p->data,p->data+k,p->used);
    return 0;
}
