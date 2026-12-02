/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 主要参数统一在ops_config.h：轮径(mm)、PPR、计数符号、轴向角(度)、轮子偏置(mm)、超时和报告周期(ms)。
 * imu_bauds[]是HWT101自动扫描波特率候选，未收到IMU每1200ms切换；失联5000ms后可重启扫描，外发串口固定在platform.c配置。
 * text_mode初值OPS_DEBUG：debug默认文本、product默认14字节二进制；!TEXT/!BIN可运行切换，调试文本不能送入C板二进制接收。
 * !ZERO重设软件原点；旧安装命令0x30..33会改变轴向，日常安装默认应改ops_config.h且与C板坐标一致。
 * output[512]/line[64]为文本缓冲，调整须同步长度限制；LED正常/故障半周期500/100ms仅是显示。
 * OPS_DEBUG的外接脉冲自检有100脉冲/方向、2ms电平间隔等固定测试激励，不是正常定位调参；本次不执行测试。
 * snap/imu/pose/valid/app_fault为实时监视状态，不直接写作校准值；官方SDK yaw_raw换算和协议编码在ops_core.c。
 */
#include "ops_config.h"
#include "platform.h"
#include "ops_core.h"
#include <stdio.h>
#include <string.h>

static OpsGeometry geometry;
static OpsPose pose;
static OpsImuParser imu;
static HwSnapshot snap;
static uint8_t text_mode=OPS_DEBUG,imu_seen,pose_started,valid;
static uint32_t imu_at,imu_baud_index,imu_scan_at,report_at,binary_at,pose_at;
static uint32_t base_count[2],app_fault;
static uint32_t pose_imu_good,binary_imu_good;
static float imu_previous_raw,heading,last_heading;
static const uint32_t imu_bauds[]={115200,9600,38400,57600,19200,4800,230400};
static char output[512],line[64];
static uint8_t line_used,line_active,command_pending;
#define F_IMU_GAP 0x100u
#define F_GEOMETRY 0x200u

static void say(const char *s){if(text_mode)serial_write(s,(uint16_t)strlen(s));}
static void make_geometry(float a,float b)
{
    ops_geometry(&geometry,a,b,OPS_WHEEL_X_RX_MM,OPS_WHEEL_X_RY_MM,
        OPS_WHEEL_Y_RX_MM,OPS_WHEEL_Y_RY_MM,OPS_DIAMETER_X_MM,OPS_DIAMETER_Y_MM,OPS_PPR_X,OPS_PPR_Y);
    geometry.yaw_xy_sign=OPS_YAW_TO_XY_SIGN;
}
static void zero_origin(void)
{
    hw_sample();hw_snapshot(&snap);hw_clear_faults();
    pose.x_mm=pose.y_mm=pose.yaw=0;
    base_count[0]=snap.count[0];base_count[1]=snap.count[1];last_heading=heading;
    app_fault=0;valid=0;pose_started=imu_seen && ops_ms-imu_at<=OPS_IMU_TIMEOUT_MS;
    say("OK ZERO: software origin; encoder totals and INDEX retained.\r\n");
}
static void report(void)
{
    int n;
    hw_snapshot(&snap);
    n=snprintf(output,sizeof(output),
        "t=%lu X S/D/I=%u/%u/%u C=%ld RAW=%lu HW=%lu Z=%lu DIRchg=%lu "
        "Y S/D/I=%u/%u/%u C=%ld RAW=%lu HW=%lu Z=%lu DIRchg=%lu "
        "IMU=%s baud=%lu good=%lu bad=%lu Uerr=%lu/%lu TXdrop=%lu "
        "F=0x%lX VALID=%u CLK=%lu POS_mm=%.2f,%.2f YAW_deg=%.2f\r\n",
        (unsigned long)ops_ms,snap.step[0],snap.dir[0],snap.idx[0],(long)ops_mod_delta(snap.count[0],0),
        (unsigned long)snap.raw[0],(unsigned long)snap.hardware[0],(unsigned long)snap.index[0],(unsigned long)snap.dir_edges[0],
        snap.step[1],snap.dir[1],snap.idx[1],(long)ops_mod_delta(snap.count[1],0),
        (unsigned long)snap.raw[1],(unsigned long)snap.hardware[1],(unsigned long)snap.index[1],(unsigned long)snap.dir_edges[1],
        imu_seen && ops_ms-imu_at<=OPS_IMU_TIMEOUT_MS?"OK":"WAIT",
        (unsigned long)imu_bauds[imu_baud_index],(unsigned long)imu.good,(unsigned long)imu.bad,
        (unsigned long)snap.uart1_errors,(unsigned long)snap.uart2_errors,(unsigned long)snap.tx_drops,
        (unsigned long)(snap.faults|app_fault),valid,(unsigned long)ops_clock_hz,
        (double)pose.x_mm,(double)pose.y_mm,(double)(pose.yaw*180/OPS_PI));
    if(n>0 && n<(int)sizeof(output))serial_write(output,(uint16_t)n);
}

#if OPS_DEBUG
/* Requires encoder unplugged. Three external jumpers with 1k series resistors:
   PA4->J_ENC pin3 STEP, PA5->pin4 DIR, PB0->pin5 INDEX. Common board GND.
   Test outputs remain high impedance until explicit !TEST command. */
static struct {
    uint8_t active,axis,stage,pattern,bits,level_fail;
    uint16_t pulses;
    uint32_t due,raw0,hw0,count0,index0;
} test;
static void stop_test(void)
{
    test_drive(0);test_drive_disable();test.active=0;pose_started=0;valid=0;
}
static void start_test(uint8_t axis)
{
    if(test.active){say("ERR TEST already running; !STOP first\r\n");return;}
    memset(&test,0,sizeof(test));test.active=1;test.axis=axis;test.due=ops_ms+50;
    test_drive_enable();test_drive(0);valid=0;pose_started=0;
    say("TEST START: external jumpers required; encoder must be UNPLUGGED.\r\n");
}
static void test_task(void)
{
    uint32_t a=test.axis;int n;
    if(!test.active || (int32_t)(ops_ms-test.due)<0)return;
    hw_sample();hw_snapshot(&snap);
    if(test.stage==0){
        uint8_t actual=(uint8_t)(snap.step[a]|(snap.dir[a]<<1)|(snap.idx[a]<<2));
        if(actual!=test.pattern)test.level_fail++;
        n=snprintf(output,sizeof(output),"TEST %c STATIC input(S,D,I)=%u,%u,%u received=%u,%u,%u %s\r\n",
            a?'Y':'X',test.pattern&1,(test.pattern>>1)&1,(test.pattern>>2)&1,snap.step[a],snap.dir[a],snap.idx[a],actual==test.pattern?"PASS":"FAIL");
        serial_write(output,(uint16_t)n);
        test.pattern++;
        if(test.pattern<8){test_drive(test.pattern);test.due=ops_ms+50;}
        else{test.stage=1;test_drive(2);test.due=ops_ms+20;}
    }else if(test.stage==1){
        test.raw0=snap.raw[a];test.hw0=snap.hardware[a];test.count0=snap.count[a];test.index0=snap.index[a];
        test.stage=2;test.due=ops_ms+2;
    }else if(test.stage==2 || test.stage==4){
        if(!test.bits){test.bits=1;test_drive((test.stage==2?2:0)|1);}
        else{
            test.bits=0;test_drive(test.stage==2?2:0);test.pulses++;
            if(test.pulses==100){test.pulses=0;test.stage++;test.due=ops_ms+20;return;}
        }
        test.due=ops_ms+2;
    }else if(test.stage==3){
        int32_t delta=ops_mod_delta(snap.count[a],test.count0);
        int32_t expected=100*(a?OPS_SIGN_Y:OPS_SIGN_X);
        if(delta!=expected)test.level_fail++;
        n=snprintf(output,sizeof(output),"TEST %c FORWARD signed_delta=%ld expected=%ld %s\r\n",a?'Y':'X',(long)delta,(long)expected,delta==expected?"PASS":"FAIL");
        serial_write(output,(uint16_t)n);
        test_drive(0);test.stage=4;test.due=ops_ms+20;
    }else if(test.stage==5){test_drive(4);test.stage=6;test.due=ops_ms+10;}
    else{
        uint32_t nr=snap.raw[a]-test.raw0,nh=snap.hardware[a]-test.hw0,ni=snap.index[a]-test.index0;
        int32_t net=ops_mod_delta(snap.count[a],test.count0);
        uint8_t pass=!test.level_fail && nr==200 && nh==200 && ni==1 && net==0;
        n=snprintf(output,sizeof(output),"TEST %c END static_fail=%u RAW=%lu HW=%lu net=%ld INDEX=%lu %s\r\n",
            a?'Y':'X',test.level_fail,(unsigned long)nr,(unsigned long)nh,(long)net,(unsigned long)ni,pass?"PASS":"FAIL");
        serial_write(output,(uint16_t)n);stop_test();
    }
}
#endif

static void execute_line(void)
{
    line[line_used]=0;
    if(!strcmp(line,"TEXT")){text_mode=1;say("OK TEXT 115200 8N1; !STATUS !ZERO !BIN !HELP\r\n");}
    else if(!strcmp(line,"BIN")){text_mode=0;} /* Never inject an ASCII ACK into binary mode. */
    else if(!strcmp(line,"STATUS")){text_mode=1;report();}
    else if(!strcmp(line,"ZERO"))zero_origin();
    else if(!strcmp(line,"HELP")){
        text_mode=1;
        say("!TEXT !BIN !STATUS !ZERO !HELP; binary C5 22 reset, C5 30..33 install mode.\r\n");
#if OPS_DEBUG
        say("DEBUG: !TEST X / !TEST Y require PA4/PA5/PB0 -> STEP/DIR/INDEX via 1k; unplug encoder; !STOP.\r\n");
#endif
    }
#if OPS_DEBUG
    else if(!strcmp(line,"TEST X")){text_mode=1;start_test(0);}
    else if(!strcmp(line,"TEST Y")){text_mode=1;start_test(1);}
    else if(!strcmp(line,"STOP")){stop_test();say("OK test outputs high-Z\r\n");}
#endif
    else say("ERR command; use !HELP\r\n");
}
static void commands(void)
{
    int b;
    while((b=uart2_get())>=0){
        if(command_pending){
            command_pending=0;
            if(b==0x22)NVIC_SystemReset();
            if(b>=0x30 && b<=0x33){
                static const float a[]={90,0,-90,180},c[]={180,90,0,-90};
                make_geometry(a[b-0x30],c[b-0x30]);zero_origin();
            }
            if(b==0xc5)command_pending=1;
            continue;
        }
        if(b==0xc5){command_pending=1;line_active=0;continue;}
        if(b=='!'){line_active=1;line_used=0;continue;}
        if(!line_active)continue;
        if(b=='\n' || b=='\r'){line_active=0;execute_line();continue;}
        if(b<32 || b>126 || line_used>=sizeof(line)-1){line_active=0;continue;}
        line[line_used++]=(char)b;
    }
}
static void receive_imu(void)
{
    int b;
    while((b=uart1_get())>=0){
        if(ops_imu_byte(&imu,(uint8_t)b)){
            float yaw=(float)imu.yaw_raw*(OPS_PI/32768.0f)*(float)OPS_IMU_SIGN;
            if(!imu_seen){heading=yaw;imu_previous_raw=yaw;imu_seen=1;pose_started=0;}
            else if(ops_ms-imu_at>OPS_IMU_TIMEOUT_MS){
                app_fault|=F_IMU_GAP;heading=yaw;imu_previous_raw=yaw;pose_started=0;
            }else{heading+=ops_wrap(yaw-imu_previous_raw);imu_previous_raw=yaw;}
            imu_at=ops_ms;
        }
    }
    if(!imu_seen && ops_ms-imu_scan_at>=1200){
        imu_baud_index=(imu_baud_index+1)%(sizeof(imu_bauds)/sizeof(imu_bauds[0]));
        imu_set_baud(imu_bauds[imu_baud_index]);imu.used=0;imu_scan_at=ops_ms;
    }
    if(imu_seen && ops_ms-imu_at>OPS_IMU_TIMEOUT_MS){app_fault|=F_IMU_GAP;valid=0;}
    if(imu_seen && ops_ms-imu_at>5000 && ops_ms-imu_scan_at>=1200){
        imu_baud_index=(imu_baud_index+1)%(sizeof(imu_bauds)/sizeof(imu_bauds[0]));
        imu_set_baud(imu_bauds[imu_baud_index]);imu.used=0;imu_scan_at=ops_ms;
    }
}
static void positioning(void)
{
    int32_t dx,dy;float dt;
    hw_snapshot(&snap);
    if(!imu_seen || ops_ms-imu_at>OPS_IMU_TIMEOUT_MS || snap.faults || app_fault){valid=0;return;}
#if OPS_DEBUG
    if(test.active){valid=0;return;}
#endif
    if(!pose_started){
        base_count[0]=snap.count[0];base_count[1]=snap.count[1];last_heading=heading;pose_started=1;
        pose_imu_good=imu.good;valid=1;return;
    }
    /* Integrate only upon a fresh yaw observation. Accumulate all wheel pulses
       between IMU frames; do not assign a new yaw to an arbitrary 1 ms slice. */
    {
        static uint32_t last_good;
        if(last_good==imu.good)return;
        last_good=imu.good;
    }
    dx=ops_mod_delta(snap.count[0],base_count[0]);dy=ops_mod_delta(snap.count[1],base_count[1]);
    dt=heading-last_heading;
    if(!ops_integrate(&pose,&geometry,dx,dy,dt)){app_fault|=F_GEOMETRY;valid=0;return;}
    base_count[0]=snap.count[0];base_count[1]=snap.count[1];last_heading=heading;
    pose_imu_good=imu.good;valid=1;
}
int main(void)
{
    uint32_t sampled=0;uint8_t packet[14];
    platform_init();ops_imu_init();make_geometry(OPS_AXIS_X_DEG,OPS_AXIS_Y_DEG);
    say("OPS9 SDI DEBUG v1.0 20261125; PPR=1024 rising/x1; wheel=58mm; USART2=115200 8N1\r\n");
    say("All encoder signals are INPUTS. RAW/HW compare independent EXTI and timer counts. !HELP\r\n");
    while(1){
        hw_watchdog_feed();commands();receive_imu();
        if(sampled!=ops_ms){
            sampled=ops_ms;hw_sample();
#if OPS_DEBUG
            test_task();
#endif
            if(ops_ms-pose_at>=OPS_POSE_PERIOD_MS){pose_at=ops_ms;positioning();}
        }
        if(text_mode && ops_ms-report_at>=OPS_REPORT_PERIOD_MS){report_at=ops_ms;report();}
        hw_snapshot(&snap);
        if(!text_mode && valid && pose_imu_good!=binary_imu_good && !(snap.faults|app_fault) && imu_seen && ops_ms-imu_at<=OPS_IMU_TIMEOUT_MS && ops_ms-binary_at>=OPS_BINARY_PERIOD_MS){
            binary_at=ops_ms;ops_packet(packet,&pose);
            if(serial_write(packet,14))binary_imu_good=pose_imu_good;
        }
        hw_led((uint8_t)((ops_ms/((valid && !(snap.faults|app_fault))?500:100))&1));
    }
}
