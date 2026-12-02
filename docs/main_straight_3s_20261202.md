当前启动测试已切换为[OPS绝对X=0.10m、Y=0持续保持](ops_hold_x100mm_20261202.md)。下文四向定时接口保留，当前不自动调用。

# chassis四向定时平移与OPS航向保持

## 调用入口

实现位于firmware/Lib/chassis/Src/chassis.c，声明位于firmware/Lib/chassis/Inc/chassis.h。main.c只提交一次动作，定时、方向、状态和航向保持均由底盘封装。

以下任选一个调用，每次仅提交一个动作：

```c
chassis_forward_for(0.2f, 3000U);  // 车体前进
chassis_backward_for(0.2f, 3000U); // 车体后退
chassis_left_for(0.2f, 3000U);     // 车体左移
chassis_right_for(0.2f, 3000U);    // 车体右移
```

速度为正数，单位m/s；方向由函数选择，不能传负速度来反向。时间单位ms，范围1..60000。速度不得超过对应车体轴现有限速g_max_vx/g_max_vy（当前均1.2m/s）；轮速与控制环还会约束实际运动。返回true表示接受请求，false表示参数无效或已有等待/运行中的请求。调用非阻塞，不能在循环里重复提交，也不能将上述四行连写当成动作队列；完成/中止后才可明确提交下一项。

当前main保留chassis_forward_for(BOOT_STRAIGHT_SPEED_MPS, BOOT_STRAIGHT_DURATION_MS)，顶部参数0.2m/s、3000ms。按原PA0 KEY启动后等待底盘ready及新鲜OPS航向，从实际起步开始计时3秒，到时停车；不持续位置保持。

## 执行与航向

StartTask04仍是唯一非零目标写入者：OPS_UART_ServiceReceive及ops_nav_receive_pose只接收、检查原14字节帧/CRC/新鲜度，不执行OPS运动导航；chassis_set_heading_feedback送入HWT101航向，再调用chassis_timed_poll(now,g_chassis_ready)。StartTask02继续原chassis_update闭环和CAN调度，没有新增线程抢写。

四向函数共同使用一个请求/状态机，运动期间复用原chassis_forward/backward/move_left/move_right，方向为车体系前/后/左/右，不是OPS世界坐标。起步前先清平移边沿，锁定本次起步OPS航向；后续每帧只更新实测角，底盘航向PI进行纠偏。没有XY位置到点/横向偏差纠正，也不调用OPS定时直行函数。

CHASSIS_TIMED_HEADING_WZ_LIMIT_RADPS=0.1rad/s、CHASSIS_TIMED_MAX_DURATION_MS=60000ms位于chassis.c顶部。航向P/I及积分限制仍用chassis.c现有值；角速度环反馈来自轮速。BMI088仍不初始化/读取。电机增益、ID/方向表、引脚、CubeMX、F5 HEX/AXF配置及F103固件不改。

## 状态与停止

调试观察g_chassis_timed_state：0=WAITING，1=RUNNING，2=DONE，3=ABORTED，4=IDLE。旧main.c的g_chassis_straight_test_state及周期函数已移除。

未启动时等待ready和新鲜OPS；运行中失去ready/有效航向则中止，超过150ms未更新航向时底盘更新服务也会归零，恢复通信不自动续跑。底盘更新服务在到时/撤销时同样执行零目标保护，避免仅依赖目标任务准时调度。正常动作结束不形成额外长期锁，保持现有非定时底盘接口。

chassis_timed_cancel()撤销等待或运行请求；停止由现有目标服务/电机更新任务执行，不从调用线程发送CAN。四向接口可在main启动调度器前或任务上下文调用，非零目标执行与反馈处理必须继续由StartTask04独占；不可与OPS导航或手动控制同时争写。

## 修改和验证

修改文件：firmware/Core/Src/main.c、firmware/Core/Inc/main.h、firmware/Core/Src/freertos.c、firmware/Lib/chassis/Src/chassis.c、firmware/Lib/chassis/Inc/chassis.h及本记录。修改前备份.local/chassis-timed-directions-before-20261202/；原有用户独立改动保留，未混入提交。

命令：./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe

Keil rebuild通过，0 Error / 14个原有Warning；Code=53240、RO=1404、RW=1128、ZI=38712。本地日志.local/keil-20261202-201529-085.log。

git -c core.whitespace=cr-at-eol diff --cached --check通过。编译针对当前本地工作区；不提交日志、备份或编译产物。

遵照用户要求，未运行离线测试、仿真、烧录或硬件操作。四向实机效果、航向纠偏方向/抖动及1号/4号轮少转问题均UNVERIFIED，不能声称已修复。
