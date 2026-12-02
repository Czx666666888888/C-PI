# 直接底盘3秒直行与OPS航向保持

按用户最终要求，继续使用chassis.c的chassis_forward控制直行，航向取OPS回传的HWT101；当前测试不初始化或读取C板BMI088，不执行OPS到点/定时直行导航。

## 行为

main.c中的chassis_straight_test_init登记一次测试。顶部BOOT_STRAIGHT_SPEED_MPS=0.2f(m/s)、BOOT_STRAIGHT_DURATION_MS=3000U(ms)，按原PA0 KEY启动后等待底盘ready及OPS至少两帧有效定位，随后开始3秒计时。

StartTask04通过新增的ops_nav_receive_pose仅进行原串口收帧、CRC、格式与新鲜度检查，向chassis_set_heading_feedback传入yaw_rad、原接收时间及valid；不调用ops_nav_step，不读取目标邮箱或生成导航速度。接收函数由原ops_nav_step中的收帧段提取，普通导航分支继续复用它。

main中的测试周期函数仍调用chassis_forward(0.2f)，到时调用chassis_forward(0.0f)。chassis_set_target仅在进入平移时锁存当前OPS航向作为目标，后续每帧只更新实测角度，chassis_update用原航向PI计算纠偏，绕回误差使用[-pi,pi]。原车体/单轮速度环及CAN调度保留，角速度环反馈仍来自轮速，不从HWT101角度差分构造角速度。

纠偏输出上限由freertos.c顶部STRAIGHT_HEADING_WZ_LIMIT_RADPS=0.1f设置，航向P使用TASK_HEADING_KP，I及积分限幅沿用chassis.c现有值。chassis.c的默认航向输出上限保持0，测试初始化显式设置0.1，输出经过角速度环后再次限幅。OPS正方向仍为物理逆时针yaw增加；本次运动是车体前进，不按世界XY做位置纠偏。

OPS无效/串口接收错误使本次测试中止；超过150ms未更新，底盘任务也会归零。main状态0等底盘/OPS，1运行，2到时结束，3中止；运行中失效后恢复通信不自动续跑。结束后不持续位置保持。

本轮曾短暂编辑/编译BMI088方案，但用户纠正后已撤回其初始化、采样、零偏和使能改动；未烧录。最终提交是上述OPS/HWT101航向版本。

## 修改文件

- firmware/Core/Src/main.c：更新测试说明/状态，提交版本中的BMI088初始化在测试模式下禁用。
- firmware/Core/Src/freertos.c：接收OPS航向、配置纠偏限制、单任务调用测试；保持BMI088读取关闭。
- firmware/Core/Src/ops_navigation.c及Core/Inc/ops_navigation.h：独立只收帧接口，与普通导航共用原实现。
- firmware/Lib/chassis/Src/chassis.c及Inc/chassis.h：外部航向反馈、过期停车、纠偏限幅接口及航向环选择。
- 本记录。电机参数、地址/方向表、引脚、CubeMX、F5配置及F103固件未改。

## 编译及边界

命令：./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe

最终OPS航向版本Keil rebuild成功：0 Error / 14个原有Warning；Code=52828、RO=1404、RW=1120、ZI=38712。本地日志.local/keil-20261202-200558-718.log。

git -c core.whitespace=cr-at-eol diff --cached --check通过。编译针对现有本地工作区，只暂存本次改动；用户已有独立修改保留。修改前备份.local/direct-heading-before-20261202/及.local/ops-heading-direct-before-20261202/，未提交备份/日志/二进制。

遵照用户要求，没有运行离线测试、仿真、烧录或硬件操作。航向纠偏方向、抖动及1号/4号轮少转均仍需用户实测，UNVERIFIED；不声称已修复这些实机问题。
