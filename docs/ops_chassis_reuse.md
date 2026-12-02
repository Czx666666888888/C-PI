# OPS复用原遥控底盘入口（2026-12-02）

当前调用关系：

- 遥控模式：freertos.c/StartTask04的CRSF分支 → chassis_set_target(vx,vy,wz)。
- OPS模式：同一任务的OPS分支 → ops_nav_step生成速度 → chassis_set_target(vx,vy,wz)。
- 底盘任务StartTask02 → chassis_update → 麦轮解算/既有速度环及轮速PI → X_V2 CAN命令。

两种上层模式互斥，不需要再把OPS改成直接调用CAN或另起电机线程。
set_target参数是车体系前进vx、左移vy(m/s)、逆时针wz(rad/s)；OPS世界+Y是初始前方、+X初始左方。
OPS通过yaw把世界速度转为车体速度后再调用同一接口。
当前external_pose_control=true由OPS提供航向修正，旧底盘航向保持和自转中心保持分支绕开；
沿用当前模式下的底层速度处理。复用set_target不等于同时启用两套角度保持，避免重复纠偏。

本轮仅为ops_navigation.c/.h、chassis.c/.h主要接口补中文函数注释；不改set_target、偏航修正、
速度环参数、方向符号、引脚或任务仲裁。保留用户已有未提交代码/参数/注释，不混入此次提交。
修改前备份：.local/ops-chassis-comments-before-20261202/。
提交采用独立comment-only patch，检查暂存diff；未构建、未跑测试、未烧录或运动。
注释修改不代表此前斜行/抖动问题已修复或通过实机验证。
