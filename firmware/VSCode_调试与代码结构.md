# C板代码入口与VS Code F5

打开 D:\26C-PI 或 firmware\OPS9定位调试.code-workspace。
运行和调试中选择“C板：F5 编译、烧录并调试”，按F5。
流程：Keil构建 → ST-Link自动烧录 → 加载符号 → 停在main。
再次F5继续运行；F9断点，F10单步跳过，F11单步进入，Shift+F5结束调试。
不需要手动打开HEX或使用CubeProgrammer命令。调试器自动用HEX下载、AXF提供符号。
另一个“仅连接当前固件”入口不重新烧录，必须与板上程序版本相同。
当前固件按KEY后会自动提交位置保持目标；单纯查看数据先保持电机动力断开。

## 文件结构（相对于 D:\26C-PI）

| 文件 | 职责 |
|---|---|
| firmware/Core/Src/main.c | 外设初始化、PA0 KEY启动门控、启动RTOS |
| firmware/Core/Src/freertos.c | StartTask04解析定位并下发目标；StartTask02底盘速度控制 |
| firmware/Core/Src/ops_navigation.c | 串口帧解析、XY/yaw闭环、到位与持续保持、超时与故障停车 |
| firmware/Core/Inc/ops_navigation.h | 目标/位姿/状态结构、运动接口 |
| firmware/Core/Inc/robot_control_config.h | OPS模式和KEY测试开关 |
| firmware/Core/Src/usart.c | USART1接收OPS，接收中断与错误恢复 |
| firmware/Lib/chassis/Src/chassis.c | 麦轮正逆解、车体速度环、单轮PI、电机方向映射 |
| firmware/Lib/chassis_can/Src/chassis_can.c | 电机CAN反馈解析 |
| firmware/Lib/X_V2 | 电机驱动协议（以项目实际文件为准） |
| firmware/MDK-ARM/DJI C board.uvprojx | Keil工程入口 |
| tools/build_firmware.ps1 | VSCode调用的Keil构建入口 |
| .vscode/launch.json、tasks.json | 打开仓库根目录时的F5入口 |
| firmware/.vscode/launch.json、tasks.json | 打开C板目录/工作区时的F5入口 |
| OPS9/firmware/ops9_sdi_20261125/main.c | C8T6采集、定位与发送主循环 |
| OPS9/firmware/ops9_sdi_20261125/platform.c | 编码器计数、定时器、IMU/对外串口 |
| OPS9/firmware/ops9_sdi_20261125/ops_core.c | 官方SDK角度输入、计数转距离、坐标积分、14字节打包 |
| OPS9/firmware/ops9_sdi_20261125/ops_config.h | 轮径、PPR、安装方向和轮位偏置 |
| PI/ | 树莓派视觉、通信与任务规划，与当前C板F5工程分开 |

控制链：编码器+HWT101 → C8T6解算 → USART2发送 → C板USART1 → ops_nav_step
→ chassis_set_target → chassis_update（速度环+轮速PI）→ CAN电机。

## 观察变量

暂停时普通Watch：g_ops_pose、g_ops_nav、g_ops_goal、g_ops_debug_key_state、g_chassis_motors。
运行中用STM32Cube实时监视，约4次/秒；四轮最终目标可看'chassis.c'::g_last_cmd_wheel_rpm。
定位单位是米，yaw_rad是弧度、yaw_deg是度。state=2纠偏，state=11保持，command=2并最后递增request_id可停止。
暂停期间不要移动机器人；暂停会使定位通信超时，恢复运行不会自动续跑原目标。

## 本次修改范围

2026-11-29：只修改VSCode入口和F5冲突配置，不修改运动算法，不构建、不跑离线测试、不连接或烧录硬件。
未验证本次VSCode实机F5会话；轨迹偏斜与误差问题仍待诊断。

2026-11-30 F5器件匹配修正：ST官方stm32f4xx_dfp 1.2.0中Dname=STM32F407IG，Dvariant=STM32F407IGH6；STM32F407IGHx仅为PPN属性，不能直接用于当前扩展的deviceName匹配。根目录/C板launch及生成脚本已改为完整variant名称。仅修改配置，未构建、未跑离线测试、未烧录；实际F5会话仍UNVERIFIED。

2026-12-01 代码跳转修复：日志确认全局C_Cpp.intelliSenseEngine被禁用，STM32 clangd因无活动CMake项目无法启动。仓库根目录和firmware目录新增工程内settings.json覆盖启用C/C++，c_cpp_properties.json采用现有Keil工程的includePath/宏并指定ARM解析目标。GNU编译器仅供编辑器解析，F5仍用ARMCC/Keil，未迁移编译器。未构建或硬件测试。打开工作区后执行Developer: Reload Window，等待索引完成，用F12转到定义、Shift+F12查引用；无需烧录。C8T6请使用其独立OPS9工作区，不使用C板宏。
