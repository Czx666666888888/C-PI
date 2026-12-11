# 当前程序提交快照（2026-12-12）

按用户要求，将工作区现有程序与Keil配置补齐提交到功能分支；不重新调整控制参数。
Pi源码已在此前提交中，本轮没有新的Pi源码差异。
当前默认USART6连接Pi，USART1连接OPS；KEY运行视觉XY联合测试，6020保持210°，
6020四位置序列和OPS完整路线仍保留代码、关闭启动入口。OLED故障分类已包含在父提交4d43f3b。

本次补齐文件：
- `firmware/Core/Inc/ops_navigation.h`、`firmware/Core/Src/ops_navigation.c`：现有导航接口、地图和参数调整。
- `firmware/Lib/6020_pid/Src/6020_pid.c`：保存工作区现有PID参数，未再次调参；实机稳定性UNVERIFIED。
- `firmware/Core/Src/main.c`：现有启动目标、初始化调整及注释。
- `firmware/Core/Src/freertos.c`、`firmware/Core/Src/stm32f4xx_it.c`：现有普通OLED页OPS坐标显示及异常处理格式。
- `firmware/MDK-ARM/DJI C board.uvprojx`、`.uvoptx`、`DJI C board/DJI C board.sct`、
  `RTE/_DJI_C_board/RTE_Components.h`：保存本机现有工程、调试、链接和RTE配置。
  当前工程Pack为STM32F4xx_DFP 3.0.0，编译器为ARMCC 5.06u7；本轮没有替换工具链或驱动源码。
  Keil工程当前关闭自动调试前下载，不能把其F5行为当作VS Code下载调试配置。
- `docs/gyro_straight.md`及本说明。

验证命令与结果：
- `python tools/test_visual_xy.py`：27联合场景＋4启动组合通过。
- `python tools/test_pi_uart6.py`：11协议/后端场景＋4 USB隔离组合通过。
- `python tools/test_gm6020_safety.py --route-only`：27序列场景＋4启动组合通过；未运行旧参数的完整PID断言集。
- `python tools/test_vision_ops.py`：23项视觉X/OPS检查通过。
- `python tools/check_firmware.py`：77个源文件引用，无缺失；显示当前工程Pack为3.0.0。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings；
  日志`.local/keil-20261212-012619-759.log`。Code60900、RO1540、RW1368、ZI38864。
- `git -c core.whitespace=cr-at-eol diff --check -- firmware docs`：现有自动生成RTE头文件的CRCRLF产生15行空白警告；保留其原始内容。

没有提交HEX/AXF、日志、缓存或演示文稿；没有烧录或部署Pi。
主机注入测试不能证明当前PID参数和地图在实车上的效果，实机 **UNVERIFIED**。
