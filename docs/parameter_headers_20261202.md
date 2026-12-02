# 实际参数集中与0.2m/s默认导航速度（2026-12-02）

本次已将可调宏和变量实际集中到文件前部，函数中的调参字面量改为引用这些定义，不再仅提供注释清单。下方旧记录是上一轮仅加注释的历史结果。

- `firmware/Core/Src/main.c`顶部：BOOT_HOLD_X_M/BOOT_HOLD_Y_M为KEY绝对目标；本地当前X=0、Y=1m。启动消抖/等待也集中在顶部。
- `firmware/Core/Src/ops_navigation.c`顶部：NAV_DEFAULT_SPEED_MPS已按用户新要求从1.0改为0.2m/s，move_to/hold_at及KEY保持走此默认值；最大允许速度NAV_MAX_SPEED_MPS仍2m/s，默认角速仍1rad/s。定时直行另用传入速度，直接调试邮箱也有独立速度字段。
- 导航比例、到位容差、稳定时间/帧数、失联、控制超时和跳变边界提为具名宏；调试邮箱初值、保持默认目标也在参数区。
- `freertos.c`的遥控/机构参数、任务周期/优先级/栈、初始化增益提到顶部；CAN恢复/导航/塔吊周期分别命名。
- `chassis.c`的几何/电流/轮速限制宏位于顶部；实际可调变量（增益、限速、四轮地址和方向表）集中在include和所需类型定义之后，运行位姿和积分状态留在实现区。
- 6020 PID、升降、SG90、ADC、Pi通信与串口波特率的实际可调值移至各自顶部；OPS的轮径/PPR/坐标标定继续集中于ops_config.h，扫描/通信/看门狗参数在对应.c顶部。
- 参数已有公共配置入口的接口头文件不复制第二套参数，避免两个值互相覆盖；协议、固定单位换算、引脚、第三方库与F5 HEX下载/AXF符号配置未改。

除默认绝对导航速度明确改为0.2m/s外，保留现有各项值；本地原有MIN_TRANSLATION_MPS=0.10f、启动代码及OLED修改均保留在工作区，没有混入本次提交。修改前备份：`.local/parameter-blocks-before-20261202/`。

## 验证命令与结果

- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：C板rebuild成功，0错误、14个原有警告；Code=54992，RO=1404，RW=1104，ZI=38712。本地日志`.local/keil-20261202-194510-139.log`。
- OPS固件目录：`D:\anaconda\python.exe -X utf8 build.py debug product`，debug与product均构建成功。
- `git -c core.whitespace=cr-at-eol diff --cached --check`：通过；仅暂存本次参数整理及默认速度改动，不提交原有独立修改、日志或二进制。
- 按用户要求未运行离线测试、仿真、烧录或硬件操作。编译针对现有本地工作区，实机运动与USB通信均仍UNVERIFIED。

## 修改文件

与下方历史记录的38个应用/接口文件相同，本说明同步更新。

---

# C板与OPS手写固件参数说明（2026-12-02）

本次仅在下列38个应用/接口文件最前面增加中文参数注释，原代码、参数值、定位算法、外设和F5配置不变。列明单位、修改入口、初始化覆盖关系，区分运行状态、协议固定值与可调参数。无独立参数的头文件指向实现或配置入口。

覆盖主程序、任务、OPS导航、Pi通信、项目串口接收、底盘/升降/舵机/6020/ADC/CRSF手写模块及项目USB适配。第三方HAL/CMSIS/FreeRTOS/USB库、厂家X_V2/WIT SDK、OLED字库与原传感器驱动不改；纯CubeMX生成的外设和系统文件、构建工具及测试源码不属于此次手写固件注释范围。

## 常用入口

- `firmware/Core/Src/main.c`：KEY后的目标/直行模式选择，数值看当前调用实参。
- `firmware/Core/Inc/robot_control_config.h`：OPS/历史遥控分支、KEY测试、Pi图像及定位滤波宏。
- `firmware/Core/Src/ops_navigation.c`：导航比例、限速、到位、超时、目标邮箱及世界/车体坐标。
- `firmware/Lib/chassis/Src/chassis.c`：动力轮几何、轮速/电流限制、方向和各级控制环。
- `firmware/Core/Src/pi_link.c`：通信新鲜度、共识窗口、按键和任务ACK时序。
- `OPS9/firmware/ops9_sdi_20261125/ops_config.h`：测量轮直径/PPR/安装方向/轮子偏置及发送周期。

SG90顶部说明按实际公式列出500..2500us，指出其原正文旧注释1000..2000us与实现不同；未改变公式或角度行程。其他既有注释与当前配置可能有历史差异，以定义、调用实参和生效分支为准。

## 仅编译与差异检查

按用户要求，不执行离线测试、仿真、烧录或硬件操作。

- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：C板rebuild通过，0 Error / 14 Warning（既有缺少文件末尾换行及未引用符号警告）。本地日志`.local/keil-20261202-135032-174.log`。
- 在OPS固件目录执行`D:\anaconda\python.exe -X utf8 build.py debug product`：两版构建均成功，未执行tests目标。
- 首次OPS编译因新增故障位说明意外包含块注释结束符而失败，已修正并完成上述两版重新构建；首次输出还触发GBK终端编码异常，重编译使用Python UTF-8输出。
- `git -c core.whitespace=cr-at-eol diff --cached --check`：通过；提交差异仅新增顶部注释和本记录。
- 编译针对现有本地工作区，保留用户原有未提交修改，提交时只暂存本次注释；不将既有修改或编译产物混入提交。

修改前原字节保存在`.local/parameter-headers-before-20261202/`，未提交备份/日志/二进制。实机运行仍UNVERIFIED，由用户自行验证。

## 修改文件

- `firmware/Core/Src/main.c`
- `firmware/Core/Inc/main.h`
- `firmware/Core/Inc/robot_control_config.h`
- `firmware/Core/Src/ops_navigation.c`
- `firmware/Core/Inc/ops_navigation.h`
- `firmware/Core/Src/freertos.c`
- `firmware/Core/Src/pi_link.c`
- `firmware/Core/Inc/pi_link.h`
- `firmware/Core/Src/usart.c`
- `firmware/Core/Inc/usart.h`
- `firmware/Lib/chassis/Src/chassis.c`
- `firmware/Lib/chassis/Inc/chassis.h`
- `firmware/Lib/Lift/Src/Lift.c`
- `firmware/Lib/Lift/Inc/Lift.h`
- `firmware/Lib/SG90/Src/SG90.c`
- `firmware/Lib/SG90/Inc/SG90.h`
- `firmware/Lib/6020_pid/Src/6020_pid.c`
- `firmware/Lib/6020_pid/Inc/6020_pid.h`
- `firmware/Lib/6020/Src/bsp_can.c`
- `firmware/Lib/6020/Inc/bsp_can.h`
- `firmware/Lib/chassis_can/Src/chassis_can.c`
- `firmware/Lib/chassis_can/Inc/chassis_can.h`
- `firmware/Lib/bsp_adc/Src/bsp_adc.c`
- `firmware/Lib/bsp_adc/Inc/bsp_adc.h`
- `firmware/Lib/crsf/Src/crsf.c`
- `firmware/Lib/crsf/Inc/crsf.h`
- `firmware/USB_DEVICE/App/usb_cpi.c`
- `firmware/USB_DEVICE/App/usb_cpi.h`
- `firmware/USB_DEVICE/Target/usbd_conf.c`
- `firmware/USB_DEVICE/Target/usbd_conf.h`
- `firmware/USB_DEVICE/App/usbd_desc.c`
- `firmware/USB_DEVICE/App/usbd_desc.h`
- `OPS9/firmware/ops9_sdi_20261125/ops_config.h`
- `OPS9/firmware/ops9_sdi_20261125/main.c`
- `OPS9/firmware/ops9_sdi_20261125/ops_core.c`
- `OPS9/firmware/ops9_sdi_20261125/ops_core.h`
- `OPS9/firmware/ops9_sdi_20261125/platform.c`
- `OPS9/firmware/ops9_sdi_20261125/platform.h`
