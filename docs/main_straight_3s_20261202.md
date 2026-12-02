# main中的直接底盘3秒直行测试

本轮按用户纠正，移除运动测试对ops_nav_gyro_straight_y等OPS函数的调用，直接使用chassis.c的chassis_forward。此前HWT101航向保持测试已被替换。

修改文件：

- firmware/Core/Src/main.c：main调用chassis_straight_test_init；chassis_straight_test_poll负责时序，直接调用chassis_forward。
- firmware/Core/Inc/main.h：声明测试周期入口及状态变量。
- firmware/Core/Src/freertos.c：StartTask04增加独占测试分支，等待g_chassis_ready后周期执行main.c中的测试函数；关闭外部位姿控制和陀螺纠偏，StartTask02仍执行原chassis_update。
- firmware/Core/Inc/robot_control_config.h：CPI_CHASSIS_STRAIGHT_TEST=1启用本测试；0恢复原任务分支。USART1/CRSF配置不变。
- 本记录。

## 行为和参数

main.c顶部BOOT_STRAIGHT_SPEED_MPS=0.2f(m/s)、BOOT_STRAIGHT_DURATION_MS=3000U(ms)。这是车体前进方向，不再是OPS世界+Y。原BOOT_HOLD_X/Y仅备用，本测试不使用。

按原PA0 KEY启动后，等待底盘初始化完成；以chassis_forward(0.2f)设置目标，3秒后用chassis_forward(0.0f)持续置零，每次复位只运行一轮。main不能在启动RTOS前阻塞3秒，因为CAN和轮速闭环由任务执行；因此main登记请求，现有唯一目标任务StartTask04调用main内周期函数，没有新增线程抢写。

本测试仅使用原车体速度/单轮速度闭环，关闭内部陀螺反馈，不调用OPS导航、定位或航向函数，也不等待OPS有效帧；原USART1接收路由仍保留。不能把本测试的轮速闭环称为XY位置或航向闭环，不保证实际无偏航、无侧滑。

调试器可看g_chassis_straight_test_state：0等待ready、1运行、2计时结束、3运行中失去ready而中止。结束/中止不自动重启。

未修改chassis.c、电机增益、地址、方向表、引脚或F5配置。1号/4号轮少转仍未实测排除，不能认为已修复。

## 仅编译结果

命令：./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe

Keil rebuild成功：0 Error / 14个原有Warning；Code=51532、RO=1404、RW=1112、ZI=38712。本地日志.local/keil-20261202-200109-903.log。

git -c core.whitespace=cr-at-eol diff --cached --check通过；仅提交本次4个源码/配置文件及本记录，保留工作区原有独立修改。原文件备份.local/chassis-direct-before-20261202/。

按用户要求未做离线测试、仿真、烧录或硬件运行，实机UNVERIFIED，由用户自行F5烧录并测试。
