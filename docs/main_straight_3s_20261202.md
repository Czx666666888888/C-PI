# main中的3秒直行测试

修改文件：`firmware/Core/Src/main.c`；本记录同步提交。

main在启动FreeRTOS前调用一次`chassis_straight_test_init()`，登记`ops_nav_gyro_straight_y(BOOT_STRAIGHT_SPEED_MPS, BOOT_STRAIGHT_DURATION_MS)`。顶部实际参数为0.2m/s、3000ms，沿OPS世界+Y方向；原绝对位置保持调用已从本次启动路径替换。BOOT_HOLD_X/Y仅保留备用，不参与此次动作。

烧录后按原PA0 KEY启动，等待底盘ready及OPS连续有效200ms/两帧更新，StartTask04提交一次定时请求并统一调用chassis_set_target。复用现有轮速闭环与HWT101启动航向保持，不增加抢写底盘的线程，不做XY位置到点纠偏；3秒从实际请求开始运行时计，到时停车，不持续位置保持。失联/故障提前停止，不自动恢复。

未修改导航算法、电机增益、地址、方向表、引脚或F5配置。1号/4号轮少转问题尚未排除，此测试不代表已修复。实际距离受闭环、加减速和打滑影响，不保证为0.6m。

## 编译记录

命令：`./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`

结果：Keil rebuild成功，0 Error / 14个原有Warning；Code=54992、RO=1404、RW=1104、ZI=38712。本地日志`.local/keil-20261202-195807-339.log`。

差异检查：`git -c core.whitespace=cr-at-eol diff --cached --check`通过。编译针对现有本地工作区；只提交本次main测试修改，其他已有未提交修改保留。原main字节备份在`.local/main-straight-3s-before-20261202.c`。

按用户要求未做离线测试、仿真、烧录或硬件运行，实机状态UNVERIFIED，由用户自行F5烧录并测试。
