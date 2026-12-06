# Catch三段顺序导航

2026-12-06，实机UNVERIFIED，未烧录或启动电机。

原连续调用有两个问题：ops_nav_hold只登记KEY启动配置、不立即执行；move_relative提交后立即返回，
导航忙时后续请求还可能被拒绝。因此不能用三行调用表示等待三段运动完成。

本次实现非阻塞一次性启动状态机，仍由StartTask04中的ops_nav_step执行，不增加线程或阻塞等待。
各段使用非保持目标，必须等本段request_id被确认且导航状态为REACHED才提交下一段：

1. 绝对Catch_X_M_1、Catch_Y_M_1，保持提交时航向。
2. ops_nav_move_relative(0,0,Catch_middle_rotate_Yaw)，相对旋转角单位度，正值逆时针。
3. 绝对Catch_X_M_2、Catch_Y_M_2，保持旋转段锁定的目标航向；到位停车结束。

第一段和第三段目标是OPS固定世界坐标（米），旋转后不会重置世界坐标。
每段沿用到位容差、稳定确认和超时。失联、故障、超时或提交失败中止后续步骤，恢复不续跑。
显式外部新目标接管会终止Catch编排，不覆盖外部目标。完成后重复调用不能自动重跑，复位后才能再启动。

在main启动选择区，使用以下一行替代原ops_nav_hold(BOOT_HOLD_X_M,BOOT_HOLD_Y_M)：

```c
ops_nav_Catch();
```

必须在启动调度器之前调用，保持CPI_OPS_NAV_ENABLE=1、CPI_OPS_KEY_Y10CM_TEST=1及
CPI_CHASSIS_STRAIGHT_TEST=0。它只登记选择，仍由原PA0 KEY及新鲜OPS/ready门控启动。
本次没有替用户更换main默认动作。不要从运行中的任务或中断反复调用。
坐标/旋转参数位于ops_navigation.c顶部，保留用户现值（当前均0）；需要用户填入实际地图目标。
未改电机参数、引脚或原有0.05m/s最低速度。

g_ops_catch_state：0=空闲，1=等KEY就绪，2=第一点，3=旋转，4=第二点，5=完成，6=失败。
ops_nav_Catch_1/2变为内部提交函数，返回请求ID，不再调用启动配置接口。

验证：

- `python -m unittest discover -s tests/firmware -p test_ops_catch.py -v`：5项通过。
  实际C代码，独立夹具用第一点(0.03,0)、相对90度、第二点(0.03,-0.03)；
  验证三段只提交一次、完成停车、CRC、心跳、故障/超时/停止/接管不推进及KEY超时。
  初次构建发现原连续调用实现重复定义，替换后通过；初次时间夹具未满足有效200ms，修正夹具后通过，未放宽门控。
- `python -m unittest discover -s tests/firmware -p test_ops_forward_x_right_y.py -v`：8项原坐标导航回归通过。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条警告，Code55504/RO1404/RW1136/ZI38712。

构建/测试使用当前工作区（含用户已有未提交源码及本机Keil设置），提交仅包含本次状态机及其参数、声明、测试和本文档。
