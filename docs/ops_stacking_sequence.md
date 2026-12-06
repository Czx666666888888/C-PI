# Stacking三段顺序导航（2026-12-06）

ops_nav_stacking与Catch相同，是启动调度器前的一次性KEY动作配置；非阻塞，不直接发电机指令。
由既有StartTask04内的ops_nav_step轮询推进：

1. 到绝对世界坐标Stacking_X_M_1/Stacking_Y_M_1，保持开始时航向，确认REACHED。
2. ops_nav_move_relative(0,0,Stacking_middle_rotate_Yaw)，确认REACHED；默认-90度为顺时针相对旋转。
3. 到绝对世界坐标Stacking_X_M_2/Stacking_Y_M_2，保持旋转段目标航向，确认REACHED后停车完成。

世界坐标不会因旋转而重置。两个位置段用一次到位接口，不用启动配置hold或持续占用导航的hold_at。
各段核对请求ID/到位状态后才能交接；超时、失联、故障、显式停止、外部目标接管或提交失败
均中止后续段，恢复通信不续跑，完成不自动重跑。

在main原ops_nav_hold调用位置选择`ops_nav_stacking();`，保留KEY门控和
CPI_OPS_NAV_ENABLE=1、CPI_OPS_KEY_Y10CM_TEST=1、CPI_CHASSIS_STRAIGHT_TEST=0。
本次未替换main默认动作。参数位于ops_navigation.c顶部，保留用户给定的两个(0,0)目标和-90度。
Catch、Place、Stacking待启动选择互斥，后选覆盖前选；不允许抢占另一个运行中的序列。
hold/定时动作的启动配置可以取消待启动的Stacking。

g_ops_stacking_state：0空闲、1等KEY就绪、2第一点、3旋转、4第二点、5完成、6失败。

修改：ops_navigation.c/.h、新增test_ops_stacking.py和本文档。未改底盘参数、引脚或用户其他未提交修改。

验证命令与结果：

- `python -m unittest discover -s tests/firmware -p test_ops_stacking.py -v`：5项通过。
  实际C代码，独立测试夹具第一点(0.03,0)、相对-90度、第二点(0.03,-0.03)；
  验证严格顺序、只提交三次、完成停车、CRC、超时/失联/停止/接管不推进、KEY门控及心跳。
- `python -m unittest discover -s tests/firmware -p test_ops_catch.py -v`：5项通过。
- `python -m unittest discover -s tests/firmware -p test_ops_place.py -v`：5项通过。
- `python -m unittest discover -s tests/firmware -p test_ops_forward_x_right_y.py -v`：8项通过。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条警告，
  Code55936/RO1404/RW1152/ZI38712；基于当前工作区及已有Keil设置。

未烧录、未启动电机，实机任务执行与位置精度为UNVERIFIED。
