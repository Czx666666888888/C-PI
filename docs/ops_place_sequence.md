# Place顺序导航（2026-12-06）

ops_nav_Place与Catch一样是调度器启动前的KEY动作选择入口，仅登记选择、不阻塞、不立即驱动电机。
在main原ops_nav_hold调用位置换成`ops_nav_Place();`，保持CPI_OPS_NAV_ENABLE=1、
CPI_OPS_KEY_Y10CM_TEST=1、CPI_CHASSIS_STRAIGHT_TEST=0。本次未替换main默认动作。

执行流程：

1. ops_nav_move_relative(0,0,Place_rotate_Yaw1)，确认旋转到位。
2. 到绝对世界坐标Place_X_M、Place_Y_M，保持第一段目标航向，确认位置和航向到位。
3. ops_nav_move_relative(0,0,Place_rotate_Yaw2)，确认旋转到位后停车结束。

参数保留用户定义：Yaw1=90度、目标X=0m/Y=0m、Yaw2=90度。正转角为逆时针。
两次角度都是相对各段实际起始航向，不是绝对航向90度；到位容差可累积，最后朝向约比初始多180度。
中间目标始终使用OPS固定世界坐标，不随车头旋转。中间使用ops_nav_move_to而非ops_nav_hold：
hold是启动配置，hold_at会持续占用导航；一次到位模式才能交接最后一次旋转。

沿用原StartTask04导航入口，无新增任务。各段核对request_id和REACHED才推进；
超时、失联、故障、显式停止或外部新目标接管后中止后续步骤，恢复数据不续跑。
完成后不自动重跑。Place/Catch待启动选择互斥，后选覆盖前选；原hold/定时配置可取消待启动序列。

g_ops_place_state：0空闲、1等KEY就绪、2第一次旋转、3移动到点、4第二次旋转、5完成、6失败。

修改：ops_navigation.c/.h、test_ops_place.py和本文档；保留用户已有未提交修改。
验证命令：

- `python -m unittest discover -s tests/firmware -p test_ops_place.py -v`：5项通过，
  独立非零目标夹具验证90度→到点→再90度、完成停车和不重跑、CRC、超时/失联/停止/接管及KEY门控。
- `python -m unittest discover -s tests/firmware -p test_ops_catch.py -v`：5项通过。
- `python -m unittest discover -s tests/firmware -p test_ops_forward_x_right_y.py -v`：8项通过。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条警告，
  Code55720/RO1404/RW1144/ZI38712。构建基于当前工作区和已有Keil设置。

测试初次最终朝向断言按绝对180度判断过严，已改为各段实际相对目标及既有2度容差，未改控制参数。
未烧录、未启动电机，实机方向、精度和任务执行为UNVERIFIED。
