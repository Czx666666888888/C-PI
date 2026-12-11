# OPS四任务串联测试（2026-12-06）

2026-12-08：已移除独立90度测试开关与启动入口，main恢复只选择完整流程。四处原地转向（step 2/4/6/8）统一调用 `ops_nav_rotate_in_place()`（command=7），独立Catch/Place/Stacking中的四处转向也同步替换。转角继续使用各地图宏，旋转时全程保持该段起始OPS XY，位置点、停留、最终保持及失联/超时停车逻辑保留。未烧录，实机UNVERIFIED。

本轮验证：`python -m unittest discover -s tests/firmware -p test_ops_route.py -v` 7项通过，包含四个旋转段在大航向误差时立即纠正位置漂移；Catch/Place/Stacking各5项通过。原地旋转API测试使用目标提交后的角速上限验证限幅，避免将用户调参误判为控制失败。`./tools/build_firmware.ps1` 重建0错误、14警告，未烧录。测试和构建使用当前工作区；原有调参和其他未提交修改保留。

以下描述OPS完整路线模式；当前默认XY联合测试已关闭完整路线入口，切回OPS路线模式才会执行。

OPS路线模式由main选择`ops_nav_test_route()`。仍经过原PA0 KEY、新鲜OPS连续有效200ms及底盘ready门控。
函数为启动调度器前的配置入口；不阻塞、不另起线程，全部运动由原StartTask04中的ops_nav_step执行。
测试每次复位只运行一次，失联/故障/超时/外部接管后终止且不自动恢复。未烧录，实机UNVERIFIED。

按现有任务坐标和相对转角展开为以下十段（点位参数填写毫米，转角单位度；内部导航使用米）：

| step | 所属任务 | 动作 | 到位后 |
|---|---|---|---|
| 0 | QRCODE | QRcode_X_MM / QRcode_Y_MM | 保持3秒 |
| 1 | CATCH | Catch_X_MM_1 / Catch_Y_MM_1 | 保持3秒 |
| 2 | CATCH | 相对旋转Catch_middle_rotate_Yaw | 进入下一段 |
| 3 | CATCH | Catch_X_MM_2 / Catch_Y_MM_2 | 保持3秒 |
| 4 | PLACE | 相对旋转Place_rotate_Yaw1 | 进入下一段 |
| 5 | PLACE | Place_X_MM / Place_Y_MM | 保持3秒 |
| 6 | PLACE | 相对旋转Place_rotate_Yaw2 | 进入下一段 |
| 7 | STACKING | Stacking_X_MM_1 / Stacking_Y_MM_1 | 保持3秒 |
| 8 | STACKING | 相对旋转Stacking_middle_rotate_Yaw | 进入下一段 |
| 9 | STACKING | Stacking_X_MM_2 / Stacking_Y_MM_2 | 保持3秒后持续最终保持 |

“每到位一个位置”包括各任务内部的平移位置点，共6次停留；纯旋转段不额外停3秒。
绝对坐标不随旋转重置；各相对旋转以该段实际起始航向为基准。位置段保持上一段目标航向。
最终保持锁定最后的目标位置/航向，不是重新锁定最后实际测量位置；被推离后按原保持逻辑纠正。

停留期间运行位置/航向保持，在容差内输出零；被推离后会纠偏，回到HOLDING后重新累计连续3秒。
停留和最终保持期间同样检查定位CRC、新鲜度、ready、控制心跳、故障及请求ID。
最终持续保持没有总时限，但每轮离位纠偏仍有原10秒超时，失败解除保持，不自动恢复。
外部新目标接管终止本流程，不覆盖外部指令。

四个原函数是相互覆盖的启动选择接口，因此总流程不能直接连续调用它们；本次复用相同坐标、
转角和导航提交接口顺序执行；独立Catch/Place/Stacking的原地转向也使用同一个全程位置纠偏接口。
QRCODE在本测试中只代表前往其导航位置；没有新增二维码识别、夹爪或物料动作。
main默认动作已从单点hold切换为总测试，但实际烧录仍须用户确认。

调试变量：g_ops_route_step为上表0..9；g_ops_route_state为0空闲、1等待KEY就绪、2运行、
3位置停留、4最终保持、5失败。保留原单任务启动入口，新的启动选择可覆盖待启动总流程。

当前地图参数以源码顶部的`_MM`点位为准，已经不是早期的全零占位。
早期验证使用的速度参数仅代表当时配置；当前速度以源码为准。
零坐标不代表不执行该阶段：即便位置相同，也按阶段顺序确认到位并停留。

修改文件：ops_navigation.c/.h、main.c、test_ops_route.py、本文档及README入口说明。
验证命令与结果：

- `python -m unittest discover -s tests/firmware -p test_ops_route.py -v`：6项通过。
  实际C+独立非零地图夹具，验证十段顺序、全部六次3秒停留、最终保持超过12秒和扰动纠偏、
  停留被扰动后计时重置、运行/停留/最终保持中失联/故障/停止/接管不续跑、超时、KEY门控、CRC及心跳。
- 原Catch/Place/Stacking各5项和forward_x_right_y 8项回归，合计23项通过。
- Keil构建使用`./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条警告，Code56264/RO1404/RW1168/ZI38712。

测试/构建基于当前工作区及已有Keil设置；本次仅提交总流程相关片段，不覆盖或混入用户其他未提交修改。


## 点位改为毫米填写（2026-12-12）

后续在`firmware/Core/Src/ops_navigation.c`顶部地图区直接填写毫米数，参数名为`_MM`或`_MM_1/2`：

```c
#define QRcode_X_MM -1050.0f
#define QRcode_Y_MM 50.0f
```

现有6个位置点（X，Y，mm）：二维码(-1050,50)、抓取1(-2000,50)、抓取2(-2000,1050)、
放置(-200,1050)、码垛1(-200,1900)、码垛2(-1050,1900)。
它们仍是OPS绝对工作坐标，不是相对步长，也不是旧场地图坐标；本轮没有重置、标定或转换坐标原点。
完整路线和独立二维码/Catch/Place/Stacking任务都在提交目标时用`NAV_MM_TO_M()`除以1000，
实际目标位置保持原值。默认KEY保持点及debug_y10cm目标参数也已改成mm填写。

`main.c`的预留`BOOT_HOLD_X_MM/Y_MM`同步改名并注明当前未使用；调整当前地图点请改`ops_navigation.c`。
内部`g_ops_pose/g_ops_goal`、`ops_nav_move_to/hold_at/hold/forward`等已有API仍使用米；
例如直接调用`ops_nav_forward(0.10f)`仍是100mm。速度保持m/s，角度保持度，OPS线上协议保持米/弧度。
OLED普通坐标页继续显示mm。修改点位后须重新编译、烧录才会生效。

修改文件：`ops_navigation.c`、`main.c`、本说明、README、`tools/test_ops_point_units.py`，
以及`tests/firmware/test_ops_{navigation,route,catch,place,stacking}.py`。
旧单元测试夹具同步改为毫米地图输入，补齐缺失的Pi视觉桩接口，超时断言改为读取实际目标超时；
未更改固件的超时、速度、PID、到位容差、流程开关及失联停车逻辑。

验证：

- `python tools/test_ops_point_units.py`：当前6个路线位置目标、独立任务、KEY默认点及100mm调试目标的米制结果通过。
- `python -m unittest discover -s tests/firmware -p test_ops_route.py -v`：7项通过。
- 同命令分别使用`test_ops_catch.py`、`test_ops_place.py`、`test_ops_stacking.py`：各5项通过。
  初次运行暴露旧夹具缺少Pi桩、沿用旧10秒超时，已修复测试夹具并重跑通过。
- `python tools/test_visual_xy.py`：27联合场景＋4启动组合通过。
- `python tools/test_vision_ops.py`：23项通过。
- `python tools/test_pi_uart6.py`：11协议/后端场景＋4隔离组合通过。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings；日志`.local/keil-20261212-013456-458.log`。

未烧录，实机 **UNVERIFIED**。主机检查确认的是单位换算及软件流程，不代表实车点位标定。
