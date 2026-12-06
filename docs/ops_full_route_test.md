# OPS四任务串联测试（2026-12-06）

main已选择`ops_nav_test_route()`。仍经过原PA0 KEY、新鲜OPS连续有效200ms及底盘ready门控。
函数为启动调度器前的配置入口；不阻塞、不另起线程，全部运动由原StartTask04中的ops_nav_step执行。
测试每次复位只运行一次，失联/故障/超时/外部接管后终止且不自动恢复。未烧录，实机UNVERIFIED。

按现有任务坐标和相对转角展开为以下十段（位置单位米，转角单位度）：

| step | 所属任务 | 动作 | 到位后 |
|---|---|---|---|
| 0 | QRCODE | QRcode_X_M / QRcode_Y_M | 保持3秒 |
| 1 | CATCH | Catch_X_M_1 / Catch_Y_M_1 | 保持3秒 |
| 2 | CATCH | 相对旋转Catch_middle_rotate_Yaw | 进入下一段 |
| 3 | CATCH | Catch_X_M_2 / Catch_Y_M_2 | 保持3秒 |
| 4 | PLACE | 相对旋转Place_rotate_Yaw1 | 进入下一段 |
| 5 | PLACE | Place_X_M / Place_Y_M | 保持3秒 |
| 6 | PLACE | 相对旋转Place_rotate_Yaw2 | 进入下一段 |
| 7 | STACKING | Stacking_X_M_1 / Stacking_Y_M_1 | 保持3秒 |
| 8 | STACKING | 相对旋转Stacking_middle_rotate_Yaw | 进入下一段 |
| 9 | STACKING | Stacking_X_M_2 / Stacking_Y_M_2 | 保持3秒后持续最终保持 |

“每到位一个位置”包括各任务内部的平移位置点，共6次停留；纯旋转段不额外停3秒。
绝对坐标不随旋转重置；各相对旋转以该段实际起始航向为基准。位置段保持上一段目标航向。
最终保持锁定最后的目标位置/航向，不是重新锁定最后实际测量位置；被推离后按原保持逻辑纠正。

停留期间运行位置/航向保持，在容差内输出零；被推离后会纠偏，回到HOLDING后重新累计连续3秒。
停留和最终保持期间同样检查定位CRC、新鲜度、ready、控制心跳、故障及请求ID。
最终持续保持没有总时限，但每轮离位纠偏仍有原10秒超时，失败解除保持，不自动恢复。
外部新目标接管终止本流程，不覆盖外部指令。

四个原函数是相互覆盖的启动选择接口，因此总流程不能直接连续调用它们；本次复用相同坐标、
转角和原导航提交接口顺序执行，不改独立Catch/Place/Stacking任务的行为。
QRCODE在本测试中只代表前往其导航位置；没有新增二维码识别、夹爪或物料动作。
main默认动作已从单点hold切换为总测试，但实际烧录仍须用户确认。

调试变量：g_ops_route_step为上表0..9；g_ops_route_state为0空闲、1等待KEY就绪、2运行、
3位置停留、4最终保持、5失败。保留原单任务启动入口，新的启动选择可覆盖待启动总流程。

保留用户当前地图参数（位置目前全为0）和速度参数，不擅自设定实车地图。
当前工作区默认平移上限为0.5m/s、最低平移0.05m/s；这是用户已有设置，未混入本次提交。
零坐标不代表不执行该阶段：即便位置相同，也按阶段顺序确认到位并停留。

修改文件：ops_navigation.c/.h、main.c、test_ops_route.py、本文档及README入口说明。
验证命令与结果：

- `python -m unittest discover -s tests/firmware -p test_ops_route.py -v`：6项通过。
  实际C+独立非零地图夹具，验证十段顺序、全部六次3秒停留、最终保持超过12秒和扰动纠偏、
  停留被扰动后计时重置、运行/停留/最终保持中失联/故障/停止/接管不续跑、超时、KEY门控、CRC及心跳。
- 原Catch/Place/Stacking各5项和forward_x_right_y 8项回归，合计23项通过。
- Keil构建使用`./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条警告，Code56264/RO1404/RW1168/ZI38712。

测试/构建基于当前工作区及已有Keil设置；本次仅提交总流程相关片段，不覆盖或混入用户其他未提交修改。
