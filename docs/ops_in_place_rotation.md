# OPS 原地旋转接口

状态：实机 **UNVERIFIED**，未烧录。当前已打开独立KEY旋转测试；已有全流程测试与其中的旋转调用保留。

## 当前启动选择

`robot_control_config.h` 中 `CPI_OPS_ROTATE_90_TEST=1`，`main` 选择 `ops_nav_test_rotate_90()`。该接口仅登记启动选择，不直接提交运动请求。沿用原PA0 KEY门控，任务启动后最多等待5秒：底盘ready且OPS连续有效200ms、有两帧更新，再由StartTask04调用 `ops_nav_rotate_90()` 一次。锁定的是接收请求时的起始XY和航向，不是绝对(0,0)。到位后停车，故障/失联/等待超时不会自动重试；下次自动测试需复位并重新按KEY。

需保持 `CPI_OPS_NAV_ENABLE=1`、`CPI_OPS_KEY_Y10CM_TEST=1`、`CPI_CHASSIS_STRAIGHT_TEST=0`。只将 `CPI_OPS_ROTATE_90_TEST` 改为0并重新构建，即恢复 `ops_nav_test_route()` 完整流程，无需删除或恢复路线代码。

观察变量沿用现有 `g_ops_debug_key_state`（1等待、2已提交、3等待超时、4取消/拒绝），`g_ops_debug_y10cm_request_id` 记录本次旋转请求ID，实际完成/故障查看 `g_ops_nav.ack_id/state`。变量中的y10cm是历史命名。

```c
uint32_t id = ops_nav_rotate_90();                 // 逆时针90度
// 或单独提交：ops_nav_rotate_in_place(-90.0f);     // 顺时针90度
```

包含 `ops_navigation.h`，在调度器启动后的任务上下文、有效 OPS 位姿且导航空闲时调用一次。不要循环重提，不从中断调用。返回0表示参数非法、无有效位姿、导航忙或有未处理请求；不排队重试。

返回非零仅代表提交成功。等待 `g_ops_nav.ack_id == id` 后检查状态：`OPS_NAV_REACHED` 为完成，`OPS_NAV_RUNNING` 为执行中，失联、故障、超时等终止状态须按失败处理。已有路线可能占用导航，测试前应选定单一动作入口。

新接口使用邮箱 command=7，仍由 StartTask04 的 `ops_nav_step` 唯一处理并送入 `chassis_set_target`。接收请求时一次性锁定 OPS 起始XY及航向，目标航向为起始航向加相对角度（允许[-180,180]度，逆时针为正）。全程同时纠正位置和角度，不经过普通导航的大航向误差平移门限。

默认角速上限0.4rad/s，位置纠偏速度上限0.10m/s。位置误差超过5mm时使用比例纠偏，最小纠偏速度0.02m/s；容差内不进行平移纠偏。到位条件为位置误差不超过5mm、航向误差不超过2度，持续至少200ms且两帧更新。完成后停车，不持续保持。10秒未完成停止；OPS超过150ms未更新、接收错误、位姿跳变或底盘不ready会停止，恢复数据不会自动续跑。底盘任务保留40ms导航更新许可检查。

位置保持对象是OPS报告的定位参考点。若该参考点与所需底盘几何旋转中心存在偏置，需测量偏置后再设计补偿；本次没有增加未经测量的偏置。真实轨迹、轮胎打滑和最终精度仍需实机验证。

## 修改与验证（2026-12-07）

- 修改 `firmware/Core/Src/ops_navigation.c`、`firmware/Core/Inc/ops_navigation.h`，新增本说明与 `tests/firmware/test_ops_rotation.py`。未改底盘电机参数和外设配置。
- `python -m unittest discover -s tests/firmware -p test_ops_rotation.py -v`：6项通过，编译运行真实导航C代码，使用合成位姿与理想运动模型。覆盖正反90度、跨±180度目标、不同航向的位置漂移纠偏、限速/死区、请求仲裁、CRC错帧、失联/故障/不ready/超时/显式停车及不自动恢复。
- `python -m unittest discover -s tests/firmware -p test_ops_navigation.py -v`：修改前后均24项、同一批14项失败，涉及旧坐标与参数预期；没有按旧测试恢复坐标映射。
- `./tools/build_firmware.ps1`：沙箱内首次无法启动编译器；在沙箱外使用既有ARMCC 5.06u7重建通过，0 Errors / 14 Warnings。验证对象为当前工作区，包含用户原有未提交修改；未烧录。

仓库原有未提交修改保持在工作区，本次提交仅包含新增接口、测试和说明。

## 独立KEY入口验证（2026-12-07）

- `python -m unittest discover -s tests/firmware -p test_ops_rotation.py -v`：9项通过，新增KEY等待/单次提交、不恢复、等待超时/手动取消及完整流程选择切换测试。
- `python -m unittest discover -s tests/firmware -p test_ops_route.py -v`：6项通过，包含完整流程顺序、停留、最终保持及故障停车。
- 本次修改：`main.c`、`robot_control_config.h`、`ops_navigation.c/.h`、旋转测试、本说明与README。`./tools/build_firmware.ps1` 使用既有ARMCC 5.06u7重建通过：0 Errors / 14 Warnings，验证当前工作区（含用户原有未提交修改）；未烧录。
