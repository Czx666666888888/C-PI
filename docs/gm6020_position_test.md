# 6020位置环测试开关与接口（2026-12-11）

KEY入口现已升级为210°→0°→30°→60°→210°串联流程：前四点各连续保持3秒，最后持续保持。
当前入口与故障规则以[串联测试说明](gm6020_sequence_test.md)为准。

## 开关与启动

`firmware/Core/Inc/robot_control_config.h`：

```c
#define CPI_GM6020_POSITION_TEST 1
```

- `0`：恢复原底盘/OPS测试选择。要运行OPS全流程，另将 `CPI_CHASSIS_STRAIGHT_TEST=0`；原地图、旋转与停留逻辑不改。
- `1`（本次已启用）：原PA0 KEY门控后，最多等待5秒；有效反馈连续稳定200ms后，在StartTask06实际调用
  `gimbal_test_move_initial(10000U)`一次，然后按[串联测试说明](gm6020_sequence_test.md)执行后续位置。Chassis_Task只启动CAN接收后等待，
  不初始化或更新底盘电机；StartTask04只接收OPS作诊断，不处理导航目标；原TOWER_Task消费6020测试请求。
  不启用升降/机械臂动作，也不启动SG90 PWM。树莓派通信仍可运行，但不能触发底盘运动。

不要删掉原 `ops_nav_test_route()` 或关闭 `CPI_OPS_NAV_ENABLE`。
6020测试模式优先于直行测试，用户现有 `CPI_CHASSIS_STRAIGHT_TEST=1` 保留但不会同时运行。
位置、每段超时和3秒停留在同一配置文件的四个具名位置宏、`CPI_GM6020_KEY_GOAL_TIMEOUT_MS`、`CPI_GM6020_KEY_DWELL_MS` 修改。
KEY等待中若反馈中断、手动提交/停止或等待超时，本次启动测试取消；运动失联/停止后不自动重试。
每次复位只执行一遍序列，每段只提交一次，不在循环中重复调用move，更没有紧接着调用stop。
改开关需重新编译；当前工作区6020开关为1。未烧录，真实运动 **UNVERIFIED**。

观察 `g_gm6020_key_test_state`：0关闭、1等待反馈、2运动、3等待超时、4人工取消/拒绝、5停留、6最终保持、7目标故障；
`g_gm6020_key_test_request_id` 为当前段目标ID，`g_gm6020_key_test_step` 为0..4。

初始位210°与放置位0°/30°/60°的具名接口，以及保持抖动分析和调参步骤，见[位置与调参说明](gm6020_positions_tuning.md)。

## C函数接口

头文件：`6020_pid.h`。下面是手动接口示例；默认KEY测试已自动启动串联流程，无需再写这段。
如需手动换目标，先停止自动目标，再由任务上下文**调用一次**：

```c
uint32_t id = gimbal_test_move_to(30.0f, 10000U);
/* id==0：测试未启用/未启动、忙、反馈无效或参数非法；不自动重试。 */

/* 后续周期查看，不重复提交目标： */
if (id && g_gm6020_test.ack_id == id) {
    if (g_gm6020_test.state == GM6020_TEST_REACHED) {
        /* 已到位并持续保持；偏离时会回到RUNNING纠偏。 */
    }
}

uint32_t stop_id = gimbal_test_stop(); /* 非阻塞，覆盖排队或正在执行的目标 */
```

角度是**编码器绝对角度**，范围[-180°,360°]，按最短路径执行；不以KEY按下时位置为0，
也不改变机械安装零位。例：30°约683 counts，-30°约7509 counts。
当前位置P=0.3、两环D=0、外环目标转速限幅20RPM；电压协议值限制±25000，速度P=50和两环KI=0保留。
死区内持续运行零转速速度环制动，死区外使用连续软死区，详见[保持制动修正](gm6020_hold_braking.md)。
超时参数为500..30000ms，约束首次到位及每一轮偏离纠正，均含到位确认。位置误差≤15 counts（约0.66°）、转速绝对值≤80rpm，
持续200ms判定REACHED，并持续保持原目标角度。稳定保持没有总时限；偏离后回到RUNNING纠偏，
每轮纠偏重新计时。不会把偏离后的角度当新目标。需要释放保持时调用gimbal_test_stop()。

`gimbal_test_move_to()` 返回的是排队请求ID，不是运动成功。忙时返回0，不能在循环中反复提交。
函数与调试邮箱均由原StartTask06唯一消费；不要同时从其他任务调用旧gimbal_update或写6020电压。

## OLED实时角度

6020测试开关为1时，OLED使用专用页面，优先于Pi在线页面：

```text
GM6020 FB:OK
ANGLE: 90.00 deg
RAW:2048 RPM:    +0
STATE:3 KEY:2
```

ANGLE从CAN有效反馈实时换算，范围0.00..359.96°，四舍五入到0.01°；不显示目标角冒充当前位置。
原始编码器RAW和转速RPM用于对照，STATE/KEY编码见本文状态说明。其余行清空避免残留。
尚无反馈或反馈满100ms过期时显示 `FB:LOST`、`ANGLE:---.-- deg`，RAW/RPM改为横线，
不把旧角度显示为实时值。关闭6020测试开关后恢复原OLED流程。
OLED页面只显示反馈，不参与目标设定；当前KEY目标以位置配置为准。
OLED本轮验证：静态核对21字符行宽、整数角度换算和失效显示分支；
`./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0错误/5条既有警告，
日志 `.local/keil-20261211-214900-122.log`。未烧录，真实OLED显示 **UNVERIFIED**。

## Keil Watch/调试器使用

无需改main测试调用，可直接写邮箱：

1. 写 `g_gm6020_test_command.angle_deg = 30.0f`。
2. 写 `g_gm6020_test_command.timeout_ms = 10000`。
3. 写 `g_gm6020_test_command.command = 1`。
4. **最后**把 `request_id` 加1（与当前ack_id不同）提交一次。

停车：写 `command=2`，最后递增 `request_id`。
KEY之前的排队数据在测试任务初始化时作废，不会延迟启动运动。

观察 `g_gm6020_test`：

| 字段 | 含义 |
|---|---|
| state | 0 DISABLED、1 IDLE、2 RUNNING、3 REACHED（持续保持）、4 STOPPED、5 NO_FEEDBACK、6 TIMEOUT、7 BAD_REQUEST |
| ack_id | 已消费请求序号，需匹配本次返回ID |
| target_deg | 本轮已接受的绝对目标角度 |
| raw_angle / feedback_deg | 原始编码器0..8191 / 换算0..360°；负目标角可显示为大于180° |
| speed_rpm / voltage_cmd | 当前反馈转速 / 测试环输出（CAN发送层还会检查反馈并限幅） |
| feedback_valid / elapsed_ms | 反馈是否新鲜 / 本轮纠偏经过时间（稳定保持时为0） |

反馈满100ms过期、反馈换代或首次到位/单轮纠偏超过指定期限时，取消目标和保持并输出0；恢复反馈不续跑。
需要在恢复后明确重新提交。BAD_REQUEST包括畸形邮箱指令；0返回请求不会进入RUNNING。
软件零电压不等同于主动机械制动；CAN失效时零指令可能无法送达，沿用有界发送/丢弃计数。

## 修改与验证

修改 `robot_control_config.h`、main/freertos测试分支、`6020_pid.c/.h`，扩展 `tools/test_gm6020_safety.py`
及相应host测试替身。原OPS导航文件和地图参数没有改动，用户既有未提交修改继续保留。

已运行命令：

```powershell
python tools/test_gm6020_safety.py
python tools/test_vision_ops.py
python tools/check_firmware.py
./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
./.local/gm6020-key-disabled-build/tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
```

6020主机测试46组通过：基础安全/制动/历史塔吊17组、开关关闭1组、位置服务17组、真实KEY任务7组、启动分支4组；
覆盖KEY后等待反馈、单次自动提交、延迟反馈、5秒等待超时、预启动停止、失联不重试、忙拒绝、非法参数、到位持续保持、偏离纠正后重新到位、
保持后停止/失联释放、单轮纠偏超时、过期/反馈换代和tick回绕。
上一轮OPS/视觉23场景通过（本轮未重跑）；本轮工程74个源码引用无缺失。
当前开关1：0错误/5警告，日志 `.local/keil-20261211-213007-411.log`；
隔离OPS模式（两个测试开关均0）：0错误/5警告，日志
`.local/gm6020-key-disabled-build/.local/keil-20261211-213117-971.log`。两份构建均使用现有ArmCC5.06u7/DFP3.0.0，未替换工具链。
编译含工作区原有修改，实际烧录和6020位置运动 **UNVERIFIED**；本轮没有连接电机或执行运动。
