# 6020位置环测试开关与接口（2026-12-11）

## 开关与启动

`firmware/Core/Inc/robot_control_config.h`：

```c
#define CPI_GM6020_POSITION_TEST 0
```

- `0`（默认）：保留原KEY启动的OPS全流程 QRCODE→CATCH→PLACE→STACKING；原地图、旋转与停留逻辑不改。
- `1`：原PA0 KEY门控后，只启动6020位置测试服务，不自动转动。Chassis_Task只启动CAN接收后等待，
  不初始化或更新底盘电机；StartTask04只接收OPS作诊断，不处理导航目标；原TOWER_Task消费6020测试请求。
  不启用升降/机械臂动作，也不启动SG90 PWM。树莓派通信仍可运行，但不能触发底盘运动。

只需改这一个开关，不要删掉原 `ops_nav_test_route()` 或关闭 `CPI_OPS_NAV_ENABLE`。
测试模式要求OPS接线配置保持1，且不能同时打开 `CPI_CHASSIS_STRAIGHT_TEST`；冲突时编译报错。
改开关需重新编译；当前工作区保持0。未烧录，真实运动 **UNVERIFIED**。

## C函数接口

头文件：`6020_pid.h`。在KEY通过、调度器运行且收到有效6020反馈后，由任务上下文**调用一次**：

```c
uint32_t id = gimbal_test_move_to(30.0f, 10000U);
/* id==0：测试未启用/未启动、忙、反馈无效或参数非法；不自动重试。 */

/* 后续周期查看，不重复提交目标： */
if (id && g_gm6020_test.ack_id == id) {
    if (g_gm6020_test.state == GM6020_TEST_REACHED) {
        /* 到位，已结束本轮运动。 */
    }
}

uint32_t stop_id = gimbal_test_stop(); /* 非阻塞，覆盖排队或正在执行的目标 */
```

角度是**编码器绝对角度**，范围[-180°,180°]，按最短路径执行；不以KEY按下时位置为0，
也不改变机械安装零位。例：30°约683 counts，-30°约7509 counts。
沿用现有位置/速度环与PID参数，电压协议值限制±25000；本次没有降低原速度环目标上限或重新调参。
超时参数为500..30000ms，含到位确认。位置误差≤15 counts（约0.66°）、转速绝对值≤80rpm，
持续200ms判定REACHED，随后输出0，不长期位置保持。

`gimbal_test_move_to()` 返回的是排队请求ID，不是运动成功。忙时返回0，不能在循环中反复提交。
函数与调试邮箱均由原StartTask06唯一消费；不要同时从其他任务调用旧gimbal_update或写6020电压。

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
| state | 0 DISABLED、1 IDLE、2 RUNNING、3 REACHED、4 STOPPED、5 NO_FEEDBACK、6 TIMEOUT、7 BAD_REQUEST |
| ack_id | 已消费请求序号，需匹配本次返回ID |
| target_deg | 本轮已接受的绝对目标角度 |
| raw_angle / feedback_deg | 原始编码器0..8191 / 换算0..360°；负目标角可显示为大于180° |
| speed_rpm / voltage_cmd | 当前反馈转速 / 测试环输出（CAN发送层还会检查反馈并限幅） |
| feedback_valid / elapsed_ms | 反馈是否新鲜 / 本轮经过时间 |

反馈满100ms过期、反馈换代或10秒等指定期限到达时，取消本轮并输出0；恢复反馈不续跑。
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
./.local/gm6020-position-enabled-build/tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
```

6020主机测试27组通过：原有13组＋开关关闭1组、位置服务9组、实际测试任务2组、真实main启动分支2组；
覆盖启动不自转、忙拒绝、显式停车、非法参数、到位退出、过期/反馈换代、超时和tick回绕。
OPS/视觉23场景通过；工程74个源码引用无缺失。
默认开关0的Keil构建0错误/5警告，日志 `.local/keil-20261211-211312-473.log`。
开关1在隔离源码副本验证，0错误/5警告；日志
`.local/gm6020-position-enabled-build/.local/keil-20261211-211555-962.log`。两份构建均使用现有ArmCC5.06u7/DFP3.0.0，未替换工具链。
编译含工作区原有修改，实际烧录和6020位置运动 **UNVERIFIED**；本轮没有连接电机或执行运动。
