# 6020四位置KEY串联测试（2026-12-11）

当前默认已切换为[视觉XY联合测试](visual_xy_test.md)，此6020全流程开关为0；下文保留原模式及恢复方法。

`CPI_GM6020_POSITION_TEST=1`时，原PA0 KEY启动门控后执行一遍：

| step | 目标 | 到位后行为 |
|---:|---:|---|
| 0 | 初始位210° | 连续保持3秒 |
| 1 | 放置位1：0° | 连续保持3秒 |
| 2 | 放置位2：30° | 连续保持3秒 |
| 3 | 放置位3：60° | 连续保持3秒 |
| 4 | 从60°反向回初始位210° | 持续保持，不重复流程 |

初始若已在210°，仍先确认到位，再计3秒；若不在初始位，先去210°。到位确认沿用位置环的
误差≤1°（独立到位容差）、转速绝对值≤80RPM、连续200ms条件。控制死区仍为15 counts（约0.659°），到位后闭环继续运行。3秒从确认到位开始计时，不从提交目标开始计时。
停留期间偏离而重新进入RUNNING时，纠正后重新确认到位并重新计3秒；不累计不连续的停留时间。
每段首次到位/每轮纠偏仍受 `CPI_GM6020_KEY_GOAL_TIMEOUT_MS=10000U` 限制，稳定保持无总时限。

## 入口和所有权

代码在 `firmware/Core/Src/freertos.c` 的原StartTask06测试分支。KEY后最长等5秒，
反馈连续有效200ms后提交第一段；随后仅在当前目标成功到位并保持满3秒时，提交下一段一次。
内部复用 `gimbal_test_move_initial()` 和 `gimbal_test_move_place()`，最后一段调用
`gimbal_test_move_initial_reverse()`；没有新增任务或第二个6020电压写入者。
原StartTask04在该模式仍只接收OPS作诊断，底盘和其他机构测试不同时运行。

位置值仍在 `robot_control_config.h` 的四个具名位置宏；停留时间新增 `CPI_GM6020_KEY_DWELL_MS=3000U`。
流程起点/终点直接使用INITIAL位置，旧 `CPI_GM6020_KEY_ANGLE_DEG` 仅保留兼容别名，不再单独选择起点。
前三段使用原最短路径，编码器角度依次增加150°、30°、30°。最后一段指定负向返回：
60°→30°→0°→330°→210°，角度递减共210°，上述中间角度仅说明路径，不额外停留。
到目标附近沿用最短误差制动；第一次进入到位容差后解除返回方向约束，保持纠偏使用最短路径，
避免大幅扰动触发再绕一圈。实际机构路径 **UNVERIFIED**。

## 取消与停止

- `gimbal_test_stop()`或调试邮箱 `command=2`、最后递增request_id：立即取消自动流程，原控制任务下一拍消费停车。
- 人工新目标或任何新的邮箱请求优先，自动流程退出，不覆盖人工命令。
- 任意段/停留/最终保持中反馈过期、反馈会话换代或目标超时，流程中止；恢复通信不续跑，不自动提交下一段。
- 整条流程绑定KEY启动时的反馈会话，包含“已排队、尚未消费”的相邻两拍，避免中断后恢复继续执行排队目标。
- 3秒边界处提交下一目标前，原子检查邮箱所有权，避免覆盖STOP。
- 等待反馈超时或等待中已经见过有效反馈又丢失时，不再自动重试；重新执行整条自动流程需复位并按KEY。

## Watch状态

`g_gm6020_key_test_step`为0..4；`g_gm6020_key_test_request_id`是当前段的请求ID。

| g_gm6020_key_test_state | 含义 |
|---:|---|
| 0 | 关闭 |
| 1 | 等待有效反馈 |
| 2 | 当前段运动/纠偏 |
| 3 | KEY后等待反馈超时 |
| 4 | 人工接管、取消或请求拒绝 |
| 5 | 当前非最终点连续保持3秒 |
| 6 | 最后210°持续保持（可短暂纠偏，详看位置环state） |
| 7 | 反馈/目标故障，自动流程中止 |

`g_gm6020_test.state`仍是底层位置环状态，3表示REACHED且保持有效；OLED的STATE/KEY仍使用上述各自状态编码。

## 原OPS全流程与本地修改

原OPS导航和main中的 `ops_nav_test_route()` 保留。切回时设置：

```c
#define CPI_GM6020_POSITION_TEST 0
#define CPI_CHASSIS_STRAIGHT_TEST 0
```

当前6020测试开关仍为1。用户未提交的直行开关1及独立修改不覆盖。
用户本地PID已调整为位置P=4、位置D=0.3、外环上限100RPM、速度D=0.1；本轮保留这些数值，不纳入提交。
Git提交的原参数基线仍为0.3/0/20RPM/0，工作区构建含用户调参，二者不能混称同一参数版本。

## 验证与文件

修改main注释、freertos流程、配置停留参数、6020状态声明/变量、真实任务主机fixture和相关说明。
主机测试使用真实StartTask06与位置环源码、模拟CAN反馈和时钟，不是物理运动仿真。

```powershell
python tools/test_gm6020_safety.py --route-only
python tools/check_firmware.py
./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
./.local/gm6020-sequence-ops-build/tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
```

当前工作区（含用户调参）22个流程/开关场景通过：完整五目标及各段3秒、已在初始位、停留/最终保持受扰动、
行进/停留/最终反馈中断、排队间隙断线、初始停止、3秒边界停止、最终停止、目标/最终纠偏超时、人工接管、
等待超时、延迟反馈、等待中断线、tick/request_id回绕，以及四种启动开关组合。
暂存源码导出副本运行 `python .local/gm6020-sequence-staged-verify/tools/test_gm6020_safety.py`：
57项完整回归通过（保留Git参数基线），避免把用户调参当作基线参数断言失败。
工程74个源码引用无缺失；`git -c core.whitespace=cr-at-eol diff --cached --check`通过。
当前测试模式Keil：0错误/5警告，日志 `.local/keil-20261211-222134-394.log`；
隔离副本原OPS模式Keil：0错误/5警告，日志
`.local/gm6020-sequence-ops-build/.local/keil-20261211-222312-890.log`。
原ArmCC5.06u7与现有DFP3.0.0不变，构建包含保留的工作区调参。未烧录，实际路径、速度、停留精度和位置保持 **UNVERIFIED**。


## 210°附近超时修复（2026-12-11）

用户反馈第一次210°停止，OLED为STATE=6、KEY=7，确认残余角度误差约0.67°。
这表明首次目标超时，而非已进入最终保持。旧到位阈值与控制死区共用15 counts
（约0.659°），微小残差超过边界会一直无法开始3秒停留，10秒后解除目标。

本次将`6020_pid.c`中的到位容差独立为`GIMBAL_ARRIVAL_TOLERANCE_DEG=1.0f`。
控制死区15 counts、PID增益、转速阈值80RPM、连续200ms到位确认、10秒超时、
3秒连续停留、最终持续保持及原OPS全流程均保留。到位容差内但超出控制死区时仍有纠偏输出。
±1°是本轮测试容差，后续机构精度需求仍需实机验收；不代表实际误差保证。

修改文件：`firmware/Lib/6020_pid/Src/6020_pid.c`、`tools/tests/gm6020_host/route_test.inc`、
`tools/test_gm6020_safety.py`及本说明。用户工作区的既有PID调参不覆盖、不纳入本次提交。

验证命令及结果：

- `python tools/test_gm6020_safety.py --route-only`：28项通过（工作区现有PID参数）；新增±16/±22 counts残差下完整五目标及最终保持，±24 counts仍超时停车；包括0°跨圈与到位后持续纠偏输出。
- 修改前运行新增残差测试：`tolerance_pos16`未能进入保持，超时失败，复现原问题。
- `python .local/gm6020-arrival-verify/tools/test_gm6020_safety.py`：63项通过；副本为HEAD源码加本次变更，使用Git原PID基线，与工作区参数区分。
- `python tools/check_firmware.py`：74个源文件入口，无缺失。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings；日志`.local/keil-20261211-223452-846.log`。

主机反馈为确定性注入，无物理电机模型；未烧录，残余误差与实际机构保持效果仍为 **UNVERIFIED**。


## 最后一段反向返回（2026-12-11）

用户要求60°后反向回210°。新增`gimbal_test_move_initial_reverse(timeout_ms)`，
复用原邮箱、请求ID、反馈有效性及超时契约，以`command=3`表示负向行进。
`command=1`仍为最短路径目标，`command=2`仍为停止；结构长度不变。
KEY仅在step=4调用反向接口，其余位置不变。返回段首次到位后恢复最短路径纠偏并持续保持。
原OPS全流程、PID参数、±1°到位容差、3秒停留、停止/断线/超时中止均保留。

修改文件：`firmware/Core/Src/freertos.c`、`firmware/Lib/6020_pid/Inc/6020_pid.h`、
`firmware/Lib/6020_pid/Src/6020_pid.c`、`tools/tests/gm6020_host/route_test.inc`、
`tools/test_gm6020_safety.py`及本说明。

验证：

- `python tools/test_gm6020_safety.py --route-only`：31项通过，含反向路径各采样点的负速度请求、到位后500-count扰动的正向最短路径纠偏、返回途中STOP/反馈中断；其余流程与开关回归通过。
- `python .local/gm6020-reverse-verify/tools/test_gm6020_safety.py`：66项通过（HEAD加本次变更，Git PID参数基线）；工作区原有PID调参保留，不混入提交。
- 新增`reverse_return`检查在旧实现上失败，验证其能识别原最短路径返回行为。
- `python tools/check_firmware.py`：74个入口，无源文件缺失。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings，日志`.local/keil-20261211-224055-717.log`。

主机注入角度反馈验证控制方向，不代表实机运动轨迹测试。未烧录，实机 **UNVERIFIED**。
