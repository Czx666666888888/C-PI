> 当前默认开启 SG90 单独测试。按一次 KEY 后输出 +80° 指令（2388 μs）并保持，无角度反馈。恢复下文测试前，在 `firmware/Core/Inc/robot_control_config.h` 设置 `CPI_SG90_POSITION_TEST=0`。比赛开关优先。

> 2026-12-12更新：当前Pi实际使用UART6，USB仅为回退方案，见[当前接线](pi_uart6_20261212.md)。

# KEY视觉XY联合测试（2026-12-11）

> 2026-12-13 关闭两个单轴开关后，KEY 测试为 6020 保持 210° 后底盘同时纠偏 XY。见[当前配置和保护条件](xy_key_limits.md)。下文的 ID6 流程仅适用于旧配置。实机 UNVERIFIED。

2026-12-13 的 [KEY 联合测试限制、超时及反向试验清单](xy_key_limits.md) 列出了各阶段的实际条件。此前 ID6 曾顶到回收端，未确认安全余量和实际方向前请勿带载运行。下列命令仅用于未运行 systemd 视觉服务的环境。

```sh
cd /home/pi/cpi-vision
python3 main.py --mode combined --serial-device /dev/serial0
```

KEY 后只启动一次持续视觉 XY 对齐，不执行 6020 的四位置全流程、
OPS的QRCODE→CATCH→PLACE→STACKING全流程或四向定时底盘测试。
旧逻辑保留，可通过开关恢复。Pi源码与USB CDC协议保持原样。

## 当前开关和控制分工

`firmware/Core/Inc/robot_control_config.h`：

```c
#define CPI_COMPETITION_ENABLE 0
#define CPI_ID5_POSITION_TEST 0
#define CPI_ID6_POSITION_TEST 0
#define CPI_VISUAL_XY_TEST 1
#define CPI_GM6020_POSITION_TEST 0
#define CPI_CHASSIS_STRAIGHT_TEST 0
#define CPI_VISUAL_Y_ALIGN_ENABLE 1
#define CPI_OPS_NAV_ENABLE 1
```

OPS导航闭环仍供X对齐使用；关闭的是原OPS全流程，不是OPS定位或闭环。
比赛模式优先于 ID6 单轴模式，ID6 单轴模式优先于 XY。
SG90启动动作同样跳过。

- StartTask04：唯一底盘目标输出者；使用视觉dx执行原X前后对齐，OPS保持起始横向直线和航向。
- StartTask06：唯一ID6/6020输出者；6020固定保持绝对210°，ID6根据dy伸缩相机。
- MAIN_Task：仍只处理Pi协议与任务确认；本模式取消默认自动QR请求，联合测试明确请求物块任务2。
  `CPI_VISUAL_XY_TASK=3`可改为圆环任务；不要在运行期间双击KEY切换任务，否则中止本次对齐。

## KEY后的动作

1. KEY后6020在自身反馈有效时立即保持210°，不再等待Pi/OPS；底盘和ID6仍等待Pi心跳、物块TASK_ACK及有效时间共识目标、底盘ready和OPS连续有效200ms/至少两帧更新。
   最长等待10秒；未满足时不会发底盘X或ID6的Y运动目标。
2. Task06 接管 210° 保持，等待连续 200 ms 到位及 ID6 有效位置和转速反馈。此阶段底盘和 ID6 停止。
3. Task04 只提交一次 X 视觉导航。等待 dx、横向和航向达标，OPS 连续稳定 200 ms 且至少更新两帧，进入 HOLDING 后才允许 Y 动作。
   ID6 使能后静止观察 200 ms，转速绝对值不超过 2 RPM、相对使能前漂移不超过 2°，用最新位置锁定 ZERO。
   例如初始反馈 −242.3° 可直接取零。Y 每步根据最新 dy 计算相对实测位置的增量，单轴固定 +720° 测试保持独立。
4. 两轴共同稳定 200 ms 后显示 `XY:3 HOLD E:0`。底盘和 ID6 静止，6020 保持 210°，视觉控制仍然有效。
   偏差重新超出死区会自动纠偏，X 优先。复用原请求、ZERO 和累计行程。目标只绑定到任务代次和颜色，无法区分两个同色物块。
   HOLD 期间也可能重新运动。接触机构前先终止并确认驱动安全。故障锁停或显式结束后不自动重启。

X继续沿用原参数：dx死区abs(dx)<10px、比例0.0014m/s/px、合速度上限0.07m/s，
航向上限0.3rad/s，OPS横向和航向到位条件不改。
KEY 联合 Y 使用 0xFD 梯形轨迹。dy 死区 abs(dy)<10px，轨迹限速按每像素 0.2 RPM 计算，上限 20 RPM。[独立 Y](visual_y_alignment.md) 保持速度模式。
KEY 联合测试反向试验使用 `CPI_KEY_XY_ID6_SIGN=-1`。dy ≥ 10 下发 dir=1，dy ≤ −10 下发 dir=0。物理方向待验证。KEY 色块测试以夹爪中心 (290,260) 为零点，右、上为正。OLED、底盘 X 和 ID6 的 Y 都使用这个偏差。
Pi 的 LOCALIZATION 原始偏差仍相对 (320,240)。C 板读取滤波后副本时只对 KEY 色块执行一次 dx 加 30、dy 加 20。物块位于 (290,260) 时，报文 (-30,-20) 对应控制 (0,0)。TARGET 已是夹爪偏差，不再换算。圆环和比赛任务保留原坐标。
实机方向、零点和行程仍为 **UNVERIFIED**。夹爪中心标定不能替代机械限位，顶限位原因未排除前保持停机。

Y 调整中 X 偏离时先停止 ID6，收到停止后的新转速反馈且绝对值 ≤2 RPM 才允许底盘重新对齐 X。
X 再次稳定后继续调整 Y，沿用同一目标和已锁定的 ZERO。
6020偏离±1°到位范围时暂停两轴，恢复210°并稳定200ms后继续。
2026-12-13 起，KEY 联合纠偏通过启动检查后不设固定完成时限。X、Y 共同到位后持续监测，`g_visual_xy.aligned=1` 表示当前已稳定。
启动检查仍限 10 秒，比赛运行接口、独立 X/Y 测试和各反馈超时保持原设置。

OLED 联合页 STEP 为正在执行的电机角度增量，FB 为实测 RPM。FB:-- 表示尚无反馈或已过期。
单步按 0.30°/px 四舍五入，最多 18°。例如 dy=−117 时发 +18°，到位后重新观察。此比例尚未标定。
位置误差 ≤1°、实测转速绝对值 ≤2 RPM，且两路反馈保持稳定 60 ms 后，等待到位后采集的新目标才计算下一步。目标消失、进入死区、反向或 X 失稳会中止当前步。单步 1.5 秒未确认到位锁停 E113，避免叠加指令。
实机报告 ID6 延迟起动后冲到端点。保持动力隔离，禁止靠重复撞限位排查。现场原因未确定，以下保护仅通过主机模拟。
- 已取消 E114 起步判定。单步等待期间即使 REL 暂时不变也可能延迟起动，1.5 秒未确认到位仍锁停 E113。E115 表示反向超过 1° 或越过该步目标超过 2°。
- 每步结束或中止后，下一步前检查新画面。前 3 个新序号中需连续 2 个满足 |dy| 比上步发出时减少至少 2 px，否则锁停 E116。进入死区可直接停车，稳定到位后清除此基准。
- 以上均为试验阈值。锁停发停止命令，不能代替独立断能、物理限位或实际行程标定。

ID6的临时电机角度行程为首个参考位置±720°（±2圈），向外运动在±705°提前停止，累计转角上限1440°。
没有齿轮/丝杆换算，不能把这些数当成毫米。此为试验值，实际机构行程、方向和停车余量 **UNVERIFIED**。
首次参考点只在本次上电建立一次，后续显式Y重试不能向外重置行程参考。

## 停止与OLED

调试器写`g_visual_xy_stop=1`一次即可结束本次联合测试。
KEY 联合测试通过准备阶段后，视觉失效立即停止底盘和 ID6，健康的 6020 继续保持 210°。
OLED 显示 WAIT、已等待时间、GOOD 恢复进度及最后的坐标。VISION TIMEOUT 代表定位帧超过 400 ms，
TARGET LOST 代表未获得有效滤波目标，COLOR CHANGED 代表首个色块颜色变化。
同一任务、同一代次、同色目标连续获得 3 次有效滤波输出后，重新检查 X 稳定条件，再允许 Y 伸缩。
协议没有物体唯一编号，无法区分两个同色块。原 ID6 零位和累计行程不重置。
恢复中再次失效只清零连续计数。持续收到空物块列表时保持停车等待，无找回时限。
仅有心跳、连续 2 秒未收到通过协议校验的定位报文则锁停 E8。空列表属于有效报文，不能用旧坐标驱动。
报文中断阈值和恢复次数分别由 robot_control_config.h 的 CPI_VISUAL_XY_STREAM_GAP_MS 和 CPI_VISUAL_XY_RECOVERY_FRAMES 控制。
任务换代、Pi 通信中断（COMM LOST）、OPS 失效、电机反馈故障、CAN 错误或 Y 行程耗尽
仍停止两轴且不自动续跑。比赛运行接口和独立轴测试不启用本次等待。实车 UNVERIFIED。
两原控制任务还有50ms互相服务检查，任一任务长期不更新不允许另一轴继续。
视觉或ID6故障后可继续保持健康的6020；6020反馈失效时其目标退役、输出归零。

OLED 显示真实 6020 角度，第四行为 `XY:<state> <阶段> E:<reason>`。
X 表示底盘对齐，Y 包含取零和伸缩调整，STOP Y 表示等待 ID6 停稳，HOLD 表示保持中，DONE 用于到位即完成的运行接口。
第五至八行显示 dx/dy、ID6 指令转速、ZERO 和 REL。REL 为当前位置减本次软件零点。取零前显示等待状态和耗时。
Watch中`g_visual_xy.dx/dy`显示当前共识偏差，`x_request/y_request`显示本次请求ID。

| XY state | 含义 |
|---:|---|
| 0 | 未启用 |
| 1 | 等待Pi、ACK、目标和OPS |
| 2 | 等待6020稳定及ID6反馈 |
| 3 | 两轴对齐中 |
| 4 | 运行接口完成。KEY 测试到位仍处于 3 HOLD |
| 5 | 显式停止/请求被外部替换 |
| 6 | 启动等待超时或比赛运行接口超时 |
| 7 | 故障停止 |

reason=0为正常完成或显式停止；1等待超时、2请求识别后掉线、3识别请求被拒、4识别ACK失败、
5底盘已有任务、6Y请求被拒、7底盘/OPS无效、8视觉失效或换代、9比赛运行接口联合超时、
10Y请求被替换、11机构任务服务过期、12X请求被拒、13X请求被替换。
100+Y状态代表Y侧故障（108 为 ID6 反馈丢失，110 为行程耗尽，112 为取零时未静止），200+OPS状态代表X侧故障。

## 恢复旧测试

| 需要的模式 | XY_TEST | GM6020_POSITION_TEST | CHASSIS_STRAIGHT_TEST |
|---|---:|---:|---:|
| 当前XY联合对齐 | 1 | 0 | 0 |
| 6020四位置全流程 | 0 | 1 | 0 |
| 原OPS全流程 | 0 | 0 | 0 |

原OPS模式仍需`CPI_OPS_NAV_ENABLE=1`，原KEY全流程开关保留。
关闭 ID5 测试后可设置 `CPI_ID6_POSITION_TEST=1`，详见[单轴说明](id6_position_test.md)。

## 旧版并行对齐验证记录

主要修改：新增`visual_y_align.h/.c`、`visual_xy_test.h/.c`，配置、main启动分支、freertos任务与OLED、
ops_navigation的视觉连续目标及STOP接口、6020目标交接/停止接口、ID6独立CAN接收钩子、
Keil两项源文件入口和专用主机测试。原有未授权参数、引脚、工具链、其他工作区修改保留。

- `python tools/test_visual_xy.py`：21个联合场景＋4种真实main启动开关组合通过。
  含两轴同跑/共同完成、X先到位后再偏离、Y先到位后再偏离、6020偏离暂停与恢复、行程、
  ID6/6020/OPS/USB/视觉失联、任务/颜色变化、STOP、超时、CRC错误/旧序号/过期年龄、
  双任务服务检查、初始等待超时及tick回绕；使用真实Pi解析/TASK_ACK、OPS CRC、两个控制器、X_V2编码及CAN接收。
- `python tools/test_visual_y.py`：38项独立Y/任务交接检查通过。
- `python tools/test_gm6020_safety.py --route-only`：当前工作区31项旧6020流程/开关检查通过。
- `python tools/test_vision_ops.py`：23项原视觉X/OPS回归通过。
- 隔离的待提交基线源码`.local/visual-xy-verify`：XY 25项、Y 38项、6020完整66项、X/OPS 23项通过。
  工作区保留用户原PID/OPS改动；隔离副本用Git参数基线，二者不混称同一参数版本。
- `python tools/check_firmware.py`：76个源文件入口，无缺失。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：当前XY配置0 errors、5项原有warnings；
  日志`.local/keil-20261211-233804-135.log`，Code59804、RO1540、RW1340、ZI38788。
- `./.local/visual-xy-ops-build/tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：
  隔离副本关闭XY测试并恢复原OPS全流程配置，0 errors、5项原有warnings；
  日志`.local/visual-xy-ops-build/.local/keil-20261211-233848-826.log`。
  首轮关闭模式多出一条新函数的不可达警告，已改为状态机OFF守卫并重新构建通过。

早期Keil构建暴露新头文件HAL包含顺序错误，已改用HAL公共头文件并完成上述重编译。
主机反馈是确定性注入，不是物理视觉/机构仿真。**未烧录、未部署Pi，实机UNVERIFIED。**


## 用户可调行程（2026-12-11）

在`firmware/Core/Inc/robot_control_config.h`只需修改：

```c
#define CPI_VISUAL_Y_TRAVEL_TURNS 2.0f
```

这是相对参考点的±圈数，默认±2圈，即±720°；角度上限自动乘360，累计转角预算自动取其两倍。
`CPI_VISUAL_Y_STOP_MARGIN_DEG=15.0f`仍单独可调，当前向外调整到约±705°即停止。
修改后需要重新编译、烧录才会生效。原 20 RPM 限速保持，行程单位为电机角度，实机 **UNVERIFIED**。


## OPS等待与启动保持修正（2026-12-11）

用户反馈XY=1、E=0且6020未保持，进一步说明OPS似乎尚未就绪。
该状态表示WAIT_LINK，尚无故障码；不能据此判断C板退出或重启。
旧逻辑把6020保持也放在Pi/OPS预检之后，已将它前移到KEY后的原StartTask06：
自身反馈有效即显式提交210°一次并持续闭环，不依赖Pi/OPS，不启动底盘或ID6。
首次到位及每轮纠偏仍有10秒超时；反馈间断或会话换代后退役目标，恢复不自动重启。
Y对齐获得控制权时沿用原任务交接；旧6020全流程和OPS全流程继续关闭。

等待或初始等待超时后，OLED新增：

- `PI / ACK / T`：Pi心跳、物块/圆环任务确认、当前有效共识目标。
- `OPS / BASE`：OPS定位有效、底盘ready。
- `F / AGE`：OPS已解析帧数和最后位置数据年龄（ms）。F=0说明还没有有效解析帧，
  不代表已经证明是线缆故障；需进一步核对OPS发送、USART1接线、波特率和CRC。
- `WAIT`：等待耗时。GM FB和ANGLE仍显示6020真实反馈。

OPS“就绪”指有效连续反馈，不要求底盘先到达某个坐标。等待上限仍由
`CPI_VISUAL_XY_ARM_TIMEOUT_MS=10000U`控制；超时后需复位重新测试，不自动续跑。
`g_visual_xy.wait_flags`提供同样信息，bit0..6依次为PI、ACK、目标、底盘、OPS、GM、机构任务；
`hold_fault=2`表示启动保持反馈故障，`=3`表示到位/纠偏超时。活动联合流程分别报告E107/E109。

修改文件：freertos、visual_y_align.h/.c、visual_xy_test.h/.c、两份主机fixture、
Y/XY测试执行器及本说明。没有修改OPS的接收、坐标、CRC判定或电机参数。

验证：

- `python tools/test_visual_y.py`：44项通过，新增无Pi/OPS时210°保持、初始等待GM反馈、反馈间断不续跑、到位超时。
- `python tools/test_visual_xy.py`：22联合场景＋4启动组合通过；新增OPS未就绪时底盘/ID6不动而6020仍纠偏，保留失联和超时停车。
- `python tools/test_gm6020_safety.py --route-only`：31项原6020模式回归通过。
- `python tools/check_firmware.py`：76个入口，无缺失。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings；日志`.local/keil-20261211-235719-674.log`。

主机输入为模拟反馈；本轮没有确认实机OPS接收状态，也没有烧录，实机 **UNVERIFIED**。


## OPS错误计数显示（2026-12-12）

按用户要求，XY模式的OLED第一行固定显示`FE:<frame_errors> GM:OK/LOST`，
第三行固定显示`RX:<rx_errors>`。计数直接来自`g_ops_nav.frame_errors/rx_errors`，
使用完整32位十进制，不取模、不清零；等待、运行、完成及中止后均可直接查看。
第二行仍显示真实6020角度；该模式原第三行RAW/RPM由RX计数替换，原6020序列模式的页面保持。

`XY=6 E=1`表示KEY后等待启动条件超过10秒，不是进入运动后的故障。
OPS随后恢复并不会自动重启旧测试；应先让Pi、OPS与底盘就绪，再复位按KEY。
此时PI/ACK/T/OPS/BASE显示超时前最后一次检查的状态；F/AGE仍为当前OPS接收诊断。
本轮仅补显示，不放宽启动门槛、CRC、超时、失联停车，也不自动重试。

修改：`firmware/Core/Src/freertos.c`及本说明。
验证命令：`./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`，0 errors、5项原有warnings；日志`.local/keil-20261212-001635-941.log`。
未烧录，实机显示及本次缺失的就绪条件仍UNVERIFIED。


当前PI0问题已根据用户UART6接线修正固件后端；尚未实机验证，详见当前接线说明。


## Pi故障分类OLED（2026-12-12）

XY联合测试保留前四行OPS错误计数、6020真实角度及XY/E。
遇到Pi任务握手故障后，第5—8行优先显示故障快照，覆盖Y STOPPED页：

| 第5行 | 含义 |
| --- | --- |
| `PI REJECTED` | 收到匹配当前请求的失败TASK_ACK，Pi明确返回失败。 |
| `ACK TIMEOUT` | Pi心跳仍有效，但任务请求超过既有1500ms期限未获有效匹配ACK。含队列发送等待超时，不证明Pi收到了指令。 |
| `COMM LOST` | 请求后或运动时Pi心跳失效，或通信后端报告断开。只表示C板检测到通信失效，不直接判定线缆原因。 |

第6行`ACK S:<状态码> STATE:<Pi任务状态>`：S=1表示未知任务，S=2表示该任务被禁用，
S=255表示尚无有效ACK；通信中断时S也可能是此前成功ACK的0。
第7行`REQ:<序号> TASK:<任务码>`对应故障时请求，默认TASK=2（物块）。
第8行`FAULT LATCHED RESET`表示原因已锁存，复位后重新测试。
E4仍为握手失败总类；请求后心跳失效保留E2，运动中断保留E8。
未收到过心跳的初始等待仍显示PI/ACK/T等待页，不伪称收到Pi失败回复。

快照在首次观察到上述故障时记录，通信恢复或后来ACK成功不会覆盖，也不自动续跑。
视觉目标失效、变色等仍使用原E码，不伪报为通信中断。原停车、CRC、序号、超时条件保留。

修改文件：`visual_xy_test.h/.c`、`freertos.c`、`tools/test_visual_xy.py`、
`tools/tests/visual_xy_host/harness.c`及本说明。

验证：
- `python tools/test_visual_xy.py`：27场景＋4启动组合通过；新增两种负ACK、ACK超时、后端断开、心跳失效，
  验证真实协议解析、显示文本、恢复后的快照不变及不自动续跑；运动中断与目标丢失分类也有断言。
- 隔离导出的本次暂存源码运行 `python .local/oled-pi-fault/staged/tools/test_visual_xy.py`：同样27场景＋4启动组合通过，不包含原有未提交参数改动。
- `python tools/test_visual_y.py`：44场景通过。
- `python tools/test_pi_uart6.py`：11后端/协议场景＋4 USB隔离配置通过。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings，
  日志`.local/keil-20261212-011428-250.log`。

未烧录；OLED实际显示及实机运动 **UNVERIFIED**。
