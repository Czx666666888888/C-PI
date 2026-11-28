# OPS9 → C板位置与航向闭环（2026-11-28）


## 当前已烧录：用户按KEY后前往目标并持续保持

用户明确选择自己按KEY启动，当前`robot_control_config.h`中`CPI_OPS_KEY_Y10CM_TEST=1`。
操作：保持车体静止、先给电机及两板上电并留出运动空间，再按C板KEY。

- 复位后仍停在main原有PA0 KEY门控，不会通过远程写触发值自动开始。
- 按KEY后启动任务，最多等待5秒；`g_chassis_ready=1`且OPS有效/新鲜持续200ms、
  至少新增两帧后，通过现有`ops_nav_debug_y10cm()`提交目标。
- 目标是OPS绝对坐标X=0m、Y=0.10m，保持提交时航向，最大0.05m/s。首次到位与每轮纠偏超时各10秒；静止保持无总时限。
  C板复位不清除OPS原点；如果已在目标处，再测也不会额外前进10cm。
- 一次复位只自动提交一个保持目标。到位后仍监测并修正偏差；故障/等待超时后不自动重试，再次按KEY不会重新启动。
  想重测需复位C板，再按KEY。不要在运动时复位/归零OPS。
- KEY等待期间若有明确的手动触发或新邮箱请求，会取消待执行的自动测试，避免两个目标竞争。
- 等待条件检查底盘初始化与OPS新鲜度；电机供电需要用户事先接通。

监视：`g_ops_debug_key_state`：0未启动、1等待、2已提交、3等待超时、4取消/拒绝；
提交ID在`g_ops_debug_y10cm_request_id`，运动结果看`g_ops_nav.state`（2前往目标/纠偏、11保持中；3仅用于一次到位即结束的普通目标）。
关闭此测试将宏设为0后重构建烧录，保留原Live Watch手动触发接口。
**本轮已实机烧录校验，尚未替用户按KEY或验证实际10cm运动效果，仍UNVERIFIED。**

### 持续保持的边界

软件以位置误差5mm、航向误差2度为阈值；连续200ms并有新反馈才进入`OPS_NAV_HOLDING=11`。
保持中目标与航向不随车体变化，轻推偏离后恢复`RUNNING=2`并修正，回到阈值内后再次保持。
这些是软件阈值，不代表实物达到5mm/2度精度。每轮纠偏10秒仍不能回位会停止，避免长期顶住障碍。
UART错误、位置超过150ms未更新、明显位姿跳变、底盘未就绪、显式停止均解除保持；
线路恢复不会自动回位，需明确重新提交目标或复位后按KEY。

邮箱新增C板本地字段`hold_position`，0为一次到位结束，1为持续保持，结构尺寸从44变为48字节；
OPS9对外14字节串口协议及C8T6固件没有改变。`ops_nav_move_to`和`ops_nav_forward`仍为一次运动接口。
保持期间API按忙处理，不隐式替换目标；要切换目标先明确停止，再提交。

## 绝对目标函数与手动触发（接口保留）

绝对目标接口`ops_nav_move_to(x_m,y_m,yaw_deg)`保持一次到位结束的语义；持续保持使用`ops_nav_hold_at`，当前调试函数调用后者：

```c
uint32_t request_id = ops_nav_debug_y10cm();
/* 内部调用 ops_nav_hold_at(0.0f, 0.10f, g_ops_pose.yaw_deg) */
```

目标使用OPS当前软件原点：X=0米、Y=0.10米，并保持提交时的航向。
不会重置OPS原点；例如当前位置Y=-0.02米，目标仍为0.10米。
函数非阻塞，提交成功返回非零请求ID，失去有效位置/忙/请求未消费时返回0。
返回非零只表示请求已提交，必须看`g_ops_nav.ack_id/state`确认接受和到位。
只能从任务上下文调用一次，不能放在循环里反复调用或在中断中调用。

VS Code调试使用新变量，无需在GDB里强制执行带RTOS临界区的函数：

1. 当前已烧录KEY自动提交一次目标并持续保持的测试版。若要只用手动触发，先设置`CPI_OPS_KEY_Y10CM_TEST=0`并重新构建烧录；HEX与AXF必须对应。
2. 上电按KEY，等待`g_chassis_ready=1`、`g_ops_pose.valid=1`且帧数持续增长。
3. CPU保持运行，在实时监视将`g_ops_debug_y10cm_trigger`写为1。
   StartTask04先更新定位，再调用`ops_nav_debug_poll()`消费触发，下一周期执行目标。
4. 触发自动回0；`g_ops_debug_y10cm_request_id`非零为提交ID，0为拒绝。
   拒绝后不会自动重试，须排除原因后明确再次写1。不要暂停CPU后写触发并假设恢复时位置仍新鲜。
5. 查看`g_ops_nav.target_x_m=0`、`target_y_m=0.10`及目标航向；`state=2`前往/修正，
   当前调试目标到位后进入`state=11`，速度归0但保持目标，轻推后重新修正。通过原邮箱`command=2`、最后递增`request_id`明确停止并解除保持。

此绝对接口最大平移速度0.05m/s、角速度0.3rad/s；首次到位和每轮纠偏各有10秒超时，已稳定的保持无总时限。
沿用现有位置/航向闭环、5mm/2度到位阈值及至少200ms新鲜反馈稳定判定；阈值不代表实物精度。
上电trigger=0，不自动运动；无效定位/忙时拒绝，断线/串口错误/跳变仍取消目标，恢复不续跑。
新增接口不更改两板引脚、坐标换算、定位算法、电机参数或CubeMX配置。

## 当前连接与坐标

用户已接线，并报告观察到：前进时Y增大，右移时X减小，逆时针yaw增大。
后续明确安装为：PCB X轴编码器横向测左右，Y轴编码器纵向测前后。
坐标方向来自用户实测报告；两板静态收发已实测持续更新，动态坐标与运动闭环仍UNVERIFIED。

两端统一为：起始车头方向+Y，初始左侧+X，yaw逆时针为正。
原默认 `X编码器→-Y、Y编码器→+X` 已取消，默认测量方向改为0°、90°。
计数仍为1024 PPR、STEP上升沿x1，DIR符号保持现有+1；首次下载后先推车复核正负，
不得通过交换STEP/DIR或更改电机方向来掩盖坐标错误。

这套XY与物理CCW yaw的关系不同于数学标准XY：平面旋转使用 `R(-yaw)`。
C板底盘速度接口仍为 `vx=前、vy=左、wz=逆时针`，不修改已运行的轮组参数。
世界速度转到底盘速度：

```text
vx_forward = sin(yaw)*vx_world + cos(yaw)*vy_world
vy_left    = cos(yaw)*vx_world - sin(yaw)*vy_world
```

例如yaw=0时世界+Y是前进；yaw=+90°时世界+X是前进。
X/Y坐标单位在C8T6内部为mm，线上与C板为m；线上yaw为相对初始航向的累计弧度。
目标调试变量的yaw单位特意使用度，字段名为yaw_deg。

连接使用**原遥控的C板4P UART，MCU USART1**；不再接CRSF接收机。
OPS9使用板载对外4P接口（标为STM32），不是IMU接口。

| OPS9板载4P | C板原遥控4P UART |
|---|---|
| 3 TX，C8T6 PA2 | 1 RX，现有固件USART1 PB7 |
| 2 GND | 3 GND |
| 4 RX，C8T6 PA3，可选 | 2 TX，USART1 PA9，可选 |
| 1 +5V | 不接；C板4 +5V也不接，两板各自供电 |

按PCB/接口Pin1辨认，不能按线色或把4P直通线插上。
HWT101继续通过C8T6重映射USART1 PB6/PB7输入，C8T6 USART2 PA2/PA3对外发送。
两侧均115200、8N1、3.3V逻辑，共地。Pi保持USB CDC，USART3历史回调独立保留。

## 两端程序职责

**C8T6：**

- `vendor/witmotion/`纳入本机原工程所带厂商C SDK，文件原样保留并记录SHA256。
- 初始化 `WitInit(WIT_PROTOCOL_NORMAL,0x50)`、`WitRegisterCallBack`；向
  `WitSerialDataIn`送入角度帧，回调读取 `sReg[Yaw]`。厂商不是另有一个
  名为HWT101_GetAngle的函数。原始角度换算：raw×180/32768度。
- 应用外层保留有界帧检验和good/bad诊断，仅将完整有效0x53角度帧送入SDK。
  SDK原文件不改，避免其错误找帧路径中重叠memcpy；不向IMU写配置。
- 软件初始航向和跨±180°解缠绕保留；不是磁北绝对航向。
- 默认编码器对应各自同名坐标；几何结构增加yaw到XY旋转的符号，角度对外仍CCW正。
- 按新IMU观测成批积分，扣轮位偏置后做弧段积分。正式版仅发送新的有效位姿，
  不再每10ms重复旧观测；最大发送100Hz，实际受IMU输出频率限制。
- `debug`默认文字诊断，`product`默认原14字节二进制。接C板应使用product；
  调试版也可经串口 `!BIN`临时切二进制，复位后仍默认文字。

厂商参考：
https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/sdk/arduino_sdk-quick-start

**C板：**

- `robot_control_config.h`中 `CPI_OPS_NAV_ENABLE=1`：USART1由CRSF 420000切为OPS9 115200。
  此为用户明确授权，遥控接收机必须拔掉。
- USART1中断只将带接收时间的字节放入缓冲，StartTask04有界解析并统一下发底盘目标。
  没有新增竞争写底盘目标的任务；旧CRSF/颜色底盘分支保留在编译开关0下。
- 当前定位调试模式不执行蓝色自动前进或红绿夹爪/塔吊动作；Pi协议处理与ACK仍保留。
- 位置P环产生世界系速度，结合实时yaw转为前/左速度；yaw P环持续修正目标航向。
  航向误差大于15°时先对齐，再平移；小误差时平移和修正同时进行。
- 速度矢量上限默认0.15m/s，允许0.02～0.25；角速度默认0.4rad/s，允许0.05～0.8。
  位置P=1/s，航向P=2/s，均是待实机调试的起始值，不是已经验证的最优参数。
- 保留原电机速度环、单轮PI、转速/电流参数和BMI088角速度反馈；仅在OPS9外环模式
  绕开旧的内部积分航向保持与自转位置保持，避免两个位置/角度环相互覆盖。

## 原协议与失效处理

保留14字节：`5C | float32 x(m) | float32 y(m) | float32 yaw(rad) | CRC8`，
浮点均小端，CRC8初值FF、反射多项式8C、覆盖前13字节。
此历史帧没有长度字段、发送序号、源时间戳或状态字段；固定长度和接收时间不等于源端序号。
不偷偷改变兼容帧；源端重启/归零与线路重放不能全部仅凭该帧识别，运行时不得归零/复位。

C板：半帧间隔超过30ms丢弃并重同步；CRC/非有限数/越界帧不刷新有效位姿，
至少两个有效帧才允许正常开始。有效位姿超150ms取消正在执行的目标；
UART错误、缓冲溢出、运行中的位姿大跳变也取消目标。恢复通信不自动续跑，必须新请求。
电机任务额外检查导航控制心跳40ms及接收故障代次，导航任务停调度也会执行零目标。

位姿大跳变保护是软件边界检查，不是运动精度证明。缺序号的旧帧无法完全解决
重复帧/小幅原点改变问题；更严格的竞赛协议可在后续单独设计版本。

## VS Code查看与下发首轮目标

原D盘25物流车工程未覆盖。此次新代码与HEX位于本仓库：

- C8T6工作区：`OPS9/OPS9_固件开发.code-workspace`。
- C板工作区：`firmware/OPS9定位调试.code-workspace`。
- C板配置生成工具：`python tools/configure_cboard_debug.py`，复用C8T6配置中本机ST工具路径。
  换电脑先运行C8T6的configure_vscode.py，再生成C板配置。
- 两块板都保持HEX下载、AXF符号；不允许GDB直接下载ARMCC AXF。
- C板新增配置的schema和GDB符号离线通过，实际下载、断点与Live Watch为UNVERIFIED。
  配置名明确区分下载与仅符号连接，生成配置本身不烧录。

C板可观察 `g_ops_pose`、`g_ops_nav`、`g_ops_goal`：

| 变量 | 含义 |
|---|---|
| g_ops_pose.x_m/y_m/yaw_deg | 当前位置和相对航向 |
| g_ops_pose.valid/age_ms/frames | 数据有效性、接收年龄、有效帧累计 |
| g_ops_nav.state/ack_id | 状态与已处理的调试请求号 |
| g_ops_nav.frame_errors/rx_errors/rejected_jumps | CRC/帧异常、接收异常、大跳变次数 |
| g_ops_nav.vx_forward_mps/vy_left_mps/wz_ccw_radps | 本拍外环速度输出 |

**先静止确认valid=1、坐标正负和yaw响应，再下发目标。不要在车辆运动中暂停C板CPU。**
C8T6若暂停则不要转轮；C板暂停可能使UART溢出，电机也可能保持最后速度，不能把暂停当停车。

首轮示例：从当前所在位置沿当前车头前进10cm，并保持动作开始时的航向。
相对动作只在正式开始时锁定一次目标；不要求车在原点。
只在准备执行这个动作时写下列变量；全部参数先写，request_id最后增加：

```text
g_ops_goal.forward_m     = 0.10
g_ops_goal.left_m        = 0.0
g_ops_goal.delta_yaw_deg = 0.0
g_ops_goal.max_speed_mps = 0.10
g_ops_goal.max_wz_radps  = 0.30
g_ops_goal.timeout_ms    = 10000
g_ops_goal.command       = 5
g_ops_goal.request_id    = 上次值 + 1
```

`command=5`为相对动作的调试器暂停后恢复入口（command=3仍是绝对坐标入口）：上电本身不动，只在新请求到达后进入ARMING；
最多等待2秒，收到连续有效位置至少200ms且有新帧后才执行。如果2秒内没有恢复则取消。
运动开始后再失联不走此重试路径，而是停车并取消；必须重新明确下发请求。
因此可在**停车状态**暂停C板，填好参数及新request_id，再恢复运行。
`ack_id`会等于新request_id，state先为10(ARMING)，随后为2(RUNNING)。

`command=1`为绝对坐标立即目标；`command=4`为相对车体位移立即目标。
C程序使用下方非阻塞API，不要在周期循环中重复发布同一个动作。
`command=2`并增加request_id为取消目标/停车；硬件急停仍应切断驱动使能或电源，不能依赖暂停调试器。
到达条件为位置误差≤5mm、航向误差≤2°，连续200ms且有新帧后进入3(REACHED)，输出归零。
默认动作超时10秒；允许500ms～60秒，超时不会继续尝试。

状态：0等待位姿、1空闲、2运行、3到达、4主动停止、5失联/未就绪、6接收错误、
7位姿跳变、8动作超时、9参数错误、10调试器恢复准备。

## C板总程序执行相对动作与本轮前后修正

任务代码可调用以下非阻塞入口，单位为米/度：

```c
#include "ops_navigation.h"

/* 在任务状态机的动作入口调用一次，保存返回的请求号。 */
uint32_t begin_forward_10cm(void)
{
    return ops_nav_forward(0.10f); /* 当前车头方向前进10cm、保持当前yaw */
}
/* 一般相对动作：ops_nav_move_relative(前进米, 左移米, 逆时针增量度)。 */
```

返回0表示没有排入（参数无效、无有效位姿、有未处理请求或正在运动/准备）。
非0只是请求号；StartTask04每10ms处理接收和目标，目标是否接受需看ack_id和state。
后续周期通过 `g_ops_nav.ack_id == request` 且 `state == OPS_NAV_REACHED` 判断完成；
LINK_LOST/RX_FAULT/POSE_JUMP/GOAL_TIMEOUT/BAD_COMMAND均作为失败，不自动启动下一动作。
任务接口只写邮箱，电机目标仍由StartTask04统一生成，不另开位置控制线程。

相对目标在开始时按当时位姿锁定：

```text
X_target = X_start + sin(yaw_start)*forward + cos(yaw_start)*left
Y_target = Y_start + cos(yaw_start)*forward - sin(yaw_start)*left
Yaw_target = Yaw_start + delta_yaw
```

因此yaw=0时前进10cm对应Y_start+0.10；yaw=90°时对应X_start+0.10。
之后C板每拍读取最新OPS位置/yaw，更新到这个固定目标的误差并驱动电机，到位归零。
`g_ops_nav.target_x_m/target_y_m/target_yaw_deg`显示锁定后的实际目标。
command=5的相对起点在200ms有效位置准备完成后锁定；期间没有运动指令。

用户报告原解算的前后反了。本轮只增加 `CHASSIS_FORWARD_AXIS_SIGN=-1`：
正解进入轮速前对vx取反，反馈逆解的vx同步取反；保留vy、wz和每轮速度PI的坐标约定。
电机ID仍为原1/2/3/4，命令符号数组仍为+/-/+/-、反馈为-/+/-/+，不猜测重排ID。
在原代码dir=0为正RPM的打包定义下，逻辑前进对应四个ID的dir为1/0/1/0，后退为0/1/0/1。
这些是软件推导和单元测试结果，尚不是新版四轮实物方向验收。

为短距离目标将软件到位门限由15mm改为5mm；靠近目标时最低平移速度矢量为0.02m/s，
避免速度降至原底盘0.01m/s停车死区而提前停止。保持速度上限、2°航向门限及200ms到位确认。
5mm是控制判定阈值，不是已经测得的地面精度或有效轮径标定结果。

本轮仅改C板：`ops_navigation.c/.h`、`chassis.c`、相关测试与说明；C8T6未改、未重烧。
备份在`.local/ops9-relative-forward-baseline-20261128/`。

实际命令与结果：

- `D:\anaconda\python.exe -m unittest discover -s tests/firmware -v`：31项通过。
  新增任意起点/0°、90°、-45°朝向的10cm相对闭环、目标不追随当前位置、接口忙保护、
  调试器延迟锁定、失联不续跑，以及实际四轮正解/串口方向打包/反馈逆解配对测试。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条既有警告。
  Code47776、RO1368、RW1040、ZI29424字节。
- 电机反馈测试按整数RPM量化计算容差：平移0.0021m/s、角速度0.011rad/s；
  不把1RPM的量化误差误判为方向错误。

当前C板HEX SHA256：`2881b9ee9e28bd7ee2dfaef61c9994bc257e7569c6e10fa6773735cb112dbaef`。
沿用现有Keil本机设置，未改Pack或编译器。产物仍在`firmware/MDK-ARM/DJI C board/DJI C board.hex`。
没有烧录或试车；新版前后方向、10cm实测误差、航向保持稳定性均为 **UNVERIFIED**。

## 首次接入验证与文件（f0e52e7，历史记录）

备份：`.local/ops9-navigation-baseline-20261128/`，包含修改前C8T6工程和C板相关文件。
新增/修改文件包括：C8T6的ops_config、ops_core、main、build、core_tests、Keil源码注册和
vendor/witmotion；C板的ops_navigation、robot_control_config、USART1路由、StartTask04/06、
chassis外环开关与零目标保护、Keil源码注册；两端说明和C板VS Code配置；两组导航测试。
未修改电机方向/电流/速度环参数、外设引脚、CubeMX、HAL或机械模型。

运行的主要命令及结果：

| 命令 | 实际结果 |
|---|---|
| C8T6目录：`D:\anaconda\python.exe build.py debug product tests` | 三个目标构建成功，0警告；product BIN 12632字节，debug BIN 14076字节 |
| C8T6目录：`python tools/run_arm_tests.py` | 30项ARM机器码仿真，0失败 |
| C8T6目录：`python tools/smoke_firmware.py` | 两版合成寄存器/串口/理想自检回路通过，产品超时停发通过 |
| `D:\anaconda\python.exe -m unittest discover -s tests/firmware -v` | 25项通过，包括真实发送/接收C函数串接、导航任务与UART回调、失联及理想运动闭环 |
| `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe` | C板0错误/14警告，沿用现有缺少换行和未使用项警告；Code47364、RO1368、RW1028、ZI29396字节 |
| `python tools/check_firmware.py` | 74个源码条目，无缺失引用 |
| C8T6目录：`python tools/verify_vscode.py` | 配置/两版GDB符号/补全语法通过，HEX+AXF约束通过 |
| C板配置schema与GDB离线读取 | g_ops_pose/g_ops_goal/g_ops_nav类型和地址可解析 |

ARM仿真需unicorn和pyelftools。本次复用本机已有
`D:\25物流车\OPS9\design\firmware_20261125\test_deps`，通过PYTHONPATH加载；没有安装新依赖。
首次构建暴露SDK寄存器宏q1/q2命名冲突及C板CMSIS屏障头文件遗漏，已修正后重建通过。

C板Keil工程原有未提交的编译器路径/Pack3.0.0等本机设置保留，构建使用这些现有设置；
本次仅提交新增ops_navigation.c源码注册，不把用户此前的Pack等修改混入提交。
Git基线工程Pack声明仍是2.8.0，不声称本次另测了基线Pack。

**UNVERIFIED：新版两板实际下载、USART1双板收发、车体闭环方向与稳定性、最高速度/丢脉冲、
轮径与轮位偏置、旋转中心补偿精度。** 两轮位置偏置默认仍为0，输出参考点是测量线交点，
不是已经标定的底盘中心。位置/航向闭环不能保证消除打滑、轮径误差或陀螺零漂。
本次没有烧录或启动目标板调试；C板会驱动电机，烧录须用户另行确认。

首次接入版本HEX SHA256（C板已被本轮新版替代）：C8T6 product为
`866fb3a68bc827e69238e40561dd0779ea799572790d727268cb5e6925588826`；
C板为`32f3a437202d85228e56e5aae5e5c71f1a25abbe751a255b316f768b88abcfc9`。
C8T6 product RAM（含预留栈/堆）5200字节，未超过20KB。

## 待烧录产物（本机保留，不进Git）

- C8T6正式：`OPS9/firmware/ops9_sdi_20261125/build/product/ops9_product.hex`。
- C8T6调试：同目录`build/debug/ops9_debug.hex`，默认文字，不能直接当定位二进制流。
- C板：`firmware/MDK-ARM/DJI C board/DJI C board.hex`。
- 两端对应AXF仅供符号。不要烧录build/tests/ops9_tests.hex。

建议先下载并静止推车核对两端数据，再在车轮架空条件检查闭环修正方向；
之后再以低速小距离做地面前后/左右/航向保持测试，并主动断开定位线验证停车。

## 2026-11-28 C板实际烧录与首次接收检查

本轮按用户授权烧录C板，使用前述SHA256为`2881b9ee...112dbaef`的HEX；AXF仅作GDB符号，
未执行GDB load，未修改代码、引脚、算法或电机参数，未下发运动目标，未烧录C8T6。

- ST-Link识别目标为Device ID `0x413`（F405/407系列）、1MB Flash，电压3.22–3.23V。
- 烧录前通过CubeProgrammer `-c port=SWD ... mode=HOTPLUG -u 0x08000000 0x100000 ...`
  备份完整1MB Flash到本机`.local/cboard-before-ops-20261128.bin`。
  备份SHA256：`30bab2ad8b0081618870263735bf486a0e831bf79eb2b70182bf1781c67cbfd3`。
- 实际烧录命令：`STM32_Programmer_CLI.exe -c port=SWD sn=E1007200D0D2139393740544 freq=1000 mode=NORMAL reset=SWrst -d "firmware/MDK-ARM/DJI C board/DJI C board.hex" -v -rst`。
  工具返回`Download verified successfully`、`Software reset is performed`。
- 烧录后原有PA0 KEY门控仍保留；用户随后按下KEY。之后实测`g_chassis_ready=1`，
  GDB采样在FreeRTOS idle task，任务已启动；不是仍停在启动按键等待阶段。
- GDB读取USART1：115200、8N1，`RxState=HAL_UART_STATE_BUSY_RX`、`RxXferCount=1`、
  `ErrorCode=0`；BRR=`0x2d9`、CR1=`0x202c`，PB7为AF7，接收中断开启。
- 按键后RAM与GDB采样均为`g_ops_pose.frames=0`、`valid=0`、`age_ms=0xffffffff`，
  RX head/tail均0，frame_errors/rx_errors均0；**尚未观测到OPS字节或有效位置/航向帧**。
  这只能说明本次采样没有收到数据，不能据此认定发送板、接线或接口已经通过验证。
- `g_ops_goal.command=0`、`request_id=0`，导航输出与四轮目标转速均0；检查后GDB已detach恢复运行。

当前结论：C板HEX烧录及Flash校验已完成，启动按键后任务运行已确认。
双板位置/航向接收仍为 **UNVERIFIED**，等待核对OPS9独立供电、运行状态、TX→RX/共地及
C8T6所烧录的版本；闭环运动方向、精度及实物断线停车均未在本轮测试。
原始烧录日志、GDB记录和RAM快照只保存在本机`.local/`，不提交Git。
本轮没有改代码，未重复构建；烧录产物沿用上一轮已构建版本。

### C8T6发送端实测与授权切换正式版（2026-11-28）

用户随后确认接的是C板USART1，且C8T6已供电运行；再次读取C板RAM仍为0帧。
将ST-Link移到C8T6后，识别为Device ID `0x410`、64KB Flash、Cortex-M3。
只读备份64KB到`.local/ops9-current-flash-20261128.bin`，SHA256：
`1eba057dd9ddcd1e9efa88b8994f63ea95afdd12bf9c9bdeea71e071da876d12`。
按Intel HEX数据记录逐字节比较，实际Flash与当前debug HEX的14076个有效字节完全一致，
与product不一致。使用对应debug AXF只读实测`text_mode=1`、`valid=1`、`app_fault=0`，
IMU good=545/bad=0，snap故障、两串口错误、tx_drops均0。文字模式不能被C板解析为定位帧，
但不能单凭这一点解释C板此前未观察到任何接收字节，物理链路仍须验证。

用户明确回复“允许”后，使用CubeProgrammer对C8T6执行`-d .../build/product/ops9_product.hex -v -rst`，
工具返回`Download verified successfully`、`Software reset is performed`。
正式版HEX SHA256为`866fb3a68bc827e69238e40561dd0779ea799572790d727268cb5e6925588826`。
仅下载HEX；product AXF仅用于符号，没有GDB load、代码修改或运动目标。
烧录后只读实测：ops_ms=20441，text_mode=0、valid=1、app_fault=0，IMU good=204/bad=0，
pose_imu_good=binary_imu_good=204，binary_at=20400；TX head=tail=808，缓冲区已排空。
snap.faults/uart1_errors/uart2_errors/tx_drops均0，USART2 BRR=0x139、CR1=0x202c。
这确认固件已进入二进制发送流程，不代替C板接收或线上电气波形验证。
GDB已detach恢复运行，等待用户将ST-Link接回C板，继续验证实际接收。

### 正式版切换后的C板复查（2026-11-28）

用户将ST-Link接回C板后，CubeProgrammer再次识别Device ID=0x413，电压3.37V。
连续3次HOTPLUG RAM采样：uwTick=40870/41509/42138、g_chassis_ready=1；
每次均为g_ops_pose.frames=0、valid=0、age_ms=0xffffffff，RX head=tail=0，
frame_errors/rx_errors/rx_fault_epoch均0。g_ops_goal.command/request_id均0，四轮目标为0。
因此切换product后仍**没有验证通过双板位置/航向接收**；不能把发送流程正常误写成链路正常。
当前需人工核对OPS TX(PA2)→实际C板USART1 RX(PB7)、共地，以及移走ST-Link后C8T6的独立供电。
不根据未核对的插头朝向指定物理脚序；需要接口标识/接线照片或通断测量确认。
快照与解析结果保存在`.local/cboard-ops-product-rx-*`，不进Git。

### 用户确认持续供电后再次复查（2026-11-28）

只读HOTPLUG RAM：uwTick=107859、ready=1，OPS frames/valid仍0；轮速目标0。
补充GDB读取：USART1 RxState=BUSY_RX、RxXferCount=1、ErrorCode=0，BRR=0x2d9、CR1=0x202c，
PB7为AF7；PRIMASK/BASEPRI/FAULTMASK均0、CFSR=0，USART1对应NVIC使能位已开启。
GPIOB IDR=0x7ff8（PB7该次采样为高），USART1 SR=0xc0。另查USART6 SR也为0xc0，
两路该次状态均无RXNE/ORE标志；这不是示波器波形测试，不能证明线缆连通或发送端持续有效。
全程未改代码、未烧录、未写目标；GDB读取后detach。需接线照片或通断测量继续定位。
参考大疆官方C型用户手册第10/11/17页：4P UART为芯片USART1 PA9/PB7，3P为USART6 PG14/PG9。
来源：https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20%E5%BC%80%E5%8F%91%E6%9D%BF%20C%20%E5%9E%8B%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C.pdf

### 首次确认C板持续收到有效定位帧（2026-11-28）

用户再次要求读取后，ST-Link识别C板0x413，电压3.35V。未复位、未烧录、未下发目标。
连续HOTPLUG RAM读取结果：

| 样本 | uwTick（ms） | 有效帧累计 | valid | age_ms | frame_errors | rx_errors |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 42223 | 118 | 1 | 69 | 0 | 3959 |
| 2 | 42847 | 124 | 1 | 99 | 0 | 3959 |
| 3 | 43481 | 131 | 1 | 29 | 0 | 3959 |
| 后续观察 | 64865 | 345 | 1 | 13 | 0 | 3959 |

此段约22.6秒观察中有效帧增加227，约10Hz，累计RX错误没有新增，帧校验错误0。
所有样本x_m/y_m/yaw_rad/yaw_deg均0，ready=1，command/request_id均0（前三次采样），
四轮目标和导航输出均0。**已实测确认C板接收到CRC及数值检查通过的OPS位置/航向帧，且持续更新**。
这次没有移动/旋转验证，因此实际非零数值跟随、坐标方向、精度和运动闭环仍为UNVERIFIED。
累计rx_errors=3959是本次采样开始前已存在的错误，具体发生时段与原因未确定，不能声称整个运行期零错误。
导航state=6（OPS_NAV_RX_FAULT）仍保留故障停机状态；通信恢复没有自动清除状态或恢复运动。
本次不清错误、不写目标、不启动闭环。后续运动测试前需验证动态数据与故障恢复流程。

运行命令：CubeProgrammer `-c port=SWD ... mode=HOTPLUG -r32 0xE0042000 4`识别芯片，
随后多次`-u 0x20000100 0x7000 ...`，Python按已验证AXF符号地址解码RAM。
HOTPLUG读取不是CPU暂停的原子快照，各字段采样时间不同，不能用跨字段tick相减代替age_ms。
原始证据在`.local/cboard-ops-latest-*`及`.local/cboard-ops-latest.json`，不进Git。
本次只更新文档，无代码修改或重新构建；尚未确定用户本次读取前对硬件做过哪些调整。

### 绝对目标调试入口构建验证（2026-11-28）

分支：codex/ops9-y10cm-debug。修改前备份`.local/ops9-y10cm-baseline-20261128/`。
修改文件：ops_navigation.c/.h新增绝对目标接口、Y10cm调试包装和一次触发变量；
freertos.c在现有StartTask04调用调试轮询；test_ops_navigation.py新增有界请求/绝对目标/停机测试；
README和本文档说明入口与验证边界。Keil项目归一化换行后与本轮修改前备份相同，用户原有本机配置未改。

实际验证：

- `D:\anaconda\python.exe -m unittest discover -s tests/firmware -v`：33项全部通过。
  新增测试包含非零起点的绝对(0,0.1m)、保持当前航向、显式一次触发、无定位/忙/非法目标拒绝、
  合成位置反馈到位、RX错误立即停止与恢复不续跑。仍是主机真实C代码+合成反馈，不是实机闭环。
- 初次沙箱GCC子进程编译均失败，未运行测试；在正常Windows工具环境重跑后，一条新增用例因
  合成位置瞬间跃迁触发原有跳变保护，已修正测试轨迹后33项通过，未放宽保护。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条既有警告，
  Code48036、RO1368、RW1048、ZI29424字节。沿用现有ARMCC5与本机Pack设置。
- 新C板HEX SHA256：`aba1edea14ffe79e9e76b06228c63afa05a627953da4b3ee12462d5b23c44675`。

本次未烧录、未下发运动目标、C8T6未改。新调试入口与真实运动闭环仍为 **UNVERIFIED**。
此前烧录版本的静态串口接收证据仍有效，不代表本次新固件已在板上运行。

### KEY单次运动版本实施、构建与烧录（2026-11-28）

前一版手动触发HEX（aba1edea...）已按用户早先授权完成烧录与校验，读取ready=0、触发/请求0，
未远程下发运动。用户随后改为自行按KEY启动，本版实现该明确选择。

分支codex/ops9-key-y10cm；修改前源码、Keil项目与原HEX/AXF在
`.local/ops9-key-y10cm-baseline-20261128/`。修改文件包括robot_control_config.h测试开关，
ops_navigation.c/.h有界KEY等待与状态，freertos.c在同一StartTask04调用，
两组测试、README、AGENTS和本说明。未改电机参数、定位算法、引脚、HAL或CubeMX。

实际验证命令与结果：

- `D:\anaconda\python.exe -m unittest discover -s tests/firmware -v`：37项通过。
  新增KEY后等待ready/有效连续帧、5秒超时取消、显式停止/手动目标取消等待、RX错误重置稳定期，
  实际StartTask04只提交一次和故障恢复不续跑测试。是主机合成反馈验证，不是实机运动。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0错误、14条既有警告；
  Code48248、RO1368、RW1076、ZI29420。项目配置归一化换行后与修改前备份相同。
- 烧录前识别C板ID=0x413、电压3.35V，GPIOA IDR=0xd799（PA0高，KEY未按下）。
  用`-u 0x08000000 0x100000 ...`备份完整Flash到`.local/cboard-before-key-y10cm-20261128.bin`，
  SHA256=`4a7717edea819319ad5091f499d6e9b0e5ce59c945ee474f1511c00340365c70`。
- 按授权使用CubeProgrammer `-c port=SWD ... mode=NORMAL reset=SWrst -d "firmware/MDK-ARM/DJI C board/DJI C board.hex" -v -rst`，
  返回`Download verified successfully`和`Software reset is performed`。
  新HEX SHA256=`9e86b044a45892131cbb78a1dbd20814e8babd612db7985d07a3fa583d5b37c9`。
- 新AXF仅离线提供符号地址，未用GDB下载；HOTPLUG RAM烧录后读取uwTick=13506、ready=0、
  key_state=0、trigger/result=0、command/request_id=0、四轮目标为0，确认等待用户KEY。

本轮没有替用户按KEY或写运动触发值，真实运动/方向/精度仍UNVERIFIED。
原始Flash、日志、RAM与符号记录仅本机`.local/cboard-*key*`保留，不进Git。

### 持续位置/航向保持实施及烧录（2026-11-28）

用户要求将到位即结束改为持续保持。分支codex/ops9-position-hold。
修改前源码、Keil工程及HEX/AXF保存在`.local/ops9-position-hold-baseline-20261128/`。
修改ops_navigation.c/.h、导航主机测试、README、AGENTS及本文说明。
新增hold_position字段、HOLDING状态与ops_nav_hold_at；KEY调试包装调用保持接口。
到位后保持运行许可和固定目标，被推离再纠偏；首次到位/每轮纠偏均保留超时。
普通一次到位接口与坐标变换、限速、阈值、电机参数和引脚保持原有语义/数值。

实际验证：

- `D:\anaconda\python.exe -m unittest discover -s tests/firmware -v`：40项通过。
  包含保持超过20秒不退出、XY和yaw偏移后速度方向正确/再次保持、纠偏10秒超时，
  显式停止、失联、RX错误、跳变、ready丢失后解除保持且数据恢复不续跑。
  测试是主机合成反馈，不是实物推离试验。首次测试启动因自动权限审核超时未执行，重试后成功。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：最终构建0错误、14条既有警告。
  Code48304、RO1368、RW1080、ZI29424。Keil用户工程设置归一化换行后与备份相同。
- 烧录前C板ID=0x413、电压3.35V，GPIOA IDR=0xd791（PA0高）；整片Flash备份
  `.local/cboard-before-position-hold-20261128.bin`，SHA256：
  `e43d6e8485bc2e046726d6e8e0bd840793367e2d053bc7faf87d3b4c28a4544e`。
- CubeProgrammer `-c port=SWD ... mode=NORMAL reset=SWrst -d "firmware/MDK-ARM/DJI C board/DJI C board.hex" -v -rst`，
  返回`Download verified successfully`与`Software reset is performed`。
  新HEX SHA256：`4a88eb7e0fa0d98597e92822d318dde93149bd4fd1b34296726d6a0c2131538f`。
- 新AXF仅离线解析符号；HOTPLUG读取烧录后uwTick=11551、ready=0、key_state=0，
  trigger/result=0、目标command/request=0、四轮目标0，确认仍等待用户按KEY。

未替用户按KEY、未远程触发运动、未做实物推离或定位精度试验，仍 **UNVERIFIED**。
烧录证据及RAM在本机`.local/cboard-*hold*`，不提交二进制/日志。
