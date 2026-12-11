# ID6视觉Y对齐与6020的210°保持

2026-12-11。新增逻辑在C板，Pi沿用已有LOCALIZATION的dy，不修改视觉算法或通信格式。
用户确认：ID6 dir=0伸出、dir=1缩回；dy>0应伸出、dy<0应缩回。

当前默认已切为[XY联合测试](visual_xy_test.md)：`CPI_VISUAL_XY_TEST=1`，下述独立Y调用及原流程模式须先关闭XY测试。

## 行为与参数

先将6020闭环保持在绝对210°，连续200ms满足现有±1°/80RPM到位判定后，才允许ID6运动。
6020偏离到位范围时立即停止ID6，恢复210°并连续稳定200ms后继续本次未超时的Y对齐。
若6020反馈失效或会话更换，Y对齐中止且解除6020目标，不随反馈恢复自动重启。

| 参数 | 当前值 | 单位/作用 |
|---|---:|---|
| `CPI_VISUAL_Y_ALIGN_ENABLE` | 1 | 逻辑可用；不会自行触发 |
| `CPI_VISUAL_Y_DEADBAND_PX` | 10 | abs(dy)<10停止ID6，恰好±10仍调整 |
| `CPI_VISUAL_Y_KP_RPM_PX` | 0.2 | RPM/像素，正负方向如上 |
| `CPI_VISUAL_Y_MAX_RPM` | 20 | ID6最高转速，沿用原缓速上限 |
| `CPI_VISUAL_Y_ACC_RPMPS` | 100 | 沿用原加减速 |
| `CPI_VISUAL_Y_TIMEOUT_MS` | 10000 | 含6020等待及Y调整；超时中止 |
| `CPI_VISUAL_Y_TRAVEL_TURNS` | 2.0 | 相对参考点的正负圈数，修改这一处即可 |
| `CPI_VISUAL_Y_TRAVEL_DEG` | 720（自动换算） | ID6相对参考点的电机角度限制±720°（±2圈） |
| `CPI_VISUAL_Y_STOP_MARGIN_DEG` | 15 | 向外运动到±705°时提前停止 |
| `CPI_VISUAL_Y_TOTAL_DEG` | 1440（自动换算） | 本次动作累计绝对转角上限，包含往返 |
| `CPI_VISUAL_Y_POLL_MS` | 20 | ID6位置查询周期，ms |
| `CPI_VISUAL_Y_MOTOR_TIMEOUT_MS` | 100 | 位置反馈有效期，ms |
| `CPI_VISUAL_Y_FEEDBACK_WAIT_MS` | 1000 | 启动后等待首次有效ID6位置反馈上限，ms |

上述参数集中在`firmware/Core/Inc/robot_control_config.h`。未改ID6电流、外设引脚、CubeMX、
HAL、RTOS、Pack或编译器，也未改用户原有6020 PID调参。

参考点在本次MCU上电后第一次Y动作的首个有效ID6位置反馈建立，不改写电机零点；
后续显式重试沿用该参考点，不能通过反复触发将相对行程无限向外移动。
只有每次动作的累计转角清零。未收到有效位置反馈时不使能ID6运动。
这里的行程是**电机角度**，没有齿轮/丝杆换算就不能写成毫米；±720°（±2圈）为临时试验值。
没有新增硬件限位或回零功能，不代表已确认机械安全行程。实测伸缩距离、限位及停车余量 **UNVERIFIED**。

abs(dy)<10连续200ms，且期间收到不同序号的有效视觉目标，才结束本次Y动作。
到位后ID6持续发送STOP，6020继续保持210°；dy之后再变化不会自行启动ID6，需显式新请求。
视觉丢失、过期、变色、任务换代、心跳中断、USB接收错误、ID6反馈间断/会话更换、
行程耗尽、10秒超时、CAN丢包/驱动拒绝都会停止ID6并结束本次对齐。
视觉或ID6故障时仍保留健康的6020保持；6020反馈故障时输出归零并保持退役，恢复不续跑。

## 调用与原流程

必须先通过原KEY启动门控；选择Pi的物块或圆环任务，等TASK_ACK生效并取得新的有效时间共识目标。
参考点和dy定义沿用Pi：(290,260)，dy=260-cy；不重复计算偏差，也不将像素当毫米。

```c
#include "visual_y_align.h"
/* 条件满足后只调用一次；返回非0仅表示排队，最终看ack_id和state。 */
uint32_t id = visual_y_align_start();
/* 等g_visual_y.ack_id==id，再等state==VISUAL_Y_REACHED或其他终态。 */
/* 停止伸缩，保留6020的210°保持： */
visual_y_align_stop();
```

调试器也可写`g_visual_y_trigger=1`一次启动，`=2`一次停止；任务消费后清零，
返回请求ID在`g_visual_y_request_id`。与视觉X对齐相同，切换Pi识别任务不会自动触发运动。
不在循环中反复提交新请求；停止/失联/超时后不自动重试。

- 当前`CPI_GM6020_POSITION_TEST=1`：原210→0→30→60→反向210的KEY序列不变。
  等最终210保持（KEY=6）后再触发Y；也可在人工接管后，手动目标210到位保持时触发。
  其他测试运动/停留期间拒绝Y请求，防止两个位置目标竞争。
- Y取得保持所有权后，原测试state变为STOPPED、KEY=4，表示显式交接，不是Y故障。
  此时看`g_visual_y.state`；OLED第5–8行显示Y状态、dy、ID6转速、D相对转角、S累计转角和耗时。
  GM6020的ANGLE仍为实时反馈。人工`gimbal_test_stop()`或新的测试邮箱请求优先，取消Y所有权。
- 原OPS模式（`CPI_GM6020_POSITION_TEST=0`且`CPI_CHASSIS_STRAIGHT_TEST=0`）：
  StartTask06等待显式Y请求，未触发时6020/ID6无新增动作。仅在OPS无运行/等待中的目标且邮箱无待消费请求时接受。
  OPS已有的最终位置保持可保留。若启动新的底盘导航，取消当前Y动作；Y逻辑不写底盘速度。
- 原StartTask04仍是唯一`chassis_set_target()`拥有者。X对齐接口`ops_nav_align_visual()`和原OPS全流程保留。
  本轮X与Y是独立动作，未自动串联。Y不改变Pi任务、不驱动底盘、不操作升降ID5或夹爪。
- CRSF历史模式`CPI_OPS_NAV_ENABLE=0`不允许调用Y接口，不与历史遥控ID6竞争。

## Y状态

| state | 含义 |
|---:|---|
| 0 | IDLE，未请求 |
| 1 | WAIT_HOLD，等待210°稳定/ID6位置反馈 |
| 2 | ALIGNING，按dy调整或确认死区 |
| 3 | REACHED，ID6停、6020持续保持 |
| 4 | STOPPED，显式停止/人工接管 |
| 5 | BUSY，当前控制分支/导航/6020流程不允许 |
| 6 | TARGET_LOST，视觉/任务/心跳/USB错误 |
| 7 | GIMBAL_LOST，6020反馈故障，保持已退役 |
| 8 | MOTOR_LOST，ID6位置反馈故障 |
| 9 | TIMEOUT，10秒到期 |
| 10 | TRAVEL_LIMIT，试验行程耗尽 |
| 11 | CAN_ERROR，发送丢包/驱动拒绝 |

Y状态3与旧位置测试STATE/KEY的编码不同；以所在行及变量区分。

## ID6反馈协议与控制所有权

新增CAN1 FIFO1解析钩子，仅接受扩展数据帧ExtId=0x600、DLC=7：
`36 sign magnitude:u32BE 6B`，sign只允许0/1，幅值≤INT32_MAX，单位0.1°。
符号、长度、地址、帧型或校验不对均不刷新反馈时间。会话epoch捕获100ms间断，
即便帧在下一次任务轮询前恢复，也中止旧动作。

协议依据[张大头智控发布的X系列V2手册，第7.2.2和7.4.2节](https://2048ai.net/681c767ba5baf817cf497faa.html)。
旧Lift ID5的解析保持原状，本轮只为ID6新增独立解析，不把其既有格式用作行程依据。
新模块复用已有X_V2发送封装。调用ID6发送时短暂挂起调度，防止底盘高优先级任务改写
驱动内部共享静态命令缓冲；中断及HAL时钟保持运行，原有有界CAN等待不改。
所有ID6/6020动作仍在原StartTask06执行，不新增写电机线程。

## 验证与变更

新增`visual_y_align.h/.c`和专用主机测试；修改freertos任务交接/OLED、统一配置、
6020的owner停止/交接接口、chassis_can的ID6接收钩子、Keil新增源文件入口、原6020测试隔离开关及本说明。
Pi源码、外设配置和其他既有未提交修改保留。

验证命令：

- `python tools/test_visual_y.py`：38项通过，含真实StartTask06的6020测试/原OPS分支、人工STOP接管、禁用开关；真实GM PID、X_V2命令编码及CAN FIFO接收使用主机HAL替身。
- `python tools/test_gm6020_safety.py --route-only`：31项通过（工作区现有PID调参，显式关闭XY/Y以回归旧6020模式）。
- `python tools/test_vision_ops.py`：23项通过，含帧校验、过期和失联停车。
- `.local/visual-xy-verify`为HEAD基线加本次必要变更的隔离源码；该副本运行同名Y测试38项、6020完整测试66项、X/OPS测试23项均通过，未把用户原有PID/OPS修改纳入基线。
- 当前XY配置的Keil最终构建及切回OPS构建见联合测试说明。

未烧录、未部署Pi、未发送实机运动命令；硬件 **UNVERIFIED**。


## 用户可调行程（2026-12-11）

在`firmware/Core/Inc/robot_control_config.h`只需修改：

```c
#define CPI_VISUAL_Y_TRAVEL_TURNS 2.0f
```

这是相对参考点的±圈数，默认±2圈，即±720°；角度上限自动乘360，累计转角预算自动取其两倍。
`CPI_VISUAL_Y_STOP_MARGIN_DEG=15.0f`仍单独可调，当前向外调整到约±705°即停止。
修改后需要重新编译、烧录才会生效；原20RPM限速与10秒超时保持，各保护先到先停止。
因此调大圈数不会自动延长运行时间。行程仍是电机角度，并非毫米，实机 **UNVERIFIED**。


本次行程参数修改验证：

- 修改文件：统一配置、Y/XY两份说明、Y测试执行器及两份主机反馈fixture。
- `python tools/test_visual_y.py`：40项通过，包含±704°仍可调整、±706°提前停车、累计1440°预算和参考点不随重试重置。
- `python tools/test_visual_xy.py`：21联合场景＋4启动组合通过，包含新行程限制使两轴共同停止。
- `python tools/check_firmware.py`：76个源文件入口，无缺失。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：0 errors、5项原有warnings；日志`.local/keil-20261211-234449-800.log`。
- 未烧录；实际直线行程与停车余量仍UNVERIFIED。
