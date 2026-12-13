# S2整轮比赛实现与验证

基准为用户工作区 `e216d9f`（`31d399e`的后继），分支 `codex/s2-preliminary`。用户未提交的演示文稿及素材保留，未修改电机PID/ID、外设引脚、CubeMX、工具链、Pi视觉算法或串口配置。最终是否可实车跑完整轮仍取决于[现场教点及验证](competition_s2_teaching.md)，当前 **UNVERIFIED，禁止当作已完成实车验收**。

规则依据用户提供的《附件2：2027年第十四届北京市大学生工程实践与创新能力竞赛暨第十届中国大学生工程实践与创新能力大赛省级复赛-命题与运行方案.docx》智能搬运部分。已读取初赛任务码、两批搬运、跨区不持物、同色堆叠、统计和一键启动的文字；检查内嵌图3-1场地、图3-3工位、图3-5物料图。图3-2原料盘、图3-4圆环亦已从内嵌图提取检查（图3-4由EMF渲染），未把物料公称60mm转换成电机行程；不根据规则猜比赛限时。此轮无障碍验收是用户指定范围，不代表已实现规则所述随机障碍物应对。

## 分工与状态传递

| 模块 | 输入、请求与完成依据 |
|---|---|
| `competition.c`总赛程FSM | WAIT_READY→RUNNING→COMPLETE/FAILED；通过带phase/batch/item的有限操作序列调度两批；始终只有一个未完成request ID |
| 转场子状态机（Task04） | 执行参数表中的每个单轴点；只提交一次，等待OPS ack_id匹配且REACHED；跨区前库存可信、手空、收臂，禁止对角跨区 |
| 工位动作子状态机（Task06） | HOME/PICK_RAW/STOW_A/B/C/TAKE_A/B/C/PLACE_C/PICK_C/PLACE_T/STACK_T/STOW；共用动作参数，不复制两批；初始HOME记录ID5零点并检查6020角度，机械标记由操作员在驱动上电前对齐，不在蓝区先展开；取放在中转高度转向，接触高度开闭，抬升后回转。仅空爪时请求视觉对齐 |
| 可重复XY核心 | `visual_xy_runtime_start()`返回新ID，拒绝忙时重复；Task04唯一底盘XY输出，Task06保持6020，比赛禁用ID6；沿用两轴共同到位、200ms稳定、10秒期限；取消和ID匹配后由Task06释放210°视觉所有权，再显式提交工位角 |
| `pi_link`/MAIN_Task | 保留115200 8N1 UART6 V1、长度/CRC/序号/年龄/心跳/TASK_ACK；二维码只在当前扫码会话接受新鲜完整15字节结果；比赛不启用自动QR重连或双击KEY切任务；BLOCK按预期颜色、距夹爪的距离和目标连续性选择，不用blocks[0]。比赛空环由 Task04 传入目标槽及预计空槽掩码，三环按 dx 从小到大编号，部分视野结合 OPS 工位窗口、相对顺序、库存和当前锁定位置判断 |
| 显示任务 | 只读；完整15字节任务码两行16×32大字，统计大字与小字诊断轮播；字体毫米高度仍须现场测量 |

Task04调用既有`ops_nav_step`后是唯一`chassis_set_target`调用入口。Task06调用既有6020 PID、X_V2轨迹和SG90驱动，ID5负责升降，伸缩固定在0°标记。位置/速度包独立校验并限制100ms新鲜度；反馈会话跨动作保存，失联后新包不能续跑。ID5使用新的比赛反馈快照，避免把历史Lift驱动的“曾收到反馈”当成新鲜位置；没有替换历史Lift驱动。总线命令复用现有调度器暂停保护，等待均由子状态推进，不调用阻塞升降测试函数。

协议层TASK_ACK只确认Pi接收识别任务。机构子任务收到请求、机械到位和物料确认分别保存；动作日志中的`received`仅表示子任务接收同一请求，不虚称X_V2带有不存在的请求ID反馈。`g_competition_fault`锁存首次失败时Pi任务序号/ACK原始状态、OPS状态与错误计数、机构阶段及电机错误，链路恢复不覆盖。`g_mission`包含独立车槽/C/底层/叠层/夹爪的颜色与known状态，`log[]`保存每次动作ID、批次、物料、阶段、三类确认和原始故障。动作失败可能已移动货物时，将相关库存标为UNKNOWN，停止推进并保留首个错误。统计按场地取放动作计数，车槽中转不计数。`known` 表示可以继续使用动作推算的库存，`material=0` 表示物料未独立复核。OLED 显示 CARGO UNVERIFIED。

## 空爪观察

每批首次到 W、N 先执行 ARM_VIEW。空爪到 +720°、210° 后执行 OBS_ROW，建立同一高度的整排参考，再收臂转场。到目标槽重新执行 ARM_VIEW、OBS_SLOT、ALIGN_SLOT，统一在取车槽物料之前完成。共 4 次中心观察、12 次槽位观察和 12 次放置前对齐。原料和粗加工回收在 PICK_RAW、PICK_C 内对齐。第二批 N 按首批放置动作记录查找实际底件。看不到指定底件时等待或停机。

Task04 等 XY 停车请求得到同 ID 的 STOPPED，再用当前 OPS 位置和航向提交保持。进入 HOLDING 且取得保持开始后的对准帧，才允许 Task06 下降抓料或启动后续 TAKE。OPS 持续保持到 STOW 或外部放置结束。持物、旋转、升降不依赖物料画面。相机和 UART 保持在线。抓空、掉料或码垛失败可能未被发现。

观察姿态不符报 0x75001，中心或槽位超时报 0x75002/3，Pi 任务异常报 0x75004/5。0x73003 至 0x73007 表示 XY 停车或 OPS 保持交接异常。

## 示例156+123+516+231

扫码锁定后，第一批按红/黑/浅蓝执行：每件PICK_RAW→STOW A/B/C，三件装齐收臂转场；TAKE→PLACE_C依次为C1/C2/C3，**三个放置动作完成后**PICK_C→STOW按原顺序回收；到暂存后TAKE→PLACE_T依次T1/T2/T3。每次放置动作完成后登记 `store_slot_by_color[1]=1,[5]=2,[6]=3`。

N→J→RLINE→实际R后，第二批按黑/红/浅蓝等待各自有效、稳定观测，依次装A/B/C；粗加工按C2/C3/C1先放齐再原顺序回收；暂存查询动作登记的颜色表，得到**T2/T1/T3**，第四组只用于粗加工槽位。每次STACK_T前须空爪定位同色底件，放置后不复核叠层，完成后回N→J→Q→E2→记录的S2（Q不再扫码），收臂、核对整车包络入蓝区，锁定显示抓12/放12。

失联/OPS失效/反馈超时/会话被替换/未知库存/限时到均停止，不跳色、不部分回库、不自动从中间重启。只有闭爪前的视觉丢失允许在当前工位结束旧请求后重新获取；QR失败只沿合法Q窗搜索并回Q中点。没有原路线3秒停留冒充工位完成，也没有因收到TASK_ACK而变更库存。

## 验证边界

软件顺序核对用真实C调度器、注入明确的动作确认，不模拟物理抓取、升降、相机或码垛。`tools/test_competition.py`覆盖两个任务码（含指定示例）、178请求/57单轴腿（共同航向）及191请求/63腿/7次J点转向（不同教点航向）、两批先放齐再回收、同色表、回S2、12/12计数，以及错误ID/重复结果/机构未到位/第二批等待/失败锁定/夹爪持货禁转场/缺底件表。运行轨迹本地保留`.local/competition-sequence.csv`，不提交生成日志。

本轮确切构建、测试结果和日志位置在交付记录中填写。**代码构建、软件顺序核对、实车整轮是三种不同结论**；所有实车动作、UART6双向通信、Pi现运行目录/服务、OPS动态误差、机构可达性、相机手爪/上下层视野和真实码垛平稳性仍UNVERIFIED。未烧录、未部署、未连接串口运行电机。

## 2026-12-12交付记录

修改文件：新增`competition.h/.c`（完整调度/库存）、`competition_config.h/.c`（教点和阻断）、`competition_port.h/.c`（两任务子状态机/驱动/物料确认）；修改`robot_control_config.h`、`main.c`、`freertos.c`、`ops_navigation.h/.c`、`pi_link.h/.c`、`visual_xy_test.h/.c`、`visual_y_align.c`、`chassis_can.c`及Keil `.uvprojx`（只增加3个源文件入口）；新增`tools/test_competition.py`、`tools/tests/competition_host/core.c`，扩充`tools/test_visual_xy.py`及其host harness；更新README和本组3篇操作/教点/实现文档。未提交生成固件、日志、规则附件或用户演示文稿。

| 实际执行命令 | 结果 |
|---|---|
| `python tools/test_competition.py` | 两个不同任务码、相同/不同工位航向均走到S2；146请求/57腿或159请求/63腿/7次J转向；抓12/放12。错误ID、重复结果、缺物料确认、第二批等待、失联锁定、夹爪持货、底件表不可信均停止推进。注入确认，不是物理仿真 |
| `python tools/test_visual_xy.py` | 33场景＋4启动组合通过，包括非中环目标、同色手持件与底件分离，重复运行新ID、释放210°、候选选色/连续性、限速API，以及原CRC/旧序号/过期/失联停车 |
| `python tools/test_visual_y.py` | 44场景通过，原接口/反馈间断/释放/行程/超时等 |
| `python tools/test_pi_uart6.py` | 11后端/协议场景＋4 USB隔离组合通过；UART6/OPS1分派、CRC/序号/年龄/断线不续跑 |
| `python tools/check_firmware.py` | 80个源文件入口，无缺失；ARMCC5.06u7、DFP3.0.0未变 |
| `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe` | 默认XY配置0 Errors / 6 Warnings，Code61968/RO1540/RW1384/ZI38896；`.local/keil-20261212-212336-437.log` |
| `./.local/competition-enabled-build/tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe` | 隔离副本仅把比赛开关置1，0 Errors / 6 Warnings，Code77396/RO3872/RW1584/ZI46680；`.local/competition-enabled-build/.local/keil-20261212-212256-977.log` |
| `git -c core.whitespace=cr-at-eol diff --check -- firmware tools docs README.md` | 无空白错误；沿用既有CRLF策略，不统一重写旧文件换行 |

6项编译警告来自SG90头文件末尾缺换行（新模块引用使它多出现一次）、原CAN未引用函数及原底盘未引用变量；没有更换Pack、编译器或清理用户驱动参数。受限环境最初一次构建exit15且未产生日志，不计为成功；之后实际完成上述两次零错误构建。

## 当前配置

上述 12 月 12 日记录仅供追溯。当前以[教点表](competition_s2_teaching.md)为准，已取消全部手填视觉窗口。近侧和部分环判断、场地标定、车体包络、限时和实车验证仍待完成。`verified=0`，保持比赛关闭。
