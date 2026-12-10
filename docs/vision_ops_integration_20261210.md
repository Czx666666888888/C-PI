# USB CDC＋OPS 视觉程序集成（2026-12-10）

来源：用户提供 `初版_V1.0_视觉X对位.zip`，SHA-256
`4641f1fab894370a96b29feb909a3f9195a9be43d97b64694f5aa1ea015be093`。
压缩包仅作为源码和算法来源；包内烧录/接线说明没有执行。

## 合入内容

- `PI/main.py`、`communication/protocol.py`：任务 0–3、匹配 TASK_ACK、QR UTF-8、LOCALIZATION、多目标、相机异常清结果和重连。
- `PI/vision/`：包内圆块上表面、圆弧、印刷圆环、主目标跟踪、三帧圆环确认和最新相机帧。算法和 HSV 原样保留，没有再次计算既有偏差。
- `PI/recognize.py`、预览服务、单独识别服务及包内测试；保留原 `legacy/` 和独立 frustum 实验。
- `firmware/Core/Src/pi_link.c`：USB传输不变，接收主圆块/三圆环中间点，保留C板时间共识；白色/未知仅显示，不授权运动；心跳断线退役旧任务会话。
- `ops_navigation.c/.h`：新增显式视觉 X 对位，沿用 StartTask04 的唯一底盘输出和原OPS故障防护。
- `tools/test_vision_ops.py` 及 `tools/tests/vision_ops_host/`：实际C源码的主机协议/导航测试。

未导入包内 USART6、关闭OPS、旧坐标映射、机械臂自动流程、HAL/RTOS/Pack/编译器或预编译 HEX。
USART1仍由OPS9独占，Pi仍为USB CDC，USART3不新增接收。电机参数、引脚和CubeMX不变。
任务开始时已有的 main/freertos/OPS调参/Keil/演示文件修改保留，不纳入本次提交。

## 对位如何调用

物理 KEY 启动门控和现有 KEY 路线选择保持原样。双击 KEY 仍切换 Pi 识别任务；
识别任务不会自动触发视觉运动，也不打断现有路线或最终位置保持。
在现有路线结束并明确停止其保持后，从任务上下文执行：

```c
/* 非阻塞：先请求识别任务，再由上层等待 ACK、三帧共识和空闲导航。 */
pi_link_request_task(PI_TASK_BLOCK); /* 或 PI_TASK_RING */
/* 等 g_pi_task_info.state==PI_TASK_ACTIVE，且 control_target.valid 后，只调用一次： */
uint32_t id = ops_nav_align_visual(); /* 0=忙/目标或OPS无效，禁止自动循环重试 */
/* 等 g_ops_nav.ack_id==id 且 state==OPS_NAV_REACHED；其他终态作失败处理。 */
```

也可运行期写 `g_ops_visual_align_trigger=1` 一次；StartTask04 在原 `ops_nav_debug_poll()` 内消费，
返回 ID 在 `g_ops_visual_align_request_id`。仍走 `g_ops_goal` 邮箱；command=8由API保留，command=7仍是原地旋转。
明确停车仍使用原 command=2，最后递增 request_id 提交；禁止另起线程写 chassis_set_target。

视觉 X 是相机像素 dx，不是OPS世界坐标X，也不转换成米。保留包内 `dx>=10` 前进、`dx<=-10` 后退、
`abs(dx)<10` 前后速度为0，比例0.0014 m/s/px，平移合速度上限0.07m/s；dy仅观察。
OPS用于保持提交时的横向直线和航向；世界+X前进、+Y右移、yaw逆时针为正。
纠偏航向上限0.3rad/s，航向偏差超过20度先纠角；横向/航向在5mm/2度内且视觉误差在死区，
连续200ms并至少两帧OPS更新后 REACHED 并结束本次运动，不持续自动续跑。
总对位最长10秒。视觉丢失/变色/任务换代、USB错误、OPS过期/故障/跳变均停止，恢复数据不续跑。
像素方向依赖安装姿态，视觉方向、阈值与实机闭环全部 **UNVERIFIED**。

## 部署边界

没有连接Pi、改变服务、烧录或发送硬件运动指令。
`PI/config/default.json`保留原 `/dev/serial0` 记录，不能按它启动当前USB方案。
须先验证USB枚举及稳定设备路径，再覆盖 serial_device；不猜 ttyACM0。
安装脚本仅安装unit并daemon-reload，不自动启用、停止或重启服务。
源码可通过 `tools/deploy_pi.ps1` 先预检查，`-Apply`才写入，哈希冲突人工合并。

## 验证记录

- `python -m unittest discover -s PI/tests -v`：41项通过。
- `python tools/test_vision_ops.py`：真实pi_link.c＋ops_navigation.c，主机时钟/USB/RTOS替身；23场景通过（含CRC、长度、序号、ACK、过期年龄、失联停车和恢复不续跑）。
- 暂存提交中的协议/导航源码另行导出后运行同一主机测试：23场景通过，未包含用户既有调参。
- `python tools/check_firmware.py`：74个源码入口，无缺失引用。
- `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`：原ArmCC 5.06u7、现有DFP3.0.0，0错误/14条既有警告；Code57732、RO1404、RW1180、ZI38740。
  沙箱内首轮因编译器DLL重定位失败，验证编译器在沙箱外正常后重跑成功；未更换工具链。
  成功日志 `.local/keil-20261210-170131-826.log`，生成物留本地，不提交。
- Linux PTY脚本 `PI/scripts/mock_uart_test.py` 在Windows未运行；其端到端验证 **UNVERIFIED**。
- USB枚举/双向收发、真实相机精度、OPS辅助视觉运动、制动与机构动作 **UNVERIFIED**。

构建和主机测试基于保留用户原有修改的当前工作区；源码包会注明此状态，不把既有未提交调参冒充本次Git提交。
