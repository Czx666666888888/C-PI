2026-12-12 当前默认固件为 [ID6 单轴位置测试](docs/id6_position_test.md)。驱动上电前对准标记，按一次 KEY 后电机正向转到 +360° 并由驱动器保持。实机 UNVERIFIED，未烧录。

2026-12-12：新增启停区2两批比赛FSM、库存/同色码垛/回库和动作确认。默认 `CPI_COMPETITION_ENABLE=0`，保留当前XY测试；教点和物料确认能力缺失时比赛入口锁定停车。见[一页操作说明](docs/competition_s2_quickstart.md)。实车整轮 **UNVERIFIED**，未烧录、未部署。

2026-12-12：OPS地图点位参数现按毫米填写（`_MM`），内部自动换算为米，实际目标位置保持不变；见[填写位置与验证](docs/ops_full_route_test.md#点位改为毫米填写2026-12-12)。未烧录，实机UNVERIFIED。

2026-12-12：用户当前接线改为Pi GPIO UART→C板USART6（115200 8N1），OPS仍用USART1。
固件默认已选UART6，USB保留为可选后端；[接线、配置及验证](docs/pi_uart6_20261212.md)。实机UNVERIFIED，未烧录。

# C-PI 智能搬运机器人

Windows OPS9 定位调试界面：运行 `python tools/ops_monitor/app.py` 或双击 `tools/ops_monitor/start.cmd`，支持串口只读显示位置/航向/轨迹与诊断；`--demo`可离线演示。接线与验收边界见[OPS调试台说明](docs/ops_debug_ui.md)，真实串口联调UNVERIFIED。

2026-12-11：当前KEY测试切为视觉XY联合对齐：底盘X＋OPS、ID6伸缩Y，6020保持210°。
6020四位置序列和OPS全流程当前关闭并保留代码，见[联合测试开关与用法](docs/visual_xy_test.md)。未烧录，实机UNVERIFIED。

2026-12-11：新增显式视觉Y对齐：6020保持210°，ID6按dy伸缩相机，带电机转角行程限制与失联停车。
原6020序列和OPS全流程保留，见[接口与参数](docs/visual_y_alignment.md)。未烧录，实机UNVERIFIED。

2026-12-11：6020测试模式的KEY入口已串联210°→0°→30°→60°→210°，前四点各连续保持3秒，
最后持续保持；停止/失联/超时中止且不续跑。原OPS全流程保留，见[串联测试说明](docs/gm6020_sequence_test.md)。未烧录，实机UNVERIFIED。

2026-12-10：已合入《初版_V1.0_视觉X对位》的Pi视觉/任务协议，并新增USB CDC＋OPS辅助视觉对位接口。
保留原底盘/KEY路线；视觉运动须明确下发一次，失联取消且不自动续跑。
使用、验证与部署限制见[本次集成说明](docs/vision_ops_integration_20261210.md)。实机UNVERIFIED，未烧录。

2026-12-08 已移除独立旋转测试开关与启动入口，KEY恢复QRCODE→CATCH→PLACE→STACKING完整流程。流程内所有原地转向统一调用`ops_nav_rotate_in_place()`，转动全程保持各段起始OPS XY；原转角、位置点停留及最终保持行为保留。未烧录，实机UNVERIFIED，见[串联测试说明](docs/ops_full_route_test.md)与[旋转说明](docs/ops_in_place_rotation.md)。

2026-12-06 当前KEY测试入口已改为QRCODE→CATCH→PLACE→STACKING，每个位置点到位保持3秒，最后持续保持位置/航向。地图参数由ops_navigation.c顶部定义，见[串联测试说明](docs/ops_full_route_test.md)。未烧录，实机UNVERIFIED。

2026-12-06 坐标定义更新：OPS零航向时前进+X、右移+Y，航向仍逆时针为正；下文旧轴定义已被替代。当前C板导航已统一新变换，见[坐标定义与验证](docs/ops_forward_x_right_y.md)。实机运动UNVERIFIED，未烧录。

独立的 STM32F103C8T6 OPS9 定位固件见 [OPS9 开发入口](OPS9/README.md)，与下述 DJI C 板固件分别维护。
当前OPS9通过原遥控4P USART1接入C板，遥控暂停；坐标、调试目标与验证结果见 [OPS9定位闭环](docs/ops9_navigation.md)。C板静态接收已实测持续更新；动态坐标与运动闭环仍UNVERIFIED。
当前C板支持`ops_nav_forward(0.10f)`从当前位置沿当前车头闭环前进10cm；已按用户反馈修正前后正/逆解方向，需新版实机复核。
当前已烧录KEY持续保持测试版：复位后按KEY，等待底盘/OPS就绪，前往绝对目标X=0、Y=0.10m并持续保持位置/提交时航向，限速0.05m/s。每次复位只提交一个保持目标；失联/故障停止且不自动恢复，实机运动UNVERIFIED。`CPI_OPS_KEY_Y10CM_TEST=0`可恢复手动触发模式。

2027 智能搬运项目：Windows 开发与 Git，树莓派运行视觉与 UART，DJI C 板 STM32F407 执行实时控制。

```text
C-PI/（本机文件夹名 26C-PI）
├── AGENTS.md / README.md / .gitignore
├── firmware/   Core、Drivers、Middlewares、Lib、MDK-ARM、DJI C board.ioc
├── PI/         legacy、communication、vision、config、tests、scripts、systemd
├── tools/      build_firmware.ps1、check_workspace.ps1、deploy_pi.ps1、pull_pi.ps1
└── docs/
```

本地 DJI C board(1)/ 原件与 .migration-remote/ 下载暂存保留、已忽略。开发使用 firmware/ 和 PI/。
双击 `firmware/MDK-ARM/DJI C board.uvprojx` 打开 Keil；根目录 PowerShell：

```powershell
./tools/check_workspace.ps1
./tools/build_firmware.ps1
python -m unittest discover -s PI/tests -v
./tools/deploy_pi.ps1
./tools/deploy_pi.ps1 -Apply
./tools/pull_pi.ps1
./tools/pull_pi.ps1 -Apply
```

工具不硬编码盘符；Keil 从注册表/PATH/KEIL_UV4 发现，也可传 -KeilPath。同步依赖 Python 3、Windows OpenSSH 和 Pi python3，支持 -Target user@host -RemoteDir /absolute/path。
默认预检查；-Apply 才传输。不删除文件，不重启服务。首次遇到不同内容拒绝覆盖；之后仅替换匹配 .local/ 上次共同哈希的文件；回拉有 PI 未提交修改时阻止写入。丢失状态文件后恢复首次同步保护。
首次 SSH 需人工验证主机指纹并配置密钥，脚本严格检查 known_hosts 并使用 BatchMode。排除 venv、缓存、日志、常见密钥与 .env，凭据不得放入源码。
避免两端同时编辑。单文件替换原子，整批非事务；失败请复查后重跑。旧 PI/scripts/deploy.sh 保留作历史工具，缺少上述保护，Windows 使用 tools 入口。

2026-11-07 实际 Keil rebuild **PASS，0 Errors / 14 Warnings**。用户已执行 ST-Link 烧录，Keil 输出 Programming Done / Verify OK；已通过 SWD 检查启动状态，尚未回读全片核对。Pi 免密 SSH 与 Windows 实时预览已验证；同步部署脚本端到端实机仍 **UNVERIFIED**，USB 摄像头存在间歇断连，详见本次预览验收。
详见 [迁移验收](docs/windows_migration.md)、[固件说明](firmware/README.md)、[Pi 说明](PI/README.md)、[V1 协议](docs/uart_v1.md)。
已有 Pi 实现视觉偏差、UART 115200 8N1、HEARTBEAT/TARGET、接收 TARGET_ACK/STATUS、CRC16、重连、valid=0 和 systemd unit。Windows 6 个协议/合成视觉测试通过；C 板V1协议、手/自动切换及红闭合/绿张开/蓝前进1秒已实现并编译，实板收发与动作仍待验证。
旧二维码、相机预览和串口程序保留在 legacy，遗留脚本有旧环境和未定义依赖，不代表全部可运行。历史实机证据见 docs/pi_uart_v1_validation.md，当前硬件须重验。
本次 feature/windows-workspace 基于 feature/pi-uart-v1 的 e122438，含 main 和视觉分支历史；每次任务测试后 Commit/Push 并核对 SHA，不 force push，不自动合并 main。约束见 AGENTS.md。

Windows 免密 SSH 与摄像头预览入口见 [使用说明](docs/windows_preview.md) 和 [本次实测](docs/windows_preview_validation.md)。

STM32 手/自动模式、V1 收发与红色夹爪触发见 [开发验收](docs/stm32_uart_v1_validation.md)。

当前树莓派与C板默认通信改为USB CDC（USB-A→MicroUSB数据线），V1帧不变；旧USART3仅保留历史实现，见[USB CDC说明和接续步骤](docs/usb_cdc.md)。今日树莓派和Windows均未识别到C板USB；用户确认现用线是供电线，计划更换支持数据传输的线后继续。线缆是当前首要排查项，尚未通过换线复测确认根因；双向收发及颜色动作均UNVERIFIED。

独立的[圆台上表面中心实验V1](docs/frustum_top_center_v1.md)已进行真实相机五位置及光照对照；实验工具不替换生产算法。当前上表面定位稳定性未达标，最终候选不足时明确INVALID，绝对定位精度UNVERIFIED。

2026-11-30：源码当前由main选择`ops_nav_gyro_straight_y(0.05f,3000U)`，KEY后等待就绪，沿OPS世界+Y保持HWT101航向运行3秒再停车；改用同参数`ops_nav_gyro_straight_x`可测+X。替代原KEY自动10cm位置保持；尚未构建或烧录，板上仍是原固件。

2026-12-02：已同步用户最新树莓派USB通信接收程序（QR/定位/任务ACK/滤波/任务切换），仅检查编译，实际收发UNVERIFIED；见[同步说明](docs/pi_communication_sync_20261202.md)。未引入包中不完整的视觉运动控制。
