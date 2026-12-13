> 当前默认开启 SG90 单独测试。按一次 KEY 后输出 +80° 指令（2388 μs）并保持，无角度反馈。恢复下文测试前，在 `firmware/Core/Inc/robot_control_config.h` 设置 `CPI_SG90_POSITION_TEST=0`。比赛开关优先。

# KEY 单次 ID6 位置测试

**实机 UNVERIFIED。每次复位后按一次 KEY 都会重新取零并执行整段位移。** 每次测试前断电对准机构标记，核对正向两圈的伸缩空间和线束余量，保持人员远离齿轮齿条。软件无法判断机械标记是否对齐。此模式不依赖 Pi 或 OPS，不给底盘、ID5、6020、夹爪下发动作。

1. 在 `firmware/Core/Inc/robot_control_config.h` 保持 `CPI_COMPETITION_ENABLE=0`、`CPI_ID5_POSITION_TEST=0`、`CPI_ID6_POSITION_TEST=1`。目标 `CPI_ID6_TARGET_DEG=720.0f` 是相对软件零点的电机角度。正向沿用 dir=0，速度上限 20 RPM，加减速 100 RPM/s。
2. 在工程根目录执行 `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`。由用户烧录，按原 KEY 一次。无需修改调试变量。
3. OLED 显示 WAIT → ENABLE → MOVE → HOLD。启动时速度绝对值须 ≤2 RPM。使能后观察 200 ms，位置相对使能前漂移须 ≤2°。用最新稳定位置建立 ZERO，保留驱动器原始计数，仅发送一次相对位移 GOAL。REL = POS − ZERO。相对位移误差 ≤2° 且速度绝对值 ≤2 RPM 连续满足 200 ms 后显示 HOLD，继续读取反馈，无重复运动命令，无自动回零。若 ZERO 为 −242.3°，则 REL 达到 +720° 时 POS 为 +477.7°。
4. FAULT 时看 ERR。1 为调试停止 `g_id6_stop=1`，2 为 CAN 发送或反馈异常，3 为等待初始反馈超时，4 为起始位置或速度异常，5 为运动或保持期间反馈间断，6 为 10 秒运动超时，7 为保持偏差或速度超限。故障请求停止并锁定。断开 CAN 时不能保证停止指令送达。排查后断电对标再上电，不能只复位 C 板重新定义零点。
5. 保持比赛开关 0，将 `CPI_ID6_POSITION_TEST` 改为 0 并重新构建即可恢复原 XY。比赛开关 1 时会强制关闭单轴测试。

## ERR4 现场读屏

故障后保留触发时的读数。第一行 `WAIT>FAULT` 表示使能前，`ENABLE>FAULT` 表示已请求使能、尚未发位置命令。第二行 `ENABLE POS DRIFT` 表示使能后位置变化超过 2°，`START RPM HIGH` 表示转速绝对值超过 2 RPM。初始角度偏离驱动器零点不再触发 ERR4。

第三、四行显示带符号的 POS 和 RPM，缺反馈显示 --。CMD 只统计位置指令调用，RX 只统计有效位置帧。ERR4 时末三行显示阈值和两帧十六进制数据，36 为位置，35 为转速。请拍完整屏幕，便于核对解码与实际零位。此页不清零、不重试。

软件验证用 `python tools/test_id6.py`，模拟 CAN 回包，检查实际 X_V2 编码、故障显示和启动互斥。实物伸缩方向、行程、反馈和持续保持均待现场核对。
