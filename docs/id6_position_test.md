# KEY 单次 ID6 位置测试

**UNVERIFIED。启动检查通过后，按 KEY 的这次测试会自动运动。** 驱动器以上电位置为零。断电对准机构标记，按实际编译目标核对伸缩空间和线束余量，保持人员远离齿轮齿条。不能用零读数判断机械标记是否对齐。此模式不依赖 Pi 或 OPS，不给底盘、ID5、6020、夹爪下发动作。

1. 在 `firmware/Core/Inc/robot_control_config.h` 保持 `CPI_COMPETITION_ENABLE=0`、`CPI_ID6_POSITION_TEST=1`。目标 `CPI_ID6_TARGET_DEG=360.0f` 是带符号的电机角度。正向沿用 dir=0，速度上限 20 RPM，加减速 100 RPM/s。
2. 在工程根目录执行 `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`。由用户烧录，按原 KEY 一次。无需修改调试变量。
3. OLED 显示 WAIT → ENABLE → MOVE → HOLD。检查 POS、RPM 和 CMD。启动读数须在零位 ±2° 内、速度绝对值不超过 2 RPM。使能后等新反馈，按目标减实测位置下发一次 X_V2 梯形位置命令。位置误差 ≤2° 且速度绝对值 ≤2 RPM 连续满足 200 ms 后显示 HOLD。驱动器保持使能，仅继续读反馈，无重复运动命令，无自动回零。
4. FAULT 时看 ERR。1 为调试停止 `g_id6_stop=1`，2 为 CAN 发送或反馈异常，3 为等待初始反馈超时，4 为起始位置或速度异常，5 为运动或保持期间反馈间断，6 为 10 秒运动超时，7 为保持偏差或速度超限。故障请求停止并锁定。断开 CAN 时不能保证停止指令送达。排查后断电对标再上电，不能只复位 C 板重新定义零点。
5. 保持比赛开关 0，将 `CPI_ID6_POSITION_TEST` 改为 0 并重新构建即可恢复原 XY。比赛开关 1 时会强制关闭单轴测试。

## ERR4 现场读屏

故障后保留触发时的读数。第一行 `WAIT>FAULT` 表示使能前，`ENABLE>FAULT` 表示已请求使能、尚未发位置命令。第二行 `START POS HIGH` 表示角度绝对值超过 2°，`START RPM HIGH` 表示转速绝对值超过 2 RPM，`START POS+RPM HIGH` 表示两项都超限。

第三、四行显示带符号的 POS 和 RPM，缺反馈显示 --。CMD 只统计位置指令调用，RX 只统计有效位置帧。ERR4 时末三行显示阈值和两帧十六进制数据，36 为位置，35 为转速。请拍完整屏幕，便于核对解码与实际零位。此页不清零、不重试。

软件验证用 `python tools/test_id6.py`，模拟 CAN 回包，检查实际 X_V2 编码、故障显示和启动互斥。实物伸缩方向、行程、反馈和持续保持均待现场核对。
