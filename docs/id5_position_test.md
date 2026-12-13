> 当前默认开启 SG90 单独测试。按一次 KEY 后输出 +80° 指令（2388 μs）并保持，无角度反馈。恢复下文测试前，在 `firmware/Core/Inc/robot_control_config.h` 设置 `CPI_SG90_POSITION_TEST=0`。比赛开关优先。

# ID5 升降教点与单次 KEY 测试

**实机 UNVERIFIED。按 KEY 后 6020 会转向 210°，随后 ID5 自动运动，到位后夹爪闭合，ID5 自动回升到本次软件零点。** 首次空载，断电对准机械标记，确认旋转空间、升降双向余量和线束，避开夹点。下降方向依据旧 Lift 默认映射，尚未实测。丝杠导程未知，不推算毫米。

1. 在 `firmware/Core/Inc/robot_control_config.h` 保持 `CPI_ID5_POSITION_TEST=1`、`CPI_ID6_POSITION_TEST=0`、`CPI_COMPETITION_ENABLE=0`。驱动 6020、ID5 和 SG90 夹爪，无需 Pi 或 OPS 数据。两个单轴开关都置 0 可恢复底盘 XY。
2. 在 `firmware/Core/Inc/id5_teach.h` 调整 `CPI_ID5_TARGET_DEG`。初值 −720°，dir=1，反向用正角。往返速度上限 `CPI_ID5_TEST_RPM` 为 1000 RPM，实际峰值受行程和加减速限制，加减速 `CPI_ID5_TEST_ACC_RPMPS` 为 100 RPM/s。大角度测试需留够 `CPI_ID5_MOVE_TIMEOUT_MS`，当前 10 秒。比赛沿用原独立速度和超时。
3. 从根目录运行 `./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe`。由用户烧录。按一次 KEY，夹爪先张开，观察 GM 到 210° 并保持 200 ms。ID5 静止使能后再稳定 200 ms 取零，发一次相对命令。位置误差 ≤2° 且速度绝对值 ≤2 RPM 持续 200 ms 后进入 GRIP 并发一次闭爪命令。比赛夹爪等待时间未填时，测试使用 `robot_control_config.h` 的 `CPI_ID5_GRIP_WAIT_MS`（500 ms）。此后用新反馈计算回程位移，进入 RETURN，回到起始位置稳定 200 ms 后进入 HOLD，保持闭爪。到位前故障不闭爪，回升故障锁定，复位后重新对标。SG90 没有夹紧反馈，等待结束后即使未夹住也会回升。
4. OLED 的 PICK 是闭爪时锁定的相对角度。ZERO 为起点，POS 为驱动器角度，REL 为 POS 减 ZERO。最终应见 CMD2、PICK 约 −720°、REL 约 0°。每次从同一收拢标记重新测试，将实际合适的带符号 PICK 填入下表。测试不会自动改写比赛数据。

夹爪共用比赛配置，张开 0°，闭合命令 −120°。未测更小脉宽，`firmware/Core/Inc/sg90_pulse.h` 保留 500 μs 下限。−90° 至 −120° 输出相同，不能据此认定实际行程增加。需核对舵盘安装和可用端点。

| 同一头文件中的参数 | 填写内容 |
|---|---|
| ID5_SAFE_REL | 携物收回与旋转高度 |
| ID5_RAW_REL | 转盘取料 |
| ID5_CAR_REL | A/B/C 共用取放 |
| ID5_GROUND_REL | 粗加工取放、暂存底层 |
| ID5_STACK_REL | 同色底件上的叠放 |

比赛在首次 ARM_HOME 使能后检查静止 200 ms，锁定当次编码器读数为软件零点。无需填写 ZERO。五个 REL 均相对同一机械标记，不能逐段累加。扫码和收拢都用 REL 0。比赛中不重新取零。取零时漂移或转速超限会中止，驱动器重启后须重新对标再开始。保留未测项为 ID5_UNSET。当前 6020 始终保持 210°，车槽教点还须在实际车槽角度验证。

故障后保留整屏。ERR1 调试停止，2 CAN 或驱动拒绝，3 初始反馈超时，4 取零不稳，5 反馈中断，6 运动超时，7 保持偏差，8 6020 保持失败，9 参数无效。故障请求停止 ID5 并锁定，CAN 断线时无法保证停止帧送达。模拟检查用 `python tools/test_id6.py`，覆盖 ID5 和 ID6。
