# Pi运行目录回收与通信观察（2026-12-12）

用户明确选择以树莓派当前实际运行目录为来源，回收到`codex/pi-communication-sync`。
来源为`pi@192.168.123.50:/home/pi/cpi-vision`，不是把Windows当前C板分支部署到Pi。
在独立Git工作树回收，原`D:/26C-PI`的`codex/s2-preliminary`及未提交演示文件保留。

回收40个规范源码、配置、依赖、服务定义、测试及文档文件，逐字节SHA-256核对一致，
清单见`pi_live_recovery_20261212.sha256`。其中与分支有差异的文件以Pi快照为准，
分支中独有的实验文件保留；远端备份tar包、.bak、隐藏备份目录和相机图像未纳入版本控制。
本次没有修改视觉算法、控制协议或Pi串口设置，没有重启服务、改启动配置或发送C板运动指令。

## 运行观察

- `cpi-vision.service`为active，PID635，观察结束时NRestarts=0。
- 入口为`/home/pi/opencv_test/.venv/bin/python -u /home/pi/cpi-vision/main.py --mode combined`。
- 实际打开`/dev/serial0 -> /dev/ttyS0`，115200/8N1，GPIO14=TXD1、GPIO15=RXD1。
- 内核启动参数没有UART控制台，serial-getty@serial0/ttyAMA0/ttyS0均inactive。
- 相机服务持续更新，观察日志约21FPS。Pi先处于task0待命，发送HEARTBEAT；没有任务请求时不发布视觉定位。
- 初始日志RX=0。用户说明当时尚未接C板调试；后来收到连续真实STATUS帧：
  `state=0 flags=1 error=0`，接收计数从263增至303，`crc_or_header_errors=0`。
  按当前V1的STATUS定义，flags bit0=1表示C板已看到Pi心跳；Pi同时已解析C板状态帧。
- 硬件UART计数观察值tx6929/rx3766。此数为驱动字节累计，不能当作任务ACK成功次数。
- 观察期间尚未见`task command=2`日志；真实视觉任务ACK及XY运动仍UNVERIFIED。
  Windows当前C板默认ID6单轴测试会关闭XY入口、不自动请求Pi任务；实际烧录版本需用户确认。
- Pi主程序及配置的修改时间晚于服务启动时间，但两次读取内容与回收快照相同。
  未重启服务来强制加载；磁盘源码回收不等同于验证进程内存中的每个模块版本。
- Pi系统时钟显示2026-11-30；本报告日期按用户电脑2026-12-12记录，本轮没有校时。

## 验证

- Windows隔离分支：`$env:PYTHONPATH=(Resolve-Path PI).Path; python -m unittest discover -s PI/tests -v`，39项通过。
  含分支保留的5项frustum实验测试；这些实验文件不在Pi本次回收40文件清单内。
- Pi真实虚拟环境：`cd /home/pi/cpi-vision && PYTHONPATH=. /home/pi/opencv_test/.venv/bin/python -m unittest discover -s tests -v`，34项通过。
- Pi：`/home/pi/opencv_test/.venv/bin/python scripts/mock_uart_test.py`，
  Idle、QR、blocks、rings、stop、任务ACK和重连通过。使用Linux PTY与simulate子进程，未占用实机ttyS0。
- 服务、GPIO、内核参数、串口计数及journal均为只读观察；未编译或烧录C板。

本分支固件目录保留其原历史，未合入Windows当前C板固件；本提交的更新范围为PI及本报告。
双向心跳/状态帧有实机证据，视觉任务握手、识别精度和机构运动仍UNVERIFIED。
