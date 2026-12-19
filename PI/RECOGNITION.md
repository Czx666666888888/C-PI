# 树莓派颜色与二维码识别

后台入口是 `main.py --mode combined`，负责采集、识别、更新预览和输出串口结果。
开机后等待主控发送任务码，实时预览和串口心跳保持运行。
也可用 `recognize.py` 手动运行纯视觉模式。
运行环境复用 `/home/pi/opencv_test/.venv/bin/python`；旧工程及 legacy 文件未修改。

## 启动和查看

识别与串口服务 `cpi-vision` 及调试网页 `cpi-preview` 设为开机启动。
树莓派本机浏览器打开 `http://127.0.0.1:8765/`。电脑调试时用 SSH 本地转发。
```bash
systemctl status cpi-vision cpi-preview --no-pager
journalctl -u cpi-vision -f
sudo systemctl stop cpi-vision
```

### 独立物块调试

在树莓派终端运行下面的命令，摄像头就会直接处理物块。打开原来的调试网页，页面显示「物块调试中」，并实时标出物块颜色、顶面中心和相对画面中心的像素偏移。

```bash
sudo systemctl start cpi-block-debug
```

调试服务使用比赛任务 2 的识别流程，运行期间串口关闭。两个服务自动交接摄像头。调试完毕后，用下面的命令恢复比赛模式，等待主控任务码。树莓派下次开机也默认进入比赛模式。

```bash
sudo systemctl start cpi-vision
```

需要在树莓派桌面直接显示识别窗口时，先停止两个识别服务，再手动运行。按 Q 或 Esc 退出，之后可重新启动比赛服务。

```bash
sudo systemctl stop cpi-vision cpi-block-debug
/home/pi/opencv_test/.venv/bin/python /home/pi/cpi-vision/recognize.py --mode block-debug --preview
```

### 其他纯视觉调试

手动运行前先停止服务，避免两个进程争抢摄像头：
```bash
sudo systemctl stop cpi-vision cpi-block-debug
cd /home/pi/cpi-vision
/home/pi/opencv_test/.venv/bin/python recognize.py
```
Ctrl+C 退出。手动调试完成后可用 `sudo systemctl start cpi-vision` 恢复后台运行。

在树莓派图形桌面终端显示预览（普通 SSH 终端不一定具备图形显示环境）：
```bash
/home/pi/opencv_test/.venv/bin/python recognize.py --preview
```
Q 或 Esc 退出。框表示当帧候选物体，Color ID 表示当前主物块的颜色编号。
保存最新识别画面（每秒更新一次，需要 jpg/png 扩展名）：
```bash
/home/pi/opencv_test/.venv/bin/python recognize.py --duration 30 --snapshot artifacts/latest-camera.jpg
```

## 结果

颜色编号：红 Red=1、黄 Yellow=2、蓝 Blue=3、绿 Green=4、黑 Black=5、浅蓝 Light Blue=6。
`selected=(color_id, valid, dx, dy)` 给出当前主物块的顶面中心偏移。`valid=0` 表示没有符合条件的物块，此时四个字段均为 0。
默认 `target_color` 为 `null`，物块任务并行搜索上述六色。比赛默认 `xy_block_tracking=false`。BLOCK 每帧通过 LOCALIZATION 上报所有分类有效的物块，白色和触边黑色除外。坐标相对画面中心 (320,240)，向右、向上为正。C 板先筛选任务颜色，再选离夹爪 (290,260) 最近的一件，最近距离并列时等待。TARGET 仍只上报主目标。
每帧最多 8 件。超出时先保留每种颜色最近的一件，再按距离补满。若截断会漏掉并列最近的候选，则该帧不报该颜色。

单目标 KEY 测试可显式设置 `xy_block_tracking=true`。
单目标模式下，串口 BLOCK 请求开始时优先选画面中心附近的已分类色块，忽略触边的黑色干扰。首帧选中后在附近拟合同色候选，连续 3 帧确认锁定。确认前丢失会重新搜索六色。
锁定后按上帧中心和尺寸匹配，中心距离上限为上一帧长边的 65%（限制在 32–65 像素），长边比例在 0.5–2 之间。没有匹配或多个匹配时仅保留搜索位置，发送无效 TARGET 和空物块列表。新 BLOCK 请求重新选取。相近的同色物块仍可能混淆。
跟踪模式的 LOCALIZATION 最多发布一个物块。比赛需要完整候选列表时将 `xy_block_tracking` 设为 `false` 并重启服务。独立 block-debug、圆环和二维码不启用跟踪。
单色测试可临时使用启动参数 `--target-color Green`，同时限制 `TARGET` 和 `LOCALIZATION` 的物块颜色。二维码和圆环任务不受影响。
物块使用当前帧的测量值，默认参考点为 `(290,260)`，右和上为正，单位为像素。
圆环在原始二值图和 3×3 十字闭运算补线图中分别检验同心轮廓，优先保留原图结果。当帧有效环心直接取整发布，空帧发布零个圆环，不沿用旧坐标。粗加工区 C 板锁定后遇空帧暂停微调，最长保留锁定 150 ms。

二维码默认每个处理帧都检测，连续 2 次内容相同才确认。漏检或内容变化时重新计数。
日志 `QR confirmed: '123+321'` 和周期日志 qr 字段给出原始文本。
不假设二维码一定是数字或某种比赛业务格式；当前一次输出一个解码结果。
UTF-8 文本上限 240 字节，超长结果不发布。识别丢失时清除结果；
相机异常时清空颜色及二维码状态，并自动重新打开相机。
普通终端日志可正确显示中文；OpenCV 预览文字使用内置英文字体，中文可能显示问号。

## 校准

参数位于 `config/default.json`：
- color_detection.hsv：每种颜色的 HSV 上下限列表，H 范围 0..179，S/V 范围 0..255。
  红色使用首尾两段色相。当前浅蓝默认覆盖偏青色范围，真实材料需要现场校准。
- color_detection.roi：[x,y,width,height]，默认整个 640×480 画面。
- color_detection.reference：[x,y]，默认 [290,260]。
- stable_frames、stable_tolerance_px 为兼容旧配置保留，不再用于圆环上报。
- 二维码默认每个处理帧检测一次，连续两次相同即确认并立即发送，之后每 200 ms 刷新。断流清空确认记录。
- 独立扫码相机 058f:5608 使用 640×480 YUYV，失败时释放后依次尝试 30、25、15 fps，间隔最多 200 ms。OpenCV 的 V4L2 等待超时默认设为 2 秒，对该进程内两台相机生效，可通过 OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT 覆盖。
- 独立扫码任务连续 3 次读帧失败后，程序释放相机，核对 by-id 路径及 USB VID/PID，仅将该设备的 authorized 写 0，等待 2 秒再写 1。正常图像会清零失败计数，未解码、打开失败或算法异常不触发重连。每次扫码任务最多尝试 2 次，两次开始时间至少间隔 30 秒。服务用户需能非交互执行 sudo -n /usr/bin/tee 写该设备的 authorized。权限不足会记录错误并继续普通重试。一次完整恢复可能超过 Q 点 5 秒停留时间。

修改配置后重启服务生效。相机固定为 640×480 MJPG，避免参考点与分辨率不匹配。
HSV 是初始阈值，不能将合成色块测试当作比赛材料准确率验收。
阴影、黑色背景和二维码印刷图案仍需要实际样本检查；固定灯光和识别区域会更容易校准。

## 串口规则

本次集成使用 USB CDC：树莓派 USB-A → C 板 MicroUSB 数据线。
USART1 由 OPS9 独占；不使用包内 USART6/GPIO 接线说明，也不把 DBUS 当普通串口。
`config/default.json` 暂保留原有 `/dev/serial0` 配置记录，**不是当前接线的运行配置**。
须先实际确认 CDC 枚举，再用稳定的 `/dev/serial/by-id/...` 路径覆盖 `serial_device`；
未确认前不要启动 combined 服务。不要猜测 ttyACM0。USB 实机双向通信 UNVERIFIED。
安装脚本仅安装 unit，不自动启用或重启服务；本文件的启动命令是待人工验证后使用的示例。
本次合并没有修改远端配置，也没有部署或启动服务。

沿用 V1 帧格式 `A5 5A | 版本 u8=1 | 类型 u8 | 序号 u16 | 载荷长度 u8 | 载荷 | CRC16 u16`。
多字节字段为小端，CRC16/CCITT-FALSE 覆盖帧头到载荷末尾（含 `A5 5A`，不含 CRC 自身）。

| 类型 | 方向 | 载荷 | 周期 |
| --- | --- | --- | --- |
| `0x01 HEARTBEAT` | 树莓派发出 | `uptime_ms:u32` | 500 ms |
| `0x02 TARGET` | 树莓派发出 | `color:u8, valid:u8, dx:i16, dy:i16, age_ms:u16` | 100 ms |
| `0x03 TARGET_ACK` | 主控回传 | `target_seq:u16, result:u8` | 按需 |
| `0x04 STATUS` | 主控回传 | `state:u8, flags:u16, error:u16` | 按需 |
| `0x05 TASK_CONTROL` | 主控发出 | `task_code:u8` | 按需 |
| `0x06 QR_RESULT` | 树莓派发出 | `valid:u8, age_ms:u16`，有效时跟 1 至 240 字节 UTF-8 文本 | 确认立即发送，默认每 200 ms 刷新 |
| `0x07 LOCALIZATION` | 树莓派发出 | 见下方 | 100 ms |
| `0x08 TASK_ACK` | 树莓派回传 | `request_seq:u16, task_code:u8, active_task:u8, status:u8` | 每条有效控制帧立即回包 |

### 主控任务切换

| 任务码 | 作用 | 任务结果帧 |
| --- | --- | --- |
| `0x00` | 结束当前任务，进入空闲 | 停止发送任务结果，心跳继续 |
| `0x01` | 启动二维码识别 | `0x06 QR_RESULT` |
| `0x02` | 启动色块识别 | `0x02 TARGET` 和 `0x07 LOCALIZATION`，`ring_count=0` |
| `0x03` | 启动圆环靶标识别 | `0x07 LOCALIZATION`，`block_count=0` |

`TASK_ACK.status` 的 `0` 表示执行成功，`1` 表示任务码未知，`2` 表示任务被配置禁用。
ACK 中 `request_seq` 对应控制帧的序号，`active_task` 表示实际生效的任务码。新任务替换旧任务，清空旧结果和确认计数。重复发送同一活动任务会再次确认，不会重新计数。
串口断开后回到空闲，重连后主控需重新下发任务。ACK 表示指令已生效。圆环和二维码仍需连续确认，色块的当帧结果从下一次发送周期开始可用。

控制帧示例，序号分别为 1、2、3、4：

```text
启动二维码  A5 5A 01 05 01 00 01 01 E3 D5
启动色块    A5 5A 01 05 02 00 01 02 5C 7E
启动圆环    A5 5A 01 05 03 00 01 03 C9 18
结束任务    A5 5A 01 05 04 00 01 00 87 79
```

### 定位结果

`TARGET` 沿用旧色块参考点 `(290,260)`。
新 `LOCALIZATION` 帧开头是 `age_ms:u16, block_count:u8, ring_count:u8`。
先放 `block_count` 条 `color:u8, dx:i16, dy:i16`，再放 `ring_count` 条 `dx:i16, dy:i16`。
每类最多 8 个。色块列表首位是当前主物块，`TARGET` 有效时对应这一块；圆环默认把离画面中心最近的目标放在首位。
偏移相对画面中心 `(320,240)`，右和上为正，按整数像素发送。
圆块颜色沿用红 1、黄 2、蓝 3、绿 4、黑 5、浅蓝 6，白色为 7，未知为 0。
相机断开或还没读到结果时，两个数量清零，年龄为 `65535`。超过 `max_age_ms` 的结果也清零，默认 500 ms。
主控固件需要解析 `0x07` 才能使用圆块、圆环偏移。只调试原有 `0x01` 至 `0x06` 时，可在配置里加上 `"localization_serial_enabled": false`。

复查命令：
```bash
cd /home/pi/cpi-vision
/home/pi/opencv_test/.venv/bin/python -m unittest discover -s tests -v
/home/pi/opencv_test/.venv/bin/python scripts/mock_uart_test.py
```

修改前备份：`backup-before-vision-qr-20261128-201822.tar.gz`。
原系统服务文件另存于 systemd/cpi-vision.service.before-recognition。
