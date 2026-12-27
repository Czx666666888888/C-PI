# OPS9 Windows 定位调试台 V1

入口：`tools/ops_monitor/app.py`。本次基于实际当前分支 `codex/s2-preliminary` 创建 `feature/ops-debug-ui`，没有沿用早期聊天中的STM32/视觉实验分支。现有未提交固件、比赛文档等修改全部保留，不纳入本工具提交。

## 启动

本机已经验证 Python、Tk 8.6、pyserial 3.5 可用。无需启动树莓派或Keil。

```powershell
python tools/ops_monitor/app.py
python tools/ops_monitor/app.py --demo
# 或
./tools/start_ops_monitor.ps1
./tools/start_ops_monitor.ps1 -Demo
```

也可双击 `tools/ops_monitor/start.cmd`；启动时没有数据，必须手动选择端口、格式并点击连接。工具不会自动连接串口、自动重连、下载固件、暂停CPU或发送任何设备指令。

其他电脑需要Python自带Tk支持；缺少串口依赖时用该Python环境运行 `python -m pip install pyserial`。演示模式不需要pyserial；源码版依赖Python，本次未打包独立EXE。

## 数据来源与接线

首版直接观察OPS9的对外USART2数据，不把C板的USB/Pi协议当作OPS原始输出，也不能接到HWT101的IMU串口。当前用户定义以根AGENTS及ops_config为准：PCB X测前后、Y测横向；零航向前进+X、右移+Y，逆时针yaw增大。OPS9目录的较早轴定义不是本工具的依据。

使用3.3V TTL逻辑的USB转串口模块：

| OPS9 对外4P（STM32接口） | USB转TTL |
|---|---|
| Pin3 TX / C8T6 PA2 | RX |
| Pin2 GND | GND |
| Pin4 RX / C8T6 PA3 | 不接，软件仅接收 |
| Pin1 +5V | 不接，保留OPS原有供电 |

按PCB Pin1和丝印辨认，不按线色猜。若OPS TX已接C板USART1，可以只旁接转串口的RX和GND观察同一TX；不要把转串口TX并到任何已有发送线上。观察软件不等于给底盘下发停止指令，接在现有运动系统时仍由原系统控制运动。不要为本工具切换OPS设备模式或复位原点而影响导航。

本次没有连接真实OPS串口或做上述接线。接线、电气负载及实时定位方向实测均UNVERIFIED。软件的COM选择框只是枚举端口，不证明该端口是OPS；请明确选择，端口被其他软件占用时会报错而非抢占。

## 两种接收格式

### binary（默认）

与现有 `OPS9/firmware/ops9_sdi_20261125/ops_core.c::ops_packet()` 及 `tools/serial_monitor.py` 一致：

```text
5C | x float32 LE（m） | y float32 LE（m） | yaw float32 LE（rad） | CRC8
```

总长14字节。CRC初始FF，反射多项式8C，覆盖前13字节；逐字节查找帧头、检验CRC、拒绝NaN/Inf，坏帧后恢复同步。这里不是Pi的A5 5A V1协议。

二进制仅携带位置与航向，没有设备VALID、IMU状态、编码器计数或故障位。因此“正在接收”只说明校验通过且数据新鲜，这些设备诊断显示“未提供”，不伪装正常，也不把无数据归因于某个具体传感器。设备在失效时可能停止发帧，界面只会显示超时。

### text

接收现有固件 `main.c::report()` 的 `t=... X S/D/I=... ... POS_mm=x,y YAW_deg=...` 完整文本行。可额外显示设备VALID、IMU OK/WAIT、故障位、IMU good/bad、两串口错误、TX丢弃、两轴有符号计数、RAW、HW、INDEX。

界面中选择text只改变电脑解析器，不发送!TEXT、不改变设备模式。设备须已经输出此格式；product通常是binary，debug通常是text，以实际固件为准。其他提示行/损坏行计解析错误，不当作定位报文。文本没有线上CRC，界面只能校验语法、字段及有限数值，不能提供与binary相同的传输完整性保证。

## 界面与数据语义

- X/Y卡片显示mm，yaw显示累计度数；解析及CSV保留设备原始米/弧度。不会自动包裹累计航向成±180度。
- 地图：+X向上、+Y向右，箭头按物理逆时针正航向绘制，轨迹自动量程并标注网格毫米数。
- 链路状态区分未连接、等待有效报文、正在接收、超时、设备报告故障及定位无效。500ms电脑端未收到可解析报文即显示超时，保留末次数值并继续显示数据年龄。此门限用于界面，与C板150ms运动失联门限无关，不承担运动控制或停车职责。
- 报文频率由最近2秒电脑接收时间估算，不是MCU内部积分频率、硬件时间戳或端到端延迟。缓冲成批到达会影响估计。
- 图表显示最近10秒原始X/Y/yaw，各曲线独立量程。地图和曲线在超过500ms的采样空隙断开，地图不绘制已明确VALID=0/故障的数据。
- “显示XY归零”只平移本界面的数值/地图；航向保持原值，设备原点不变。曲线和CSV仍显示/保存设备原始坐标；“恢复显示坐标”取消平移。
- “清空轨迹”清空当前保留的历史数据，不复位设备或计数器。最多保留最近10000条记录，CSV只导出这些记录，不是无限期完整日志。
- 接收线程不操作Tk控件，主线程20Hz刷新；队列有界，拥堵时丢最旧UI事件并显示计数，串口解析总帧数与保留历史条数可能不同。不是硬件丢帧统计。
- 显式断开/串口错误后不会自动重连；下一次连接或开启演示会建立新会话并清空历史。
- 演示为合成轨迹，经同一二进制解析器，界面明确标【演示】。断开演示后导出也保留demo来源，不能冒充实测。
- 仅点击“导出当前会话CSV”并选择文件时才保存数据；默认不保存CSV、照片或其他采集文件。导出的device_valid空白表示报文未提供，不是0或1。导出不受显示XY归零影响。

## 验证与交付边界

```powershell
python -m unittest discover -s tools/ops_monitor -p 'test_*.py' -v
python tools/ops_monitor/app.py --help
python tools/ops_monitor/app.py --demo --smoke-seconds 3
```

10项软件测试PASS：现有CRC实现互操作、分片/连续帧、噪声/坏CRC/非有限浮点恢复、文本单位与有符号编码器、无效状态、过长噪声缓冲、等待/超时/故障/断开状态、当前轴定义；另以串口替身驱动实际接收线程，验证不调用write、拔线异常及关闭；手动导出路径替身验证来源与设备单位保留。串口替身测试不等于真实USB转TTL联调。

Windows Tk实际演示运行与窗口视觉检查PASS；尚未连接真实OPS设备，实时定位与诊断实测UNVERIFIED。未修改OPS/C板固件、引脚、导航目标或运动控制，没有烧录或部署Pi。下一步用户接好只读数据线、明确选择COM与binary/text后，静止/前推/右移/逆时针转动检查界面坐标和轨迹，再断开数据线验证超时。不要仅凭演示轨迹判断硬件通过。

本次文件：tools/ops_monitor下的程序、解析器、测试及启动器，tools/start_ops_monitor.ps1、本文档与README链接。提交前检查相关diff及diff --check，只提交这些文件。原工作区比赛固件/文档/演示文件与未跟踪压缩包等保持原状。
