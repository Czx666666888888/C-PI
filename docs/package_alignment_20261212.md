# 与初版V1.0视觉X对位包的重新核对（2026-12-12）

## 结论及边界

**本地Pi识别/任务程序和C板通信指令已对齐该包；C板整套控制逻辑没有原样覆盖。**
保留OPS、6020位置保持、当前XY联合测试等用户要求，并按最新实际接线使用UART6。
树莓派开机实际运行的文件、串口收发和部署版本仍未验证；本地一致不能代替实机部署核对。
本轮没有成功读取远端Pi日志，不能据E4断言它一定是旧程序。

用户再次提供的压缩包与此前合入的是同一份内容，SHA-256：
`4641f1fab894370a96b29feb909a3f9195a9be43d97b64694f5aa1ea015be093`。
包内说明只作资料，不执行其部署、接线修改、烧录或服务命令。

## Pi文件检查

- `PI/main.py`与包内`cpi-vision/main.py`逐字相同（仅忽略换行/BOM）。
- 8个视觉运行模块、`recognize.py`、默认配置、3个systemd服务、2个脚本，共15个运行文件同样一致。
- `PI/communication/protocol.py`仅多一行二维码帧长度3..243的前置检查，
  防止异常QR帧头阻塞解析；任务码、ACK、CRC和有效帧格式均不变。
- 两个测试文件有适配/补测差异，不是识别或通信运行协议差异。
- 原legacy目录与独立frustum实验保留，不冒充包内新增算法。

## C板与Pi的指令契约

| 内容 | 包内Pi/C板 | 当前本地工程 |
|---|---|---|
| 帧头/版本 | A5 5A / 1 | 一致 |
| 序号、长度、CRC | u16LE序号、u8载荷长、CRC16/CCITT-FALSE，CRC按u16LE | 一致 |
| HEARTBEAT | type0x01，4字节 | 一致 |
| TASK_CONTROL | C板→Pi，type0x05，1字节任务码 | 一致 |
| TASK_ACK | Pi→C板，type0x08，5字节 | 一致 |
| ACK载荷 | 请求序号u16LE、请求任务u8、实际任务u8、statusu8 | 一致 |
| 任务码 | 0停止、1二维码、2物块、3圆环 | 一致 |
| ACK status | 0成功、1未知任务、2任务被禁用 | 一致 |
| TARGET | type0x02，8字节 | 一致 |
| QR_RESULT | type0x06，valid/age/UTF-8文本 | 一致 |
| LOCALIZATION | type0x07，age/两类数量/多目标列表 | 一致 |
| 确认时限 | C板TASK_ACK等待1500ms | 与包内C板一致，未单方面缩短 |
| 相机偏差 | 参考点(290,260)，dx=cx-290，dy=260-cy | 一致，没有二次计算 |
| UART | USART6、115200 8N1，PG14 TX/PG9 RX | 已按用户最新接线对齐 |

当前UART6回传使用独立缓冲的非阻塞IT发送，保证上次发送期间不覆盖在途数据，
保留USB为可选后端并隔离非选定后端输入/断开事件。实现细节与包内不同，线上指令相同。

C板有意保留的差异：包内OPS关闭/旧坐标映射没有覆盖当前OPS1和用户确认的坐标系；
机械臂自动全流程没有直接导入；现有6020/OPS全流程保留但当前由XY测试开关关闭。
ID6视觉Y、6020的210°保持、可调行程是本轮需求新增，并非声称来自该视觉X原包。

## 实际字节往返验证

新增`tools/check_package_alignment.py`，输入该zip路径即可复查。
它先校验上述固定SHA，仅运行已检查的纯协议模块和单独提取的SerialTasks类，
不运行相机、服务、安装脚本或包内C固件。

主机C fixture编译的是**当前真实pi_link.c、pi_uart6.c及实际USART回调**，
使用UART HAL替身。C板发出的TASK_CONTROL通过二进制管道交给包内Pi Parser；
包内SerialTasks处理任务，包内encode生成TASK_ACK；再送回当前C板接收/解析代码。

```powershell
python tools/check_package_alignment.py '<初版_V1.0_视觉X对位.zip的完整路径>'
python -m unittest discover -s PI/tests
```

结果：

- Pi main及15个运行文件一致检查通过。
- 14组载荷/线上帧对比通过，包括4种TASK_CONTROL和4种TASK_ACK。
- 任务0/1/2/3四组往返均通过，当前C板均接受ACK并进入相应ACTIVE任务。
- Pi测试41项通过，属于主机/合成输入检查，不代表真实相机或串口连通。
- 首轮往返fixture在Windows文本管道上阻塞，已改为显式二进制管道并加10秒子进程超时，重跑通过。

这验证当前软件与包内任务协议互认，不是实机端到端验收。没有修改生产固件、放宽ACK检查或再次烧录。

## 对当前XY7/E4的判断

E4来自任务确认失败/超时/会话中断，不表示已经开始Y运动；后续STOP也可能显示Y状态4。
当前软件与包内Pi能互认，所以E4不能仅凭现象认定为任务码或CRC约定不同。

接下来需要核对的是实际运行链路：

1. Pi开机进程是否确实运行这份main.py/protocol.py，日志是否出现`task command=2 active=2 status=0`。
2. C板收到Pi心跳，只证明Pi→C板这一路可用；还需验证C板TX(PG14)→Pi RX的回程数据。
3. 任务ACK是否被拒、是否超过1500ms、是否发生UART会话中断，要以Pi日志和C板任务状态区分。

树莓派远端文件、GPIO UART设备路径、双向收发及实际运动仍 **UNVERIFIED**。
