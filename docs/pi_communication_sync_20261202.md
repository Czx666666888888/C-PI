# 树莓派通信代码同步（2026-12-02）

来源：用户提供《树莓派通信代码.zip》。ZIP SHA256：`2125a0f75bc7c5bcd2964d798f66aff5d3604ba7d06b886ebd728a385e2e6f38`。
修改前备份`.local/pi-communication-before-20261202/`，包内容暂存`.local/pi-communication-import-20261202/`。

## 已同步

- pi_link.c/.h：保留原V1帧格式，增加0x06二维码、0x07定位、0x08任务应答；发送0x05任务请求。
- 接收帧仍是A5 5A、版本、类型、序号、小端长度载荷和CRC16；len为1字节，CRC16 CCITT-FALSE。
- 最新目标滤波、序号与过期判断、断线状态、任务ACK等待/超时处理；dx/dy直接使用发送端偏差，不再次计算中心。
- usb_cpi.c/.h：新增USB_CPI_IsConfigured/USB_CPI_TrySend，忙时下一拍重发；重置/挂起/断开统一通知协议层。
- MAIN_Task配置640x480输入范围与包内滤波参数，2ms处理协议与按键；就绪后请求QR任务。
- 原KEY启动门控后，运行期双击KEY按QR→BLOCK→RING→STOP切换；不在中断中解析或发送。
- 树莓派心跳在线时OLED显示完整8行Pi任务/数据界面；离线时继续原OPS/电机诊断。

## 使用入口

调试器写`g_pi_task_request`：0 STOP、1 QR、2 BLOCK、3 RING；MAIN_Task消费后恢复0xff。
查看`g_pi_task_info`确认ACK状态，`g_pi_task_request_accepted`仅表示入队，不表示任务执行成功。
代码中可调用`pi_link_request_task(PI_TASK_BLOCK)`等非阻塞接口。
数据接口：pi_link_get_qr、pi_link_get_localization、pi_link_get_control_target；
观察g_pi_online、g_pi_rx_info、g_pi_filter_info与收发错误计数。
任务STOP仅为树莓派视觉任务请求，不是C板底盘急停接口。

## 合并边界

未整体覆盖包内main/freertos/robot_control_config。包内重新启用BMI088控制、修改遥控轴映射、
禁用KEY定位测试和视觉自动运动等改动均未合入，保留用户当前OPS/底盘逻辑及KEY测试设置。
包中调用ops_nav_visual_auto_poll等视觉运动接口，却未提供实现；本轮只接入通信/任务/数据显示，
不声称已实现视觉自动对准或机器人自主执行BLOCK/RING运动。
USB为树莓派通道，USART1为OPS通道，USART3不启动新接收。HAL/ST USB依赖与本工程一致，未替换。
未改Pi端程序、服务或视觉算法，也未连接树莓派、烧录或触发运动。

## 编译结果

命令：`./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`。
结果：0错误、14条既有警告；Code54980、RO1404、RW1104、ZI38712字节。
日志：`.local/keil-20261202-134305-258.log`。实际USB双向收发、任务切换、OLED显示均UNVERIFIED。
按用户要求未运行离线测试、仿真或实机测试。源码现有独立改动保留；freertos通过增量补丁选择提交。
