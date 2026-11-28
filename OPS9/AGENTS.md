# OPS9 独立固件

- 本目录目标是 STM32F103C8T6，区别于仓库根目录的 DJI C 板 STM32F407。
- 首先阅读 README.md、docs/live_watch_20261128.md 和固件内的实机调试记录。
- 保持 debug/product 两套程序和原 OPS9 14 字节协议。
- 编码器为 STEP/DIR/INDEX，上升沿 x1，1024 计数/圈；不是 AB 四倍频。
- 当前安装：X编码器测左右、Y编码器测前后；前进+Y、右移-X、逆时针yaw增大。旧mode2不再是默认配置。
- 保持 USART1 PB6/PB7 IMU 和 USART2 PA2/PA3 对外串口的分工。
- HEX 下载、AXF 符号；不得回退为 GDB 直接下载 ARMCC AXF。
- 调整工具或监视项不得顺带修改定位算法、引脚或机械模型。
- 不自动烧录、连接或暂停目标板；按用户当次授权操作硬件。
- 修改前保留可回退版本。区分离线检查、仿真和实机，未实测标记 UNVERIFIED。
- 不提交 build/output、二进制、日志、缓存或 VS Code 私有状态数据库。
