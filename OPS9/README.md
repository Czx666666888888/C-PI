# OPS9 定位固件

从 `D:\25物流车\OPS9\firmware\ops9_sdi_20261125` 纳入 C-PI 的独立 STM32F103C8T6 工程。
它不是 DJI C 板固件，原目录保留；本目录不包含 PCB、机械模型或编译产物。

打开 `OPS9_固件开发.code-workspace`。固件、两版构建入口及历史实机记录位于
`firmware/ops9_sdi_20261125/`。两版共用定位核心，通过 `OPS_DEBUG` 区分。

在固件目录运行：

```powershell
python tools/configure_vscode.py
python build.py debug product
python tools/verify_vscode.py
```

第一条按本机路径生成 VS Code 配置；实际构建仍使用 ARMCC5。构建不烧录。
下载必须使用 HEX，AXF 仅作调试符号；不要使用普通 C 文件 Compile & Run。

实时监视离线面板修复见 [修复记录](docs/live_watch_20261128.md)。
原实机记录只证明记录中的观察结果；双轴高速、安装方向和定位精度仍待实测。

2026-11-28 用户确认了现安装方向：X编码器横向、Y编码器前后；前进+Y、右移-X、
逆时针yaw增大。当前默认配置已同步，C8T6 product向C板原遥控4P USART1发送定位。
官方SDK接入、C板调试目标和验收边界见 [定位闭环接入](../docs/ops9_navigation.md)。
