# 在VS Code开发OPS9

已迁移为VS Code可直接打开的工程。保留当前ARMCC5编译链和既有固件逻辑，使用本机已经安装的STM32CubeIDE for VS Code官方调试扩展、ST-LINK GDB Server和GNU GDB进行ST-Link源码调试。不必启动Keil窗口，也不需要4P串口。原Keil工程仍可使用。

## 打开与编译

打开当前目录的`OPS9.code-workspace`，或项目根目录的`OPS9_固件开发.code-workspace`。工作区只包含这一套固件，不会把全部机械模型和其他旧程序作为源文件加入。

- `Ctrl+Shift+B`：默认构建调试版。
- 菜单“终端 → 运行任务”：可选择“OPS9: 构建成品版”“OPS9: 构建全部固件”“OPS9: 检查VS Code开发环境”。
- 输出仍在`build/debug/ops9_debug.hex`和`build/product/ops9_product.hex`，BIN和AXF也在各自目录。
- 构建由`build.py`直接调用已安装的Keil ARMCC5，不打开Keil、不自动烧录。不要用Code Runner或“运行当前C文件”按钮编译，这是STM32工程，不能当桌面C程序运行。

VS Code的代码导航/补全使用已安装的Arm GNU编译器查询头文件，**实际固件仍由ARMCC5构建**。两个模式都做过GNU语法/头文件检查。`ops_config.h`仍是分辨率、符号、轮径、安装角度及偏置参数入口。

## ST-Link调试

先保持原SWD接线：SWDIO=PA13、SWCLK=PA14、GND共地，按调试器要求连接参考电压。不要把额外电源输出盲目并接。先退出Keil、CubeMonitor等软件的硬件调试会话，避免两个客户端同时占用ST-Link。

按`Ctrl+Shift+D`打开“运行和调试”，有三个配置：

| 配置 | 行为 |
|---|---|
| OPS9 调试版：构建、下载并调试 | F5先构建调试版，再向板子下载，并停在main入口 |
| OPS9 成品版：构建、下载并调试 | 构建并下载成品版，然后调试；一般先用调试版验板 |
| OPS9 调试版：连接已烧录程序（不下载） | 加载本地调试符号并连接，不写Flash、不发复位命令；连接过程可能暂停CPU |

首次建议选第一个，再按F5。到main后再按F5继续运行。添加断点可点击代码左侧行号旁。暂停期间不要转轮；恢复后丢掉的运动无法补算。调试版已配置CPU暂停时冻结IWDG和TIM1/TIM2。

F5会实际下载/影响目标板；本次迁移过程中没有替用户执行F5，没有连接、暂停或烧录目标板。第三个配置必须使用与板上程序匹配的AXF，否则变量地址和源码行可能错误；不确定时用第一个配置重新下载。

ST-Link连接采用SWD、1000kHz，默认软件系统复位，不强制要求额外NRST线；特殊连接失败时可按硬件情况接NRST并调整复位策略。不要自动升级ST-Link固件或擦除整片芯片来解决一般配置错误。

## 看编码器和陀螺仪

在“监视”中添加表达式；ST扩展的“STM32CUBE LIVE WATCH”支持运行中观察，本工程已启用4次/秒采样，但要在面板中自行添加表达式。普通监视主要在暂停时更新，不要把两种面板混淆。

| 表达式 | 内容 |
|---|---|
| `snap.raw[0]` / `snap.raw[1]` | 两轴收到的STEP上升沿总数 |
| `snap.hardware[0]` / `[1]` | 两轴独立硬件计数，应与RAW接近 |
| `(int)snap.count[0]` / `[1]` | 两轴带方向计数；需要int转换才按负数显示 |
| `snap.index[0]` / `[1]` | 两轴INDEX次数 |
| `snap.dir[0]` / `[1]` | 方向电平 |
| `imu.good` | 有效角度帧总数 |
| `pose.x_mm`、`pose.y_mm` | 位置，毫米 |
| `pose.yaw` | 累计航向，弧度 |
| `valid` | 定位数据是否有效 |
| `snap.faults`、`app_fault` | 故障位；具体位定义见原调试说明 |

还可以直接展开`snap`、`pose`、`imu`结构体。若同名静态变量解析有歧义，GDB表达式可用`'main.c'::snap`。不连接IMU也可以看编码器计数；未就绪时`valid=0`属于预期。

静态/低频自动反相器测试原来通过串口`!TEST X/Y`触发，迁移到VS Code不会自动替换其触发方式。无需串口的第一步验板仍是手转编码器并观察RAW/HW/INDEX；不要在没有正确测试接线时认为自动自检FAIL就说明芯片损坏。原详细接线说明保留在`先读_烧录与调试.md`。

## 本机配置与验证范围

`.vscode/tasks.json`定义构建任务；`launch.json`定义STM32官方调试器；`c_cpp_properties.json`定义代码导航；`ops9.tools.json`记录检测到的本机工具路径。没有安装新的扩展或修改VS Code用户级设置。

已验证：

- 本机Python、ARMCC5、GNU GDB、ST-Link GDB Server、CubeProgrammer及GNU头文件查询工具均存在。
- launch属性与已安装的ST官方扩展配置字段一致。
- GDB能直接加载现有ARMCC的AXF，解析`snap`、`pose`、`imu`类型并列出main源码。
- VS Code配置中的两个构建任务均已按实际命令执行成功，生成BIN的SHA256与迁移前一致。
- 调试版、成品版的补全/头文件GNU语法检查均通过。

尚未验证实物ST-Link连接、断点、实际下载或Live Watch刷新。这些需在板子和调试器就绪后，由用户启动F5验证。离线检查不等于已经完成硬件调试。

换电脑或工具包升级后，在本目录运行`python tools/configure_vscode.py`重新探测路径；它只更新本工程的VS Code配置。ARMCC安装位置不同时设置环境变量`KEIL_ARMCC_BIN`。依赖仍是Keil ARMCC5及其有效使用环境，没有将编译器迁移成GCC。

ST官方调试文档：https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/development/debug.html

外部构建工具集成：https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/development/integration_with_external_tools.html
