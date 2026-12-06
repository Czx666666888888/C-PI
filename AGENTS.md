# AGENTS.md — C-PI

## 项目
DJI C 板 STM32F407 是实时运动控制下位机；树莓派是负责视觉识别、定位矫正与任务规划的上位机。2027 智能搬运竞赛。

## 开发规则
1. 阅读 README、docs/code_audit.md 和 docs/rules_summary.md 后才开始修改代码。
2. 保留已可运行的底盘逻辑。未经授权不改电机参数、外设引脚、CubeMX 配置，不做大规模重构。
3. 当前用户已暂停遥控，授权原4P USART1接收OPS9（115200 8N1）；CRSF不得同时接入。Pi仍用USB CDC，USART3/DBUS不得当普通TTL串口。
4. 当前StartTask04统一处理OPS9目标和chassis_set_target(vx,vy,wz)，不得另起线程抢写。历史CRSF/颜色底盘分支仅在CPI_OPS_NAV_ENABLE=0时启用。
5. 通信应设计清楚长度、序号、单位、坐标系、CRC、超时。断线要让自主运动停止。
6. 树莓派负责视觉与任务调度；C 板负责实时电机闭环。
7. 只做当前任务必要的测试，避免无关审查；但通信帧检验和超时停车不可省。
8. 实机未验证时必须标记 UNVERIFIED。不得声称没有运行的测试通过。
9. 提交说明必须包含修改文件、运行的验证命令、结果和遗留问题。

## 协作
用户确定目标；ChatGPT 分析设计及验收；Codex 在功能分支实施并 Push；ChatGPT 复核代码和结果。

## Windows 长期工作流
- Windows 开发和 Git；Pi 运行视觉、UART、systemd。代码统一 PI/，远端 /home/pi/cpi-vision，保留 /home/pi/opencv_test。
- 每次任务结束检查 diff、运行相关测试、仅 add 任务文件、commit、push 对应功能分支，并 ls-remote 核对 SHA。用户已长期授权 Push，无需再次确认；失败必须报告。禁止 force push，不直接合并未经测试的 main。
- main 为稳定基线；feature/pi-source-migration 为历史视觉迁移；feature/pi-uart-v1 为 Pi V1；feature/stm32-uart-v1 为后续固件通信；本次 feature/windows-workspace 基于最新 Pi 成果。
- 不覆盖未提交修改；禁止 reset --hard、git clean -fd。目录整理须核查工程相对路径。DJI C board(1)/ 是保留原件，不作开发入口。
- Keil 入口 firmware/MDK-ARM/DJI C board.uvprojx；使用 tools/build_firmware.ps1。不擅自更换 HAL、FreeRTOS、Pack、编译器或迁移 GCC；禁止伪造编译成功。
- 不提交 .o/.axf/.hex、日志、缓存或密钥。本地输出保留；烧录会驱动电机的固件须另获用户确认。
- tools/deploy_pi.ps1 和 pull_pi.ps1 默认预检查，-Apply 才写入；哈希冲突人工合并，不覆盖独立修改，不自动重启服务。
- V1 以 docs/uart_v1.md 和 PI/communication/protocol.py 为准，本阶段不实现旧草案 HELLO/SET_VELOCITY。
- 夹爪参考点 (290,260)，dx=cx-290、dy=260-cy；get_color_blocks_positions 已返回偏差，禁止再次计算。不擅改视觉算法。当前授权自动颜色动作仅限：红色夹爪闭合、绿色张开、蓝色固定0.25m/s前进最多1秒；目标失效/变色停车，手动优先，不用dx/dy导航。
- 本轮USART1由OPS9独占，CRSF暂停；USART3回调独立保留。调试目标仅经g_ops_goal明确下发，上电静止、失联取消目标；恢复通信不自动续跑。
- OPS9当前坐标（2026-12-06用户重新定义）：PCB X编码器前后、Y编码器横向；零航向前进+X、右移+Y、逆时针yaw增大。两端统一，不能恢复旧默认交叉映射。
- 用户报告旧底盘前后反向，本轮仅对纵向正/逆解成对应用CHASSIS_FORWARD_AXIS_SIGN=-1，ID和横移/自转映射不重排。任务前进10cm用ops_nav_forward(0.10f)或相对调试command=5，只调用/提交一次并等待到位。

- 用户已授权当前KEY单次运动测试：CPI_OPS_KEY_Y10CM_TEST=1时，原PA0启动门控后最多等待5秒，底盘ready且OPS连续有效200ms/两帧更新后提交绝对X=0、Y=0.10m。每次复位仅提交一个目标；用户已改为持续位置/航向保持，到位后轻推偏离会修正，失联/故障解除保持且不自动恢复，首次到位及每轮纠偏有10秒超时。不要把此测试模式误当长期上电静止的成品配置。

## 当前物理通信
- 用户已选择树莓派USB-A主机口连接C板MicroUSB，默认USB CDC承载原V1。不要按旧USART3表把Pi接标准C板DBUS（其RX经过反相）。
- MAIN_Task不同时启动USART3 RX和USB输入，避免混帧。USB占PA11/PA12，48MHz来自PLLQ7，CPU/APB与SG90 PWM参数不变。
- USB实际枚举/双向收发未验证前标UNVERIFIED；烧录需用户确认。原相机服务配置仍是serial0，只有确认CDC稳定设备路径后再协调服务配置，不能盲写ttyACM0并声称连通。
