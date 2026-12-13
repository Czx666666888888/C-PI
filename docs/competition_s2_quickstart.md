> 当前默认开启 SG90 单独测试。按一次 KEY 后输出 +80° 指令（2388 μs）并保持，无角度反馈。恢复下文测试前，在 `firmware/Core/Inc/robot_control_config.h` 设置 `CPI_SG90_POSITION_TEST=0`。比赛开关优先。

# 启停区2初赛：一页操作说明

**UNVERIFIED。比赛代码已接入，但实车配置未完成，不能直接当作已验收的整场固件。**

每次驱动器上电前，ID5 和 ID6 都要对准机械标记。ID5 在首次 ARM_HOME 静止后自动记录软件零点，ID6 起点须为 0°，程序无法识别标记。驱动器重启后停止本轮并重新对标上电。

赛前在 `firmware/Core/Src/competition_config.c` 装载一次教点：场地→OPS转换、起始/扫码及各工位车头航向、原料实际Y、灰道/启停区合法矩形、车身相对OPS参考点的四向包络；填写剩余6个公共位置角（ID5 五个高度填在 `firmware/Core/Inc/id5_teach.h`、ID6车槽伸距）、夹爪稳定时间、12个物料复核窗口、2个目标选择窗口及裁判确认限时。车槽A/B/C为0°/30°/60°，其余保持210°。夹爪张开 0°、闭合命令 −120°，脉宽下限 500 μs，实际夹紧待验证。按[教点与验收表](competition_s2_teaching.md)核对完成后才置 `verified=1`。相机看不到夹爪持物或不能区分底件/叠层时，无法确认真实全程，应保持阻断。

每批首次到 W、N 都先收臂空爪观察，到槽后再空爪复核，确认后才取车槽货。第二批 N 看第一批同色底件。请验证收拢姿态和持物姿态都有视野。中心观察超时报 0x75002，到槽观察超时报 0x75003。

外部工位从 ID6 标记零点开始 XY 对齐。原料与重抓跟踪实物，粗加工放置和暂存底层跟踪目标环，叠放跟踪同色底件。C/T 三环可见时按画面从左到右取 1、2、3 号，部分可见时不重新编号。验证缺环时工位窗口可排除邻环、夹爪与底件同时可辨识，且零伸距能看到目标。

完成标定后，把 `firmware/Core/Inc/robot_control_config.h` 的 **`CPI_COMPETITION_ENABLE` 改为1**；无需修改原XY、6020或旧OPS测试开关，比赛模式会统一排除它们及双击KEY切任务。改回 0 后由各测试开关选择模式。要恢复 XY，将两个单轴测试开关均改为 0。

Windows在 `D:\26C-PI` 构建：

```powershell
python tools/test_competition.py
./tools/build_firmware.ps1 -KeilPath D:/Keil_v5/UV4/UV4.exe
```

由你确认并烧录对应固件；本次没有烧录或部署。Pi 保留现有相机算法和 GPIO UART 配置，实际工程目录为既定 `/home/pi/cpi-vision`，启动命令：

```bash
cd /home/pi/cpi-vision
python3 main.py --mode combined --config config/default.json
```

`config/default.json` 使用 `/dev/serial0`、115200 8N1。确认现场运行的是此目录的匹配源码、串口控制台不占用serial0；本次未登录Pi核对目录或服务。不要同时启动第二份相机/串口服务。Pi GPIO UART接C板USART6，OPS9独占USART1，CRSF不接。

摆车到已教好的S2中心：夹爪空、A/B/C车槽空、机构收拢，C/T场地初始状态符合比赛；OPS已连续更新，Pi combined已在线。比赛开始时**仅按一次板载PA0 KEY**，原启动门控后自动预检、扫码、两批搬运、同色码垛和回库；第二批无料时在原料工位等有效观测，不需第二次KEY。

显示每3秒轮换：完整任务码大字两行、场地抓/放大字统计、阶段/批次/请求/原始故障诊断。正常整轮为 PICK 12 / DROP 12，车槽取放不重复计数；OLED字形实际高度≥12mm和顶部可见性仍须量测。`STATE:3`为成功锁定，`STATE:4`为失败锁定。失败不续跑、不跳单、不自动部分回库；保留阶段、货物序号、计数、库存可信状态和动作日志。停车后由人查清原因再重新准备并复位。
