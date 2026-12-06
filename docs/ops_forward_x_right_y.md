# OPS与车体坐标统一（2026-12-06）

用户重新定义实际安装：yaw=0时前进使X编码轮增大，后退使其减小；右移使Y编码轮增大，左移使其减小。
即OPS世界初始+X为车头前方、+Y为右侧。航向仍沿用逆时针为正；世界坐标固定于OPS软件原点，
不是随车头转动的车体系。此前前进+Y、左移+X的说明已过时。

C板底盘接口仍为vx前进、vy左移、wz逆时针，不修改底盘轮序、方向表或纵向正逆解符号。
OPS接收数据仍原样，不交换或取反。C8T6同名编码轮映射到X/Y、计数正号和-yaw积分均无需数值修改，
仅更新安装说明；C8T6无需因本次改动重新烧录。

世界速度(wx,wy)转车体命令：

```text
vx = cos(yaw)*wx - sin(yaw)*wy
vy = -sin(yaw)*wx - cos(yaw)*wy
```

相对车体距离(forward,left)转固定世界目标：

```text
targetX = currentX + cos(yaw)*forward - sin(yaw)*left
targetY = currentY - sin(yaw)*forward - cos(yaw)*left
```

零航向时：目标+X使vx为正，目标+Y使vy为负（右移）。yaw=+90度时，车头沿世界-Y。
位置与相对导航、command=6定时世界轴动作统一采用新变换。
ops_nav_gyro_straight_x正速度现在沿初始前方，_y正速度沿初始右方；API仍以世界轴命名。
ops_nav_debug_y10cm仍表示绝对(0,0.10m)，现在是世界右侧目标，不再表示前进。
ops_nav_forward(0.10f)始终表示沿当前车头相对前进10cm。

保留工作区用户已有参数和未提交修改；两轴方向系数当前均+1，最低平移速度0.10m/s。
当前main目标为绝对X=0.10m、Y=0；这只有在世界零航向、原点处才等价于前进10cm。
KEY单次提交、CRC、失联取消、恢复不续跑、到位保持及超时保护沿用。

验证命令与结果：

- `python -m unittest discover -s tests/firmware -p test_ops_forward_x_right_y.py -v`：8项通过。
  实际C代码加合成位姿，包含多航向正负轴指令、相对目标、定时世界轴、位置保持收敛停车、CRC与故障停车。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：0 Errors / 14 Warnings，
  Code55176、RO1404、RW1128、ZI38712字节；使用当前工作区及已有Keil设置，不代表仅提交文件的独立干净构建。

实物坐标匹配、航向正号、运动收敛均为 **UNVERIFIED**；未烧录或启动电机。
旧方向/旧理想轨迹测试不作为新定义通过证据。
