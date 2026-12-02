# X/Y位置纠偏反向试验（2026-12-02）

用户授权分别反转X、Y位置纠偏方向，以排查先四轮转动、随后前左/后右停转并偏移的现象。
实物方向正确性与闭环收敛仍为 **UNVERIFIED**；没有烧录或试车。

`firmware/Core/Src/ops_navigation.c`参数区新增：

```c
#define NAV_X_CORRECTION_SIGN (-1.0f)
#define NAV_Y_CORRECTION_SIGN (-1.0f)
```

两轴位置误差仍为目标减当前值；只在位置误差生成世界速度时分别乘方向系数。
不交换XY，不反转OPS上报数据，不改变航向控制、世界到车体变换或底层电机解算。
系数影响所有位置导航（绝对、相对及持续保持）；不影响定时直行command=6或chassis_forward。
若原有某轴已是负反馈，反转后会使该轴偏差增大，本改动用于方向试验，不代表已确认修复。
恢复某轴原方向只需把该轴系数设为`+1.0f`。

本次保留任务开始时工作区已有修改：KEY目标绝对X=0.10m、Y=0，
最低平移速度0.10m/s；未切换回此前讨论的X=0、Y=0.10m。
构建基于当前工作区（包含用户原有未提交的main、freertos、导航参数及本机Keil设置），
提交仅包含本次方向系数/速度计算、新测试和本文档，不包含其他未提交修改。
源码备份在`.local/ops-xy-reverse-before/ops_navigation.c`。

验证命令与结果：

- `python -m unittest discover -s tests/firmware -p test_ops_correction_reverse.py -v`：
  沙箱内GCC子进程失败、0项执行；获批在沙箱外重跑，7项通过。
  实际C代码+合成位姿，检查两轴正负误差输出、旋转坐标与航向方向、保持纠偏超时、
  CRC/非法值/半帧、失联及故障恢复不续跑、控制心跳、显式停止与跳变。
- `./tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe`：
  ARMCC 5.06u7，0 Errors / 14 Warnings；Code55180、RO1404、RW1128、ZI38712字节。
- 旧导航方向/理想轨迹用例假定原XY方向，未作为本试验版通过结果；未宣称全套测试通过。

HEX/AXF保留在原Keil本地输出目录，不提交。烧录仍需用户另行确认。
