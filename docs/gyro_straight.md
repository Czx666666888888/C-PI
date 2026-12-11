# Y/X方向陀螺仪航向闭环定时直行

2026-11-30，UNVERIFIED；按用户此前要求仅修改，未构建、未运行离线测试、未烧录或试车。
修改前文件：.local/gyro-straight-before/。

入口：firmware/Core/Src/main.c，MX_FREERTOS_Init之前：

```c
ops_nav_gyro_straight_y(0.05f, 3000U);
/* ops_nav_gyro_straight_x(0.05f, 3000U); */
```

两者只选一行。速度为有符号m/s，时间为毫秒；负数为反向。
Y为OPS初始前方，X为OPS初始左方；是固定世界轴，不是随车头转动的方向。
函数实现于ops_navigation.c，声明在ops_navigation.h，属于启动配置函数，返回1为配置成功。
main调用非阻塞：仍由同一个StartTask04在KEY门控后，等待底盘ready和连续有效OPS，再执行一次。
必须保留CPI_OPS_NAV_ENABLE=1及CPI_OPS_KEY_Y10CM_TEST=1；后者沿用原启动调试服务，名字未重构。

启动时锁存HWT101相对航向；每周期yaw误差经现有P环生成wz，世界X/Y速度转为车体前进/左移速度。
不使用XY位置误差纠偏；纯航向闭环不能保证消除侧滑。3秒从目标实际被任务接受开始计时，
到期STOPPED，不进入HOLDING。大于15度的航向误差先转向，计时仍继续；3秒不代表固定距离。
串口错误、失联、ready失效或明显位姿跳变仍中止，不自动重跑。
命令邮箱command=6复用forward_m/left_m作为世界Y/X速度，仅此命令下单位为m/s；timeout_ms为运行时长。
API仅供main启动配置，不能当阻塞函数或从循环/中断反复调用；后一次选择覆盖前一次。

0.05m/s是导航目标速度，原车体速度环和轮速PI仍可叠加修正，不代表最终电机命令严格限速。
原先走斜/大误差尚未解决；此改动不等于实机方向与精度已经验证。

OLED 第7行显示 OPS9 回传的 `X/Y` 坐标，单位为 mm；尚未收到有效位姿时显示横线。
