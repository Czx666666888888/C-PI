# 2026-12-02 hold速度请求修复

用户选择KEY测试绝对目标X=0、Y=1m，导航速度上限1m/s。
导航请求平移上限2m/s、角速度上限1rad/s；submit_absolute默认1m/s、1rad/s，解决旧提交参数与校验不一致。
新增ops_nav_configure_hold_test(0,1)在main登记目标并覆盖此前定时直行选择；实际由原KEY服务等待就绪再提交。
原10cm接口保持10cm，不修改电机参数或底盘原有1.2m/s单轴限制。
P位置环速度随误差减小；1m/s不是全程恒速，也不是最终轮速修正后的严格速度上限。

验证：D:\anaconda\python.exe -m unittest discover -s tests/firmware -v：41项通过。
初次旧任务测试仍按0.05m/s限制判断失败，按新目标规则更新后全部通过。
tools/build_firmware.ps1 -KeilPath D:\Keil_v5\UV4\UV4.exe：0错误、14条既有警告，Code44752/RO1356/RW1032/ZI29424；日志.local/keil-20261202-131634-047.log。
未烧录或启动实车；实际方向、速度和稳定性UNVERIFIED，之前走斜和抖动尚未证实解决。
工作文件修改前备份.local/ops-hold-speed-before；提交不包含用户其他未提交修改。

用户选择自行F5烧录并按KEY试车，本轮不代为烧录或执行运动。
