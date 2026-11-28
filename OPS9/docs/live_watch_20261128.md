# VS Code 实时监视修复记录（2026-11-28）

## 问题与范围

本机 STMicroelectronics STM32Cube Debug Core 1.6.0 在扩展激活时注册命令，
却只在调试会话 `onStarted` 且支持 Live Watch 时创建变量树。
没有调试会话时，VS Code 因此显示“没有可提供视图数据的已注册数据提供程序”。
原添加命令还要求 `activeDebugSession`，不能离线补齐监视项。
前次重载同时遇到扩展自动更新提示及较慢的依赖初始化；仅重载不足以提供离线面板。

本次采用**本机扩展兼容补丁**，不是 ST 官方更新，也不修改固件算法：

- 激活时创建原 ST LiveWatchTreeProvider 和 TreeView；会话启动后复用它。
- 无活动会话时允许添加表达式；添加/移除后立即持久保存。
- 保留原 ST 调试事件、读取、采样及会话终止处理。
- 没有数值时显示 `not available`，不伪造实时数据。

工具为 `firmware/ops9_sdi_20261125/tools/repair_live_watch.py`。
只接受指定扩展名和1.6.0版本，全部替换点唯一匹配后才写入。
原文件保存为扩展目录下的 `lib/extension.js.ops9-original`；重复应用幂等，
独立修改导致内容不一致时拒绝覆盖。扩展升级后可能覆盖补丁，不应强行套用到新版本。

原扩展 SHA256：`b38a27540bb1021212ad2763e2fc3f029e16b466228b25051223b4393450a13f`。
修复后 SHA256：`656e04df5da62ac7b6d333c0d9d204ff20c2d34e98f75cf32978048067fc1d96`。

## 使用与回退

在固件目录运行以下命令。默认只检查，`--apply` 才写扩展，`--restore` 恢复原字节：

```powershell
python tools/repair_live_watch.py
python tools/repair_live_watch.py --apply
# VS Code 命令面板：Developer: Reload Window
python tools/repair_live_watch.py --restore
# 回退后也需要重新加载窗口
```

补丁只作用于本机已安装扩展，不随克隆自动安装或执行。
扩展与依赖激活完成前可能短暂显示未注册提示；本次重载约经历一分钟以上的后台初始化。
补丁不改变设备发现逻辑；ST 扩展会按原实现枚举探针，本次报告0个设备。

已在原 `D:\25物流车\OPS9\OPS9_固件开发.code-workspace` 的 ST Live Watch 中保留
`snap`、`imu`、`pose`，并通过 ST 的添加表达式命令补齐：

```text
(int)snap.count[0]
(int)snap.count[1]
valid
app_fault
```

完整清单另存于 `tools/live_watch_expressions.json`，方便新工作区重建。
监视项存储在 VS Code 私有工作区状态，不在 launch.json 中；换工作区或电脑需要重新添加。
本仓库不提交私有状态数据库。添加命令在命令面板中名为
“将表达式添加到 Live Watch 窗口”（Add expression to Live Watch window）。

## 实际验证

本次执行了：

1. `python tools/repair_live_watch.py`：兼容检查通过；`--apply` 应用成功。
2. `node --check <扩展目录>/lib/extension.js`：退出码0。
3. VS Code 重载后观察：未连接调试会话也能显示变量树，未注册提示消失；四项添加成功。
4. 只读检查 VS Code 状态数据库：七个顶层表达式均已保存。
5. 隔离临时扩展副本中执行 `--apply`、再次 `--apply`、`--restore`：均成功，回退后字节与原文件一致。
6. 仓库固件目录执行 `D:\anaconda\python.exe build.py debug product`：两版构建成功，未输出警告。
7. 执行 `D:\anaconda\python.exe tools/verify_vscode.py`：工具、扩展 schema、两版 GDB 符号与源码解析、GNU 补全语法检查通过；新增 HEX/AXF、serverExe 文件名及4Hz断言通过。
8. Python 字节比较：main.c、platform.c/.h、ops_core.c/.h、ops_config.h、启动汇编与原目录一致；两版 HEX/BIN 也均一致。

构建产物指纹：

| 产物 | SHA256 |
|---|---|
| debug HEX | `81546e9f7a88aec0b925238fa4addb6b7dfce5cda795ecf224540e5944aedf95` |
| debug BIN | `770ee922d1c414a71dfd4037ef487a607e88edfd0ccdac9a03cacdc17b304116` |
| product HEX | `5ead06328aa002a119ea7aff090f8a2e30ec7fcb21c423d53fccce2a42f4b154` |
| product BIN | `ffae7bab2a9f32d98628578f073c796f01797b8de0ad94afbd62f4ddd5962485` |

AXF 含调试路径信息，迁移后的文件哈希不同；两版离线 GDB 均能解析符号和源代码。
编译输出和日志留在本机 build/，不提交。

## 保留的配置和验证边界

两版均保持 `build/<mode>/ops9_<mode>.hex` 为下载镜像、对应 AXF 为符号；
`serverExe=ST-LINK_gdbserver.exe`，Live Watch为4次/秒。
仅符号连接配置不含 imageFileName，仍可能暂停CPU，不能随意启动。

本次没有启动调试会话、连接目标芯片、复位、烧录、接串口或转轮测量。
**实时数值刷新、补丁后的硬件调试会话兼容性及定位精度为 UNVERIFIED。**
历史25项 ARM 仿真和2026-11-25实机观察未在本次重跑，仍以原记录范围为准。

## 仓库文件

新增 OPS9/ 独立工作区、固件源码、CMSIS依赖、构建和原验证工具、历史说明与本记录；
新增离线面板补丁工具和表达式清单，增强 verify_vscode.py 的下载配置断言。
原 `D:\25物流车\OPS9` 源码未覆盖，原目录仍可使用；新克隆须先运行 configure_vscode.py 探测本机工具路径。
未纳入原目录编译产物、缓存、PCB、机械模型或 VS Code 私有数据库。
