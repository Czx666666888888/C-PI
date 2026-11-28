# WITMOTION C SDK

`wit_c_sdk.c`、`wit_c_sdk.h`、`REG.h` 原样取自本机原 OPS9 工程
`ops9-main/ops9-main/code/Bsp/wit_c_sdk/`，保留原文件的作者说明。
版本标记为 WIT V1.0 / 2022-05-05。没有将本项目自写函数冒称官方 API。

厂商文档：https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/sdk/arduino_sdk-quick-start

厂商代码库：https://github.com/WITMOTION/WitStandardProtocol_JY901

SHA256（原样复制）：

- wit_c_sdk.c：`3b909e8327542dfdd9ac0f72a289539a8286ea98db700d679e17d141c813ef73`
- wit_c_sdk.h：`8e97c1b429a7c3501271ec2be87e7a6aeedd59489f65646d27789d1bd827427b6`
- REG.h：`9b1c061ccf0bfb43afee87e73c82ab13b67519cd14a09aad8d9cb2601bd370fe`

应用调用 `WitInit(WIT_PROTOCOL_NORMAL,0x50)`、`WitRegisterCallBack` 和
`WitSerialDataIn`，角度回调读取 `sReg[Yaw]`。SDK没有单独命名为
“HWT101_GetAngle”的读取函数。raw换算：度=raw×180/32768。

应用外层保留11字节角度帧的有界找帧/校验与 good/bad 统计，只有完整有效的
0x53帧进入SDK，避免原SDK错误重同步路径中的重叠 memcpy。
未注册发送或配置回调，不向IMU写参数或主动归零。
