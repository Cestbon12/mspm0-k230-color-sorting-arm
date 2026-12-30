# 2026-11-17 TI 官方 UniFlash 对照

用户要求改用 TI 官方烧录软件。当前目标仍是 MSPM0G3507 的 PB19 第二关节独立测试，12V 动力断开，只接主控 USB；Windows 实测 CH340 COM5、状态 OK。

## 安装来源

原有 UniFlash 9.7.0.5873 安装在 C:/Users/airrr。图形界面可打开，但设备列表长期停留 LOADING DEVICE LIST，导入目标配置后也未成功打开会话；这个阶段没有板上擦写。只读检查确认本地有 MSPM0G3507(Bootloader) 设备数据库，不能把界面卡住认作芯片或串口损坏。

从 [TI 官方下载页](https://www.ti.com/tool/download/UNIFLASH) 获取 9.7.1.5912 Windows 安装器：

- URL：https://dr-download.ti.com/software-development/software-programming-tool/MD-QeJBJLj8gq/9.7.1/uniflash_sl.9.7.1.5912.exe
- 大小：371632096 字节。
- 本地 SHA256：7c861ce8c6a2b6033e500a74f0bc816d2e9374b00d9801e15eeb8efe731eb324。
- Authenticode：Valid；发布者 Texas Instruments, Inc.。
- 来源和签名记录：tools/downloads/uniflash_9_7_1/source.json。

安装器要求管理员。首次 UAC 被取消，安装没有开始；用户明确要求重新打开后，第二次获准运行，安装进程7044，目标 C:/ti/uniflash_9.7.1。只使用安装器支持的 unattended/prefix 参数，没有猜测驱动组件名称或更改系统安全设置。

## 待应用的配置

Device：MSPM0G3507(Bootloader)；Connection：Bootloader Programmer；COM5；9600、8N1。

桌面英文路径 C:/Users/airrr/Desktop/MSPM0G3507_UniFlash 内已放入：

- joint2_pwm_test.hex：8936字节，只含 MAIN 0..0x22E7。
- MSPM0G3507_BSL.ccxml：串口引导目标配置。

HEX SHA256：8b3b5128b94aaa6ff5c9b75149ac7fcf8e8c2600f37b939ce89ba04b860abf0a。

Password文件槽留空，Application Image 1选择PB19 HEX，其余映像槽为空。Erase main memory only，Automatic verification based on the given firmware image；不使用Factory Reset或NONMAIN映像。

此前原基础程序已接受默认FF密码，最近没有发送新密码或改写NONMAIN。若官方工具报告明确密码错误，立即停止，不循环尝试。

## 结果（持续更新）

UniFlash9.7.1.5912安装完成，安装器退出0，安装日志确认Installation completed。独立用户配置启动后，图形界面设备列表正常显示1818项，旧版长期加载的问题未在新会话出现。

官方DSLite对COM9999离线配置检查通过：MSPM0G3507(Bootloader)、9600、Erase main memory only、Automatic verification based on the given firmware image均读回正确。第一次默认沙箱运行因TI应用数据目录权限失败；设置独立TI_APPDATA_DIR后重试离线成功，没有连接任何实际串口。日志：tools/uniflash_pb19/logs/offline_settings_971.txt；更新后的tools/uniflash_bsl.ps1默认离线检查亦PASS（tools/uniflash/logs/offline_settings.txt）。

用户随后要求BSL策略修订，当前默认主程序更新为robot bench v2.2，PA18不再用于应用串口，K230改PA8/9、BusLinker改UART3 PA14/13，动作仍关闭。下载配置白名单更新为新MAIN-only HEX SHA256：445753ec506537ed50336d5dda500ae5377b4243f6cb35ed10d212ed201bc026；旧配置另存config_v2_1_archive.json。PB19独立HEX另保留，不能把它与完整主程序的版本混称。

当前GUI打开在设备选择页；没有声称GUI已保存了串口及映像会话。可重复使用的目标文件和官方DSS下载配置已准备并离线验证。NONMAIN策略文件及生成限制见2026-11-17_BSL配置修订说明.md。

## 官方引擎实际下载对照（失败，已停止）

首次准备发现COM5已不在，未开串口。重新枚举唯一CH340为COM8，115200获得MSPM0G3507 PONG和安全STATUS，确认后将下载配置改为COM8。

新DSS会话预热后显示READY_FOR_MANUAL_BSL，用户执行BSL/NRST，随后调用官方loadBinaryProgram。日志先显示自动调用找不到XDS110（SC_ERR_XDS110_OPEN/-260），然后明确转为manual Bootloader Invocation。后续GET_INFO请求 `80 01 00 19 B2 B8 96 49` 收到 `{56}{00}`，报 `[ACK_ERROR]Unknown Baud Rate!`，没有CRC有效设备信息，最终TI_PROGRAM_FAILED，退出1。没有出现成功擦写/校验结果，不能宣称v2.2已烧入。

按TI BSL手册0x56为外围波特率错误，0x00为ACK；单独这两字节不能证明已进入ROM BSL或推断NONMAIN具体配置，也不能断言CH340本身不兼容。没有继续猜密码或执行Factory Reset/NONMAIN操作。

失败后COM8再次通过应用PING/STATUS：ms=156000/156043，motion=0 armed=0 bus=0。本轮没有发运动命令。原始日志 tools/uniflash/logs/flash_20261117_210408.txt；交付副本及复查记录位于docs/testing/board_results_20261117。

依据：[TI MSPM0 UniFlash 指南](https://software-dl.ti.com/msp430/esd/MSPM0-SDK/2_10_00_04/docs/english/tools/doc_guide/doc_guide-srcs/uniflash_guide.html)。
