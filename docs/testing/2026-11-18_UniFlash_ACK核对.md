# 2026-11-18 UniFlash ACK 核对

本记录分析用户提供的两次 UniFlash 控制台文本，本轮未操作板端串口、未擦写 Flash，也未更改驱动。用户日志副本见 `board_results_20261118/user_uniflash_log.txt`。

## 可以确认的内容

- 11:23:52、11:24:57 均在 `GET DEVICE INFO` 阶段失败。发送 `80 01 00 19 B2 B8 96 49`，与 TI 文档中的设备信息请求向量一致。
- 收到的两组日志字节分别为 `C7 00`、`87 00`。TI 定义 ACK 为 `00`、外围错误为 `51` 至 `56`；`C7` 和 `87` 没有对应的标准 ACK 含义。不能把它们解释成“密码错误”“BSL 已关闭”或“芯片损坏”。
- 设备信息请求不受密码保护。日志没有有效设备信息响应及 CRC，不能单凭尾随 `00` 宣称已连上 BSL。日志也没有进入解锁、擦除、写入或校验成功阶段。
- “Automatic Bootloader invocation failed”说明自动调用失败，工具随后转为手动调用尝试；它不是烧写结果或 NONMAIN 状态报告。

## 与已有证据的关系

11 月 3 日曾取得有效设备信息、接受解锁并写入 MAIN 前 16KiB；随后重新进入 BSL，多次 CRC 核验正确。已知成功操作没有写 NONMAIN，且写入后还能重新进入 BSL，因此没有证据认定那次成功操作立即永久关闭了硬件 BSL 入口。

11 月 16 日在用户按住 BSL 并复位后，115200 监听捕获旧 v2.1 启动信息；另一次长复位同样捕获应用重新启动。这证明那些具体尝试启动了应用，但不能替代对 11 月 18 日本次复位状态的测量。

目前优先排查 BSL 调用条件是否成立，以及初始 UART 通信是否正确。旧应用 115200 字节被 9600 接收、缓冲残留或线路异常，均可能造成错误字节，但本次日志不足以确定其中任何一个就是原因。没有测到 PA18 电平，也没有读到当前 NONMAIN，不能进一步认定是按钮、电平、Fast Boot 或 BSL 配置哪一项导致。

## 下一步的判定依据

继续更换应用 HEX 不能检验上述入口问题。需要取得有区别的新证据：复位期间 PA18 是否为有效高电平，或通过可用 SWD 通道只读核对 NONMAIN。若没有测量工具且 SWD 引出点被遮挡，这两个问题仍未解决；重复相同按键顺序无法代替这些证据。

后续 UART BSL 配置保持 MSPM0G3507(Bootloader)、实际 CH340 COM 口、9600/8N1、MAIN-only。现有修订工程只是电脑端文件，不表示板端 NONMAIN 已恢复。动力电源维持断开。

## 官方依据

- [TI MSPM0 Bootloader 用户指南](https://www.ti.com/lit/ug/slau887a/slau887a.pdf)：第 4.2 节 ACK 定义、第 4.3.2 节不受密码保护的 GET DEVICE INFO、示例请求及带 CRC 的完整响应。
- [TI MSPM0 UniFlash 指南](https://software-dl.ti.com/msp430/esd/MSPM0-SDK/2_10_00_04/docs/english/tools/doc_guide/doc_guide-srcs/uniflash_guide.html)：第 4 节 UART BSL、9600/8N1、调用后首个通信需在接口检测窗口内开始。
