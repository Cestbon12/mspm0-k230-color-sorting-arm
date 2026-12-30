# BusLinker V2.5 电脑只读检查

本工具用于电脑通过 BusLinker V2.5 的 Micro USB 接口读取串联总线舵机的当前位置，不烧录主控、不发送动作、不改 ID 或 EEPROM，也不发送卸力指令。它和 MSPM0 的 BSL 下载工具相互独立。

**当前仅完成工具离线自检，尚未在这套硬件上验证。上方三个舵机的准确型号、额定电压，以及 BusLinker Vin 当前是否接电池 12V 直出都尚未确认。用户口述的“LX20”不足以证明它们兼容本协议；不能套用其他型号的供电参数。现阶段不要把 12V 直出接给额定电压未确认的舵机。**

## 开始前的接线

先关闭电池和所有外部电源，再调整接线。保持机械臂有支撑；只读工具不会改变舵机上电时自行产生的行为。

1. 从 BusLinker 主控侧拔下 TX、RX、GND 三根连接 MSPM0 的信号线，避免 USB 串口和主控同时驱动串口。不要凭外观判断 V2.5 板上 5V 引脚的方向或隔离方式；本次不用这根线。
2. 舵机总线插头仍接 BusLinker 的舵机输出口，确认信号、正极、地线顺序。需要排除重复 ID 时，先在断电状态只保留一个舵机；机械结构可以保持安装，不要求拆机械臂。
3. 确认每个被供电舵机的铭牌型号和允许电压后，才给 BusLinker Vin 接对应的舵机电源，核对正负极。板上接口允许输入的范围不代表舵机可承受相同电压；USB 插入也不能证明舵机电源已正常。
4. 用确定能传数据的 Micro USB 线将 BusLinker 接电脑，在 Windows 设备管理器查看它实际出现的 COM 号。不要把原来主控的 COM5 或 COM8 当作 BusLinker 端口。
5. 关闭占用该端口的串口助手和舵机调试软件，再执行下面命令。保持 MSPM0 和 K230 不参与此次测试。

## 软件和命令

在项目根目录用 PowerShell 运行；需要 Windows PowerShell 5.1 或 PowerShell 7 和 Windows 串口驱动。脚本不是 Keil 工程，也不是 CanMV 程序。

默认仅运行离线自检，不打开串口、不发字节：

```powershell
.\tools\buslinker_readonly.ps1
.\tools\buslinker_readonly.ps1 -Offline
```

确认硬件条件后，先读一个 ID。把 `COM12` 换成 BusLinker 的实际端口；这里的 ID1 只是命令示例，未宣称当前舵机就是 ID1。

```powershell
.\tools\buslinker_readonly.ps1 -Port COM12 -Id 1
```

不知道 ID 时，可以逐一单播读取 ID0～253，全程没有广播；通常约 31～40 秒，达到 40 秒会停止继续扫描：

```powershell
.\tools\buslinker_readonly.ps1 -Port COM12 -Scan
```

`-Id` 和 `-Scan` 不能同时使用。只给 `-Port` 仍然是离线模式；只有明确指定 `-Port` 加 `-Id` 或 `-Scan` 才会打开串口。`-Offline` 不能与这两个动作参数混用。

## 如何看结果

- `VALID_POSITION_REPLY`：本次请求收到了 ID、命令、长度和校验都匹配的回包。`position_raw_signed16` 是有符号 16 位原始位置，可能为负数；未确认舵机型号前，不换算成角度或假设它的允许范围。
- `NO_VALID_REPLY`：没有收到符合条件的回包，不能据此判断舵机损坏。可能涉及端口、供电、线序、ID、波特率、型号协议或总线信号。
- `ERROR`：电脑串口打开或收发失败，脚本停止并关闭端口，不自动重试驱动、改设备或复位主控。
- 多个同 ID 舵机可能同时应答，甚至给出相同字节，因此“读到了一个 ID”不等于“确认只有一个物理舵机”。日志始终标记 `unique_servo_count_confirmed=false`；不要据此直接启用整条总线动作。

实时测试日志保存在 `tools/buslinker_logs/日期时间.json`，含串口、原始 TX/RX 十六进制、时间、回显/校验计数及结果。原始轨迹使用 16KiB 滚动缓冲，完整日志上限 64KiB；较早轨迹会删除，删除数量记在 `trace_entries_dropped`。离线自检不创建硬件日志。

## 采用的报文和自检范围

串口固定 `115200 / 8N1`，无流控，DTR/RTS 都为 false。每个 ID 只发一次位置读取请求，等待上限约 120ms；读取时的单次阻塞等待最多 50ms。

请求格式是 `55 55 ID 03 1C CHECKSUM`，其中 CMD28=`0x1C`，校验是 ID、LEN、CMD、参数之和低 8 位取反。例：读 ID1 为 `55 55 01 03 1C DF`。

只接受本次 ID 的 `55 55 ID 05 1C POS_L POS_H CHECKSUM` 八字节有效回包；LEN3 的发送回显不算应答。解析器跨分片保存数据，遇噪声或坏校验逐字节重新寻找报头。离线自检覆盖请求校验向量、广播拒绝、回显忽略、错误 ID、错误命令、坏校验、截断后恢复、分片和负数位置。

协议依据是幻尔传统总线舵机协议，不保证用户目前未核实的“LX20”就是该协议。幻尔官方说明 BusLinker V2.5 搭配传统总线舵机使用 Bus Servo Terminal、115200 波特率，并要求为舵机另备合适电源；不能照搬 V3 的跳帽或接线要求。

- [幻尔官方：BusLinker V3.0 / V2.5 配套软件与波特率](https://forum.hiwonder.com.cn/t/buslinker-v3-0-buslinker-v2-5/634)
- [幻尔 TTL/USB 调试板产品与 V2.5 资料入口](https://www.hiwonder.com/products/hiwonder-ttl-usb-debugging-board)
- [幻尔传统总线舵机协议 PDF（制造商文档，Purdue 托管）](https://engineering.purdue.edu/477grp4/Team/journal/img%20-%20Juho/week7/servo%20bus%20protocol.pdf)
