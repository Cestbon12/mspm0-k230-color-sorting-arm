> 2026-11-03：USB BSL 已完成烧录、CRC 和应用实测。下文保留早期通道排查记录；当前入口见 [USB 下载说明](USB_BSL下载准备.md)。

# USB 连接检查 — 2026-11-01

**后续实测已通过：** 用户按 BSL/RST 后，COM8 在 9600、8N1 下返回有效 BSL 设备信息，CRC 校验通过。USB BSL 通道已确认；没有解锁或写入。详情见 [USB BSL 下载准备](USB_BSL下载准备.md)。下文保留首次连接时的检查记录。

用户已用普通 USB 数据线连接核心板，确认电源指示灯亮。

连接后 Windows 新增 `USB-SERIAL CH340 (COM8)`，VID=1A86、PID=7523，设备状态 OK；驱动已正常工作，不需要重新安装 CH340 驱动。COM3/COM4 是蓝牙串口，不能选它们。

COM8 已实际打开：115200、8N1、无流控，DTR/RTS 禁用。只读监听 4 秒，收到 0 字节；没有发送任何命令、触发下载或擦除。尚未烧入本项目固件，因此没有版本输出不代表板子坏了。

串口配置保存在 `tools/serial_monitor.json`。双击 `tools/打开COM8串口查看.bat` 可以只读查看输出，Ctrl+C 退出；使用其他串口助手或 BSL 下载工具前先关闭查看窗口，避免占用 COM8。端口号改变时修改配置里的 port。115200 是本项目应用串口参数，不是对出厂程序或 BSL 波特率的断言。

随后通过用户执行 BSL/RST 按键序列，已经确认这条 CH340 串口能与 MCU 的 ROM BSL 通信。仍未验证本项目应用串口；暂不并接外置 USB-TTL，避免两个发送端冲突。

此前接线说明中的独立 USB-TTL 是备用方案，当前不需要先购买。首次下载使用 TI UniFlash 的 MSPM0 Bootloader Programmer，通过现有 USB 数据线加载 HEX；密码和 Flash 写入还要在正式下载时验证。不要把串口助手发文件当成烧录，也不要擦除 NONMAIN。CMSIS-DAP 是另一条 SWD 下载/调试途径，普通 ST-Link 不作为本项目下载器。

Keil 工程已经保存 MSPM0G3507、可选的 CMSIS-DAP 调试器、MAIN 128KB Flash 算法和 100kHz 调试时钟；这不意味着 CH340 能作为 Keil 调试器。舵机动作和总线发送均关闭。本机 MDK 5.24a / Compiler 6.7 尚未升级。官方新版下载入口要求联系信息，未代填或提交。UniFlash 安装配置状态以 [USB BSL 下载准备](USB_BSL下载准备.md) 为准。

资料：[TI BSL 实现指南](https://www.ti.com/lit/an/slaae88/slaae88.pdf)、[Keil 官方下载入口](https://www.keil.com/demo/eval/arm.htm)。
