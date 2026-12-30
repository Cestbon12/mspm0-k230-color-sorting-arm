# STM32F103C8T6 接线与调试

STM32 核心板可以单独工作，原 MSPM0 扩展板留作以后转接线束。首次烧录只需要给 STM32 正确供电，并连接 ST-Link 的 SWDIO、SWCLK 和 GND。现有实物已通过这一接法完成烧录。

## 第一次接外设

1. 保持舵机 12 V 动力断开。先关掉要改线的各板电源。若借用旧扩展板插座，取下旧核心板或断开该路与旧主控的信号连接，避免两个芯片同时驱动或给掉电芯片反向供电。也可以直接把模块的信号线接到新 STM32。
2. 最少先接视觉两根线。把 K230 现有串口的 **TX 接到 STM32 的 PA3**，再把 **K230 GND 接到 STM32 GND**。K230 用它自己的合规电源，STM32 延用烧录时的供电方式。这两根线足以接收目标。
3. 在 Keil 调试运行时，打开 Watch 窗口，加入 `g_vision.frames_ok` 和 `g_vision.seq`。收到连续有效数据时，前者递增，后者随帧更新。无舵机、无木块也可以送出有效的空目标帧。若计数保持 0，先核对 K230 的正在运行版本是否发送下述帧、TX 端和共地。

## 跳线表

旧脚名用于从原有线束找线。新板上 A3、B10 等丝印分别代表 PA3、PB10。两块板可以并排放置。

| 模块端 | 原 MSPM0 上的线 | 新 STM32 端 | 用途 |
| --- | --- | --- | --- |
| ST-Link SWDIO、SWCLK、GND | 独立下载线 | PA13、PA14、GND，按序对应 | 下载或在 Keil 里看变量 |
| K230 TX | A09 | PA3，USART2_RX | 接收识别结果 |
| K230 RX | A08 | PA2，USART2_TX | 预留，可暂时空着 |
| 3.3 V USB 转串口 RXD、TXD | 单独的电脑调试口 | PA9，USART1_TX；PA10，USART1_RX | 电脑收日志、发命令，另接 GND |
| 底座绿色舵机 S | PB18 | PA6，TIM3_CH1 | 预留第一路 PWM |
| 第二只绿色舵机 S | PB19 | PA7，TIM3_CH2 | 预留第二路 PWM |
| BusLinker 主控侧 TX | PA13 | PB11，USART3_RX | 收总线舵机的回复 |
| BusLinker 主控侧 RX | PA14 | PB10，USART3_TX | 向转换板发送位置查询 |
| 各模块信号 GND | GND | STM32 GND | 共同的信号参考地 |

**供电。** 下面两只绿色舵机外壳写着 DC 6–7.4 V。你此前读到的 VADJ 为 3.41 V，低于这个范围。上方三只的型号、额定电压以及 BusLinker 舵机插口实际输出电压仍待确认。保留电池到 BusLinker Vin 的 12 V 直出接法时，应保持动力断开。舵机电流走独立稳压电源，地与主控共地。接入 BusLinker TTL 线前，请按 V2.5 的资料核实主控侧电平、逻辑供电及引脚方向。当 STM32 和 K230 已分别供电时，跳线只接信号和地。[幻尔 BusLinker V2.5 资料入口](https://www.hiwonder.com/products/hiwonder-ttl-usb-debugging-board)

**接口型号。** 底部两路按单独接线的 PWM 位置舵机预留。照片上的扭矩和电压标识不能判定控制协议。只有确认底部是 PWM 型号、已托稳机械臂并核实可到达位置后，才使用下文的单轴命令。若实物标为 LX 系列串口总线型，应经匹配的总线接口控制。

## Keil 工程

用 Keil µVision 5 打开 [robot_stm32f103.uvprojx](robot_stm32f103.uvprojx)，选择 `STM32F103C8_Bench`，按 **F7** 编译。工具链为 Arm Compiler 5.06 update 5，器件包为 Keil STM32F1xx_DFP 2.2.0，CMSIS CORE 来自 ARM CMSIS 5.0.1。本机已经安装。

修改后可用 **Flash → Download** 烧录，Debug 选择 **ST-Link Debugger**，Port 选择 **SW**，BOOT0 置 0 后可从 Flash 启动。已供电时保持目前的下载器接线。板端文件生成在 `Objects/robot_stm32f103.hex`。用 **Debug → Start/Stop Debug Session** 加载调试符号后按 **F5** 运行，在 Watch 里观察 `g_stm32_millis`。如果当前界面只在暂停时刷新，可运行片刻、暂停取样，再继续运行。

| 想看哪部分 | 文件 | 实现 |
| --- | --- | --- |
| 启动与引脚 | [main.c](main.c)、[board_stm32f103.c](board_stm32f103.c) | HSI 经 PLL 得到 32 MHz，SysTick 每 1 ms 计时，初始化三路 USART、TIM3 和接收中断 |
| K230 数据 | [k230_protocol.c](../lib/k230_protocol/k230_protocol.c) | 中断收字节，主循环检查 XOR、坐标和像素范围，更新三色观测 |
| 串口调试、单轴 PWM | [console.c](console.c)、[robot_stm32.h](robot_stm32.h) | 解析调试命令，选择一只关节，限制脉宽和持续时间 |
| 上方舵机通信 | [hiwonder_bus.c](../lib/hiwonder_bus/hiwonder_bus.c) | 编解码幻尔传统总线报文。此版固件开放单 ID 位置查询 |
| 分拣流程 | [robot_workflow.c](../src/robot_workflow.c)、[robot_config.c](../src/robot_config.c) | 管理七步演练、超时、暂停和颜色对应的放置位。实物抓取需要关节及相机标定 |

## 通信与可见结果

三路 UART 均为 **115200、8N1、无流控**。紫色 ST-Link/V2 提供的是 SWD 调试。若需要在电脑串口助手里发命令，使用 3.3 V 逻辑的 USB 转串口，并打开该适配器对应的 COM 号。命令使用大写 ASCII，以回车或换行结束。

| 命令 | 预期结果 |
| --- | --- |
| `PING` | `PONG STM32F103C8T6` |
| `STATUS` | `online`、帧序号、候选颜色、有效帧数及 PWM 状态。有目标时还显示中心坐标和像素数 |
| `START RED`、`START GREEN`、`START BLUE` | 运行相应颜色的七步软件演练，`FLOW` 查看进度 |
| `READ 1` | 向 USART3 发送 `55 55 01 03 1C DF`，有匹配回复时打印位置。例子中的 1 是查询地址，实物 ID 待核实 |
| `ARM` | 打开 10 秒的手动测试窗口，此时两路仍无脉冲 |
| `BASE <us>`、`JOINT2 <us>` | 在手动窗口内选择一只底部 PWM 关节，1450–1550 µs、50 Hz。一次命令最多输出 2 秒，安装中位和机械限位待标定 |
| `OFF` 或 `DISARM` | 关闭两路 PWM 并退出手动模式。舵机动力电源仍由外部开关控制 |

K230 数据帧是一行 ASCII 文本。下面是来自既有协议的测试样例，末尾跟实际回车换行。

```text
@T,42,90,90,320,240,5120,180,260,4800,150,300,4300*52
```

角度后依次为红、绿、蓝的中心 x、中心 y、像素数。`-1,-1,0` 表示该颜色本帧无目标。校验是从 `T` 到星号前最后一个字符的逐字节 XOR。连续 500 ms 没有合法帧即离线。相机跟随机械臂运动，图像中的像素位置还需要标定才能换算成实际抓取位置。

## 2026-11-18 实板记录

Keil 编译 0 错误、0 警告。ST-Link/V2 经 SWD 连接。OpenOCD 首次写入后，又实际用本工程的 Keil Download 功能下载同一固件，Keil 返回 `Erase Done. Programming Done. Verify OK.`。主控报告 64 KiB Flash、器件 ID 低 12 位为 `0x410`。覆盖前读取了两份相同的 64 KiB 原程序备份。

写入范围为 `0x08000000–0x080029D7`，共 10,712 字节。Keil 下载后的独立回读逐字节匹配。最后一次复位后，毫秒计数从 379 增至 643。系统时钟读数为 32 MHz，三个 USART 的分频寄存器均为 278。TIM3 计数和两路输出通道均关闭，PA6、PA7 配置为低电平输出。此次实测使用独立 STM32 和 ST-Link，K230 实际串口帧、总线舵机回包和关节运动留待接线验证。

引脚复用和外设寄存器可查 [STM32F103x8/xB 数据手册](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf) 和 [STM32F1 参考手册 RM0008](https://www.st.com/resource/en/reference_manual/cd00171190.pdf)。
