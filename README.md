# MSPM0G3507 + K230 五自由度视觉分拣机械臂

基于 **TI MSPM0G3507（Cortex-M0+，32 MHz）** 与 **Yahboom CanMV K230** 实现的五自由度多色木块分拣机械臂。系统在无外部 PC 视觉计算的前提下，由 K230 独立识别红、绿、蓝三色木块并经串口上报坐标，MSPM0G3507 完成扫描、视觉闭环对中、三点分段逆解、S 曲线平滑驱动及 2×2 防碰撞分色摆放。

## 系统框图

```mermaid
flowchart LR
    K230["CanMV K230<br/>(GC2093 + ST7701 屏)<br/>独立 5V 供电 / 脱机自启 15Hz"]
    MCU["MSPM0G3507 主控<br/>(32MHz Cortex-M0+)<br/>扫描 / 对中 / 逆解 / S曲线"]
    PWM["底部 2 路 25kg PWM 舵机<br/>底座 PB18 / 大臂 PA12<br/>(12V->6.8V 降压供电)"]
    BUS["上方 3 路幻尔总线舵机<br/>ID1肘 / ID2腕 / ID3夹爪<br/>(BusLinker 6.8V 供电)"]
    PC["串口上位机<br/>COM8 115200 8N1<br/>启动 / 监控 / 急停"]

    K230 -- "UART1 (PA9 RX, 115200)<br/>@T,...*XX 三色帧" --> MCU
    MCU -- "50Hz S曲线 PWM" --> PWM
    MCU -- "UART3 (PB2/PB3) + BSS138<br/>3.3V<->5V 单线半双工" --> BUS
    PC <--> |"UART0 (PA10/PA11 CH340)"| MCU
```

## 实测结果（v2.17）

- **视觉输出**：K230 15 Hz LAB 抗顶光识别，已固化到 `/sdcard/main.py` 脱机自启；支持紧挨同色双块自动拆分与粘性追踪锁定。
- **定位与抓取**：水平闭环对中至 `cx = 338 ± 5 px`（补偿摄像头相对双爪的安装偏心，双爪同步合拢）；固定高位 `READY` 下按 `cy` 做近/中/远三点分段线性逆解。
- **分拣节拍**：单块全流程约 `7～9 s`；6 块全场景验收（含抬头大视野 `LOOKUP` 极边缘目标）全部一次抓起，0 摆放区误抓。
- **平滑与容错**：底座与大臂采用纯整数 Smoothstep S 曲线加减速，开机大臂从 `1450 us` 软启动 2.2 s 缓升；单点未抓起时按贴桌斜率（`Δid1 ≈ 0.58 Δarm`）前后扩距重试。
- **资源与栈审计**：ARMCLANG `-Wall -Wextra -Werror` 与 `armlink --strict` 0 警告；镜像 `23112 B`（仅写 `MAIN` 前 23 KiB，不触碰 `NONMAIN`），3 级中断嵌套最坏栈深 `892 / 2048 B`（余量 `56.4%`）。

## 硬件接线与引脚

| 模块 | 引脚 / 接口 | 说明 |
|---|---|---|
| PC 调试 / BSL | `UART0` (`PA10 TX`, `PA11 RX`) | CH340 USB-C（`COM8`），应用 `115200 8N1`，BSL `9600 8N1` |
| K230 视觉串口 | `UART1` (`PA8 TX`, `PA9 RX`) | 3.3 V TTL `115200 8N1`，接收 `@T` XOR 校验帧；K230 需独立 5 V 供电并与主控共地 |
| 串行总线舵机 | `UART3` (`PB2 TX-HD`, `PB3 RX`) | 挑出舵机信号线 `S` 脱离 BusLinker CH340，经 BSS138（5 V ↔ 3.3 V）与 `PB2/PB3` 并接；发送完硬件 `EOT_DONE` 立即切 `PB2` 为高阻态 |
| 底座 / 大臂 PWM | `PB18 (TIMA1_CCP1)` / `PA12 (TIMG0_CCP0)` | 50 Hz PWM，底座 `550..2450 us`，大臂 `900..2250 us` |
| ToF 测距（预留） | `PA15 (SCL)`, `PA16 (SDA)` | 软 I2C 驱动 VL53L0X（`0x29`），未接时自动跳过 |
| 保留引脚 | `PA18 (BSL)`, `PA19/PA20 (SWD)` | 保持悬空/原功能 |

## 目录结构

```text
├── 一键启动清桌.bat                   # 双击启动自动分拣（按 Q / 空格急停）
├── 一键急停.bat                       # 双击立即卸力回 SAFE IDLE
├── docs/
│   ├── 项目实现与调试总结报告.md       # 完整设计与调试记录（架构、算法、问题排查）
│   ├── 通信协议.md                    # K230 @T 帧格式与主控串口指令表
│   └── calibration/                  # 舵机与 K230 阈值实机标定记录
├── firmware/
│   ├── g3507_arm_sorter/             # MSPM0G3507 主控固件 v2.17（main.c / sorter_logic / build.py / .hex）
│   ├── g3507_bus_test/               # 幻尔串行总线舵机协议与单测
│   ├── g3507_tof_test/               # VL53L0X ToF 驱动
│   ├── keil/                         # 启动汇编与 MAIN-only 链接脚本
│   └── vendor/mspm0_sdk/             # TI DriverLib / CMSIS 子集
├── vision/
│   └── k230/color_detection.py       # CanMV K230 三色识别与串口上报脚本
├── tests/
│   └── test_g3507_sorter.c           # C99 主机单元测试
└── tools/
    ├── start_arm_clear.ps1           # 上位机串口启动与急停脚本
    ├── bsl_flash_arm_sorter.py       # MAIN-only ROM BSL 烧录与片上 CRC32 校验脚本
    └── k230_install_autoboot.py      # K230 /sdcard/main.py 脱机写入与 SHA-256 校验脚本
```

## 编译、测试与运行

```powershell
# 1. 运行 C99 主机单元测试
gcc -std=c99 -Wall -Wextra -Werror tests/test_g3507_sorter.c firmware/g3507_arm_sorter/sorter_logic.c firmware/g3507_bus_test/bus_protocol.c -o tests/test_g3507_sorter.exe
.\tests\test_g3507_sorter.exe

# 2. 使用 Keil ARMCLANG 编译固件并执行栈与镜像检查
python firmware/g3507_arm_sorter/build.py

# 3. 通过 ROM BSL 烧录 MSPM0G3507（仅擦写 MAIN，不修改 NONMAIN）
python tools/bsl_flash_arm_sorter.py --self-test
python tools/bsl_flash_arm_sorter.py --port COM8 --program

# 4. 写入 K230 脱机自启脚本
python tools/k230_install_autoboot.py --port COM7
```

上电运行步骤：接通 12 V 降压动力电（`~6.8 V`）与 K230 独立 5 V 供电（约 3 秒亮屏自启）→ 主控 USB 接电脑 `COM8` → 双击 `一键启动清桌.bat`（或串口助手 `115200 8N1` 依次发 `ENABLE`、`BUS 2 140 650`、`GOTO READY 2000`、`AUTO ON`）。

详细设计与调试记录见 [docs/项目实现与调试总结报告.md](docs/项目实现与调试总结报告.md)。
