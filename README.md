# 自主多色视觉分拣 5 自由度机械臂 (MSPM0G3507 + CanMV K230)

> 基于 **TI MSPM0G3507（32 MHz Cortex-M0+）** 裸机实时主控与 **Yahboom CanMV K230** 嵌入式视觉模块实现的 5 自由度自主多色木块分拣机械臂系统。  
> 支持桌面任意位置（近 / 中 / 远 / 边缘盲区）的**红、绿、蓝三色木块自主识别、视觉伺服对中、三点分段逆解抓取、S 曲线平滑运动与 2×2 防碰撞分色摆放**。

![MCU](https://img.shields.io/badge/MCU-TI%20MSPM0G3507%20(Cortex--M0%2B)-007EC6)
![Vision](https://img.shields.io/badge/Vision-CanMV%20K230%20(15Hz%20LAB)-2EA44F)
![Firmware](https://img.shields.io/badge/Firmware-v2.17%20Verified-brightgreen)
![Safety](https://img.shields.io/badge/Stack%20Headroom-56.4%25%20(3--Level%20Nested)-blue)

---

## 核心亮点与实测指标

| 指标 | 实测表现 |
|---|---|
| **视觉感知** | K230 15 Hz LAB 抗顶光三色识别 + ROI 工作区裁剪 + 紧挨同色双块自动拆分 + 粘性追踪锁 + `/sdcard/main.py` 脱机自启 |
| **定位与抓取精度** | 水平闭环视觉伺服 `cx = 338 ± 5 px`（物理误差 `< 2 mm`，软件补偿机械偏心实现双爪同步合拢）；近/中/远三点分段线性逆解 |
| **单块分拣效率** | **`7～9 秒 / 块`**（含视觉对中、预悬停垂直直落、高举避障、2×2 防碰撞摆放与回位） |
| **整机验收表现** | 全场景 6 块连续清桌（含抬头 `LOOKUP` 极边缘目标）**6 / 6 一次抓起**，0 重试、0 摆放区误抓 |
| **运动平滑与容错** | 底座 / 大臂纯整数 **Smoothstep S 曲线**消抖；开机大臂 `1450 us` 软启缓升；同点贴桌双向扩距重试（`RETRY_SWEEP`） |
| **嵌入式工程规范** | ARMCLANG `-Wall -Wextra -Werror` & `armlink --strict` **0 警告**；`23112 B` 仅占 23 KiB `MAIN`；3 级中断嵌套最坏栈深 `892 / 2048 B`（**56.4% 余量**）；片上 23 扇区 `CRC-32` 闭环校验 |

---

## 系统架构

```mermaid
flowchart LR
    K230["CanMV K230 视觉模块<br/>(GC2093 + ST7701 屏)<br/>独立 5V 供电 / 脱机自启 15Hz"]
    MCU["MSPM0G3507 主控<br/>(32MHz Cortex-M0+)<br/>视觉伺服 / 逆解 / S曲线 / 安全保护"]
    PWM["底部 2 路 25kg PWM 舵机<br/>Base PB18 / Arm PA12<br/>(12V->6.8V 独立降压)"]
    BUS["上方 3 路幻尔总线舵机<br/>ID1肘 / ID2腕 / ID3夹爪<br/>(6.8V BusLinker供电 + 菊花链)"]
    PC["上位机 / 串口助手<br/>COM8 115200 8N1<br/>一键启动 / 监控 / 急停"]

    K230 -- "UART1 (PA9 RX, 115200)<br/>@T,...*XX 全景三色帧" --> MCU
    MCU -- "50Hz S曲线插值 PWM" --> PWM
    MCU -- "UART3 (PB2/PB3) + BSS138<br/>3.3V<->5V 单线半双工" --> BUS
    PC <--> |"UART0 (PA10/PA11 CH340)"| MCU
```

---

## 核心技术方案

### 1. 硬件零冲突引脚与单线半双工总线改造
- **主控引脚**：`UART0 (PA10/PA11)` PC 调试与 BSL、`UART1 (PA8/PA9)` K230 视觉、`UART3 (PB2/PB3)` 总线舵机、`TIMA1_CCP1 (PB18)` 底座 PWM、`TIMG0_CCP0 (PA12)` 大臂 PWM、`PA15/PA16` 软 I2C 预留 VL53L0X ToF。严格避让 `PA18(BSL)` 与 `PA19/20(SWD)`。
- **串行总线舵机半双工接入**：保留舵机 `+ / -` 接在 `BusLinker-V2.5` 取 `6.8 V` 动力电，单独挑出信号线 `S` 避免与板载 CH340 抢总线；经 **BSS138 双向电平转换模块**（5 V ↔ 3.3 V）后与 `PB2(TX)`、`PB3(RX)` 并接，并在固件中实现 **`EOT_DONE` 发送完秒切 `PB2` 高阻态**，安全完成单线半双工收发与位置/电压/温度回读。

### 2. 位置与运动控制算法（极坐标解耦 + 分段逆解）
- **横向视觉伺服闭环**：底座按 $\Delta\text{base} = -\operatorname{clamp}(0.70 \times (cx - 338),\; \pm 130)$ 迭代微调至 `338 ± 5 px`，直接用软件零成本抵消摄像头相对双爪的水平安装偏心。
- **固定视角三点分段线性逆解**：机械臂停在固定高位 `READY` 观察时，利用画面纵坐标 `cy` 与地面距离的单调对应关系，在实机标定的近/中/远三锚点（`NEAR cy=412 / MID cy=273 / FAR cy=127`）间做纯整数分段线性插值，吸收透视畸变与连杆非线性，微秒级算出 `(arm, id1, id2)`。
- **双关节解耦斜率与扩距重试**：利用实测贴桌平移比例 $\Delta\text{id1} \approx 0.58\,\Delta\text{arm}$，实现同点失败时 **后 2.5 cm → 前 2.5 cm → 后 4.2 cm → 前 4.2 cm** 无磕地双向重试（`RETRY_SWEEP`），并在 2 轮标准扫描无目标时自动抬头 `LOOKUP` 扩大视野补寻。
- **Smoothstep S 曲线消抖**：底部 25 kg 舵机采用纯整数 Q8→Q10 三次 S 曲线（$u' = 3u^2 - 2u^3$）柔启柔刹，配合开机 `1450 us` 软启动 2.2 秒缓升，显著抑制长力臂余振。

### 3. K230 抗干扰视觉流水线
- LAB 色彩空间抗顶光反光阈值 + `ROI = (12, 95, 528, 380)` 精准屏蔽右侧摆放区与机臂反光；
- 连通域宽/高 `> 115 px` 自动拆分紧挨同色双块（左右 / 前后 / 2×2 子区），避免抓空隙；
- 粘性追踪锁（`180 px / 1500 ms`）+ 三色独立稳帧确认（彻底避免微弱杂点打断低优先级颜色确认）。

---

## 目录结构

```text
├── 一键启动清桌.bat                   # Windows 双击一键启动自动分拣（按 Q/空格急停）
├── 一键急停.bat                       # Windows 双击立即卸力回 SAFE IDLE
├── docs/
│   ├── 项目实现与调试总结报告.md       # 完整工程总结报告（架构、算法、15项调试复盘与优化路线）
│   ├── 通信协议.md                    # K230 @T 协议与主控串口指令说明
│   └── calibration/                  # 实机舵机与 K230 LAB 阈值标定记录及截图
├── firmware/
│   ├── g3507_arm_sorter/             # ★ MSPM0G3507 最终量产固件 v2.17（main.c / sorter_logic / build.py / .hex）
│   ├── g3507_bus_test/               # 幻尔总线舵机协议库与单测固件
│   ├── g3507_tof_test/               # VL53L0X ToF 激光测距驱动
│   ├── keil/                         # MSPM0G3507 启动汇编与 MAIN-only 链接脚本
│   └── vendor/mspm0_sdk/             # TI DriverLib / CMSIS 离线编译子集
├── vision/
│   └── k230/color_detection.py       # ★ CanMV K230 最终三色识别与全景上报脚本
├── tests/
│   └── test_g3507_sorter.c           # C99 主机单元测试（覆盖插值、重试、2x2落点、S曲线、稳帧）
└── tools/
    ├── start_arm_clear.ps1           # 上位机串口自动清桌与实时急停控制脚本
    ├── bsl_flash_arm_sorter.py       # MAIN-only 安全 ROM BSL 烧录器（禁止写 NONMAIN + 片上 CRC32）
    └── k230_install_autoboot.py      # K230 /sdcard/main.py 脱机自启写入与 SHA-256 校验工具
```

---

## 快速上手

### 1. 运行已烧录整机
1. 接通 **12 V 总电源**（经降压模块输出约 `6.8 V` 供舵机与 BusLinker）；
2. **K230 独立接 5 V USB 供电**（通电 3 秒自动启动 `/sdcard/main.py` 亮屏识别）；
3. **MSPM0G3507 USB-C 接电脑**（`COM8`），双击 `一键启动清桌.bat`（或串口助手 `115200 8N1` 依次发送 `ENABLE` → `BUS 2 140 650` → `GOTO READY 2000` → `AUTO ON`）。

### 2. 重新编译与单元测试
```powershell
# 运行 C99 主机单元测试
gcc -std=c99 -Wall -Wextra -Werror tests/test_g3507_sorter.c firmware/g3507_arm_sorter/sorter_logic.c firmware/g3507_bus_test/bus_protocol.c -o tests/test_g3507_sorter.exe
.\tests\test_g3507_sorter.exe

# 使用 Keil ARMCLANG 编译并执行静态栈/镜像审计
python firmware/g3507_arm_sorter/build.py

# ROM BSL 安全烧录 MSPM0G3507（仅擦写 MAIN，严禁写 NONMAIN）
python tools/bsl_flash_arm_sorter.py --self-test
python tools/bsl_flash_arm_sorter.py --port COM8 --program

# 固化 K230 脱机自启
python tools/k230_install_autoboot.py --port COM7
```

---

更多架构细节、硬件排障与完整调试复盘请阅读：[项目实现与调试总结报告.md](docs/项目实现与调试总结报告.md)。
