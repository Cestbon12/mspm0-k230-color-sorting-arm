# 单只底座 PWM 舵机测试（独立工程）

编译入口 `base_pwm_test.uvprojx`，目标 `MSPM0G3507_BasePWM`。仅配置调试 UART0 PA10/PA11（115200 8N1）与 PB18/TIMA1_CCP1；不初始化 K230、UART3 或舵机总线，不修改 PA19/SWD IOMUX，不控制第二个 PWM 舵机。

上电 PB18 为低电平 GPIO，计数器停止，**没有自动 PWM**。命令以 LF/CRLF 结束：

| 命令 | 行为 |
|---|---|
| `PING` | 回复 `PONG MSPM0G3507 BASEPWM` |
| `HELP` / `STATUS` | 说明/状态，不启动 PWM |
| `BASE 1500` | 仅 PB18 输出 50Hz、1500µs（允许 1450～1550µs） |
| `OFF` | 停止计数并把 PB18 强制低电平 |

最后一条有效 BASE 后 2000ms 自动 OFF；PING/STATUS 不续期。初始 1500µs **不是已标定安全中位**，不保证当前机械结构可直接到达。OFF 只是停止控制脉冲，不等同断动力电源，不能保证舵机释放或机械臂保持。

仅用于已核对的普通 PWM 舵机，不能接总线舵机信号。用户照片的绿色 20kg 舵机标签标 DC6～7.4V；首次实际测试仍需量测电源、确认共地、支撑机械臂并隔离其他舵机。不能从 VADJ 的丝印推断输出电压。

本目录为独立候选固件；不覆盖原 `firmware/src`、`include`、原 HEX 或下载器哈希。编译通过和电脑控制模块测试不代表已测量 PWM 波形或已运行机械臂。具体硬件验收由主任务记录，禁止自动下载。

本机控制模块测试示例（GCC 路径依本机安装）：

```powershell
gcc -std=c99 -Wall -Wextra -Werror control.c test_control.c -o test_control.exe
./test_control.exe
```

定时器为内部 32MHz / 32 = 1MHz，下数周期 20000µs；LOAD=19999 时高电平、compare=19999-us 时低电平。首次启动从计数0开始，输出初始低，下一次重载形成完整首脉冲；后续比较值在零事件更新。

依据：TI SDK DriverLib `DL_Timer_initPWMMode` 的边沿对齐模式和 TI MSPM0G3507 数据手册的 PB18/TIMA1_C1 引脚复用。
