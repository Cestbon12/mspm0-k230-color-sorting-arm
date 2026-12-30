# 第二只 PWM 舵机 PB19 独立测试

用 Keil5 打开 `joint2_pwm_test.uvprojx`，目标 `MSPM0G3507_Joint2PWM`。只配置 UART0 PA10/TX、PA11/RX（115200、8N1）以及 PB19/TIMG8_CCP1；不初始化 K230、UART3、总线舵机或 PB18，也不修改 PA19/SWD 引脚复用。工程引用原有 SDK、启动文件和 MAIN Flash scatter，不覆盖原固件。

上电 PB19 是低电平 GPIO、TIMG8 计数器停止，**不会自动发 PWM**。命令以 LF 或 CRLF 结束：

| 命令 | 行为 |
|---|---|
| `PING` | 回复 `PONG MSPM0G3507 JOINT2PWM` |
| `HELP` / `STATUS` | 查看说明或状态，不启动舵机 |
| `JOINT2 1500` | 仅 PB19 发 50Hz、1500µs；初期只接受 1450～1550µs |
| `OFF` | 停止计数并将 PB19 切为低电平 GPIO |

状态行以 `JOINT2PWM status=OFF pin=PB19 us=0 lease_ms=2000` 开头。最后一条有效 `JOINT2` 命令后 2000ms 自动 OFF；PING、STATUS 不续期。拒绝旧的 `BASE`、总线运动命令、越界数值和附加参数。

**首次 1500µs 仍可能让舵机大幅转动，不是已标定中位。** OFF 只是停止脉冲，不是断开舵机电源，舵机的保持/释放行为尚未验证。用户照片标 DC6～7.4V；此前 VADJ 显示 3.41V，当前供电尚未验收，不能直接据此开始动力测试。调试前需确认供电、共地以及机械运动空间。

PB19 在亚博 YB-MSA03-V1.0 核心板原理图中也连接 LCD 背光三极管；此测试要求不接 LCD。引脚依据 SDK `IOMUX_PINCM45_PF_TIMG8_CCP1=4`，计时依据 DriverLib `DL_TimerG_initPWMMode`。32MHz 总线时钟除以 32 得 1MHz，下数 LOAD=19999，compare=19999-us。初次启动从计数 0、输出低开始，下次重载形成首个完整脉冲；后续比较值在零事件更新。

当前仅完成实际 Keil 编译和电脑控制逻辑测试，**未烧录、未连接串口、未验证硬件波形或机械动作**。编译结果和 HEX 地址/哈希见 `compile_report.json`，构建日志见 `build.log`。硬件结果由主任务单独记录。

控制模块测试（GCC 路径依安装调整）：

```powershell
gcc -std=c99 -Wall -Wextra -Werror control.c test_control.c -o test_control.exe
./test_control.exe
```

测试涵盖严格命令、上下边界、越界与附加参数拒绝、停止、续期、2000ms 到期及毫秒计数回绕。主机测试不能证明定时器实际输出。
