# MSPM0G3507 硬件 BSL 策略模板（尚未写入）

入口是 `NONMAIN_BSL_ENABLED.syscfg`，面向亚博核心板 MSPM0G3507SPTR、LQFP-48(PT)。它是独立的 NONMAIN 配置源，没有关联机械臂 Keil 工程，没有生成烧录 HEX，也没有修改板子。

本次已用 Node 加载固定 SDK 提交的官方 NONMAIN JS，核对字段、类型、选项与默认引脚计算；结果在 `schema_check.json`。校验器只模拟最小设备上下文，**不是完整 SysConfig 生成，也没有生成/验证 NONMAIN CRC、编译或硬件验证**。本机工程包含的是裁剪 SDK，没有找到可直接运行的完整 SysConfig/SDK 元数据。

## 目标设置

| 字段 | 值及用途 |
|---|---|
| `bslMode` | `true`：允许进入 ROM BSL |
| `fastBootMode` | `false`：保留硬件触发检查 |
| `bslInvokePinCheck` | `true`：检查触发脚 |
| `bslDefaultInvokePin` | `true`：G3507 默认 PA18、高电平触发 |
| `uartTXPin` / `uartRXPin` | `PA10` / `PA11`，UART0 |
| `bslSecurityConfig` | `ignoreAlert`：错误密码告警不触发擦除或禁用 BSL |
| `bslAltConfig` / `bslFlashPluginEnable` | `false`：使用 ROM BSL |
| `swdEnable` / `debugAccessEnable` | `true` / `enabled`：保留开发和恢复通道 |
| `frMode` / `meMode` | `enabled`：保留恢复策略；不表示现在执行擦除 |
| `staticWriteProtectionMainLow/High` | `0xFFFFFFFF`：不新增 MAIN 静态写保护 |
| `staticWriteProtectionNonMain` | `false`：不新增 NONMAIN 静态写保护 |

G3507 的 ROM UART 实例固定为 UART0，初始波特率固定 9600、8N1。该器件在 SDK 中 `BSL_SUPPORT_UART_BAUD=false`，所以配置源没有虚构初始波特率字段。切入应用后，可分时复用 PA10/PA11 做 USB 调试和舵机命令；应用使用 UART0 本身不会关闭 ROM BSL。PA18 应专用于触发，避免外部负载改变其复位时电平；PA19/PA20 为 SWD 通道。

官方 getter 的离线结果为 PA18 高电平 `pinData0=0xA8`、`pinData1=0x12`；UART0 TX 为 PINCM21/mux2，RX 为 PINCM22/mux2。隐藏的自定义 `bslInvokePinLevel` 默认值不影响 `bslDefaultInvokePin=true` 的高电平语义，不要改写派生字段。

## 密码与恢复边界

配置源没有赋值任何密码字段，也不关闭 BSL 的密码检查。但**完整 SysConfig 生成仍会输出默认密码内容**；G3507 的 BSL 默认是 32 字节 `FF`。这不是读取、保留板上未知密码或其他现有 NONMAIN 设置。实际更新前必须核实目标现值和全部差异，不能把该模板直接当成“保留所有现值”的补丁。

FastBoot 启用会跳过引脚触发，只保留软件/DSSM 入口；彻底禁用 BSL 则连软件入口也关闭。如果板上入口已经关闭，**改电脑里的 `.syscfg` 无法经同一个失效 UART 入口自行写回**。当前旧应用没有串口调用 BSL 的命令，且板上真实 NONMAIN 尚未读出，不能断言故障一定由其策略造成。

本仓库现有 golden 和两份 PWM 候选 HEX 均只有 MAIN 地址；原工程没有 `boot_config.c` 或 NONMAIN 写入代码。此证据不等于已经读到板上 NONMAIN。

## 后续离线生成流程

1. 使用完整 MSPM0 SDK **2.11.00.07** 与官方 **SysConfig 1.28.x**，选设备 MSPM0G3507、LQFP-48(PT)，加载本 `.syscfg`。Keil 官方验证环境是 uVision5.38、ArmClang6.16+；当前旧工程编译器6.7不等于已满足此流程验证。
2. 在 Configuration NVM（模块 `/ti/driverlib/NONMAIN`）复核上表。生成 `boot_config.c`、`boot_config.h`；不要手改自动计算的 `bootCRC`、`bslCRC`，也不要把截图里的默认 CRC 填回来。
3. 在另建的离线评审工程中使用官方 NONMAIN linker 布局。参考 `reference/mspm0g3507.sct` 将 `.BCRConfig` 放 `0x41C00000`、`.BSLConfig` 放 `0x41C00100`；该文件仅供审查，没有接入机械臂工程。
4. 检查生成结构、保留字、密码、派生引脚、CRC 和最终 HEX/map 地址，确认完整 BCR/BSL 配置一致。擦除 NONMAIN 后缺失配置、错误 CRC 或供电中断可能使器件不可恢复。当前不执行 Factory Reset 或 NONMAIN 写入。

复跑本次字段检查：

```powershell
node firmware/bsl_policy/check_schema.cjs
```

## 来源

- [TI SDK 2.11.00.07 发布说明（依赖与兼容环境）](https://software-dl.ti.com/msp430/esd/MSPM0-SDK/2_11_00_07/release_notes_mspm0_sdk_2_11_00_07.html)
- [TI SysConfig 指南 §4.3（自动生成 BCR/BSL CRC）](https://software-dl.ti.com/msp430/esd/MSPM0-SDK/2_11_00_07/docs/english/tools/sysconfig_guide/doc_guide/doc_guide-srcs/sysconfig_guide.html)
- [TI G3507 数据手册 §8.33（默认 BSL 引脚与触发）](https://www.ti.com/lit/gpn/MSPM0G3507)
- [TI NONMAIN 指南 §3.1.5、§3.1.7、§4.3（策略及恢复限制）](https://www.ti.com/lit/pdf/slaaeo4)
- [固定 SDK 源提交](https://github.com/TexasInstruments/mspm0-sdk/tree/20807db79aa17b49f87ab8ec87f6b6d63ee2cb32)：`reference/SOURCE_MANIFEST.json` 记录每份原始参考源的路径、URL、SHA256；参考源码保留 TI 许可。
