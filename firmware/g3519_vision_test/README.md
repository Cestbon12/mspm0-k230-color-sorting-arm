# G3519 视觉串口测试

`simulate.py` 把 K230 发送脚本生成的实际字节交给主控使用的 C 解析器。用 `python -B firmware/g3519_vision_test/simulate.py` 在电脑上运行。测试覆盖三种颜色、坐标边界、错误校验、非法字段和坏帧后的恢复。

`k230_coordinate_test.py` 在 CanMV IDE 临时运行时，每秒发送一条模拟记录，共发送九条。帧格式为 `TEST,RED,55,90*60\n`。坐标单位是毫米，范围为 X 0–110、Y 0–180。`60` 是星号前 ASCII 字节的 XOR 校验值。

运行 `python -B firmware/g3519_vision_test/build_keil.py` 构建主控固件。脚本复用课堂包的 A22 版 OLED 驱动和 TI 官方 G3519 启动文件，使用仓库下 `tools/build/g3519_toolchain/mspm0-sdk` 的 SDK 与本机 Keil Arm Compiler 6。`--sdk`、`--keil-bin`、`--classroom` 可指定其他位置。输出 `tools/build/g3519_vision_firmware/g3519_vision_rx.hex`。构建脚本检查地址均为 MAIN Flash，并核验向量表和 HEX 校验和。

`main.c`、`vision_test_frame.c` 和 `keil_board/` 是板端入口。OLED 显示颜色、X/Y、收包计数和超时状态。只有 UART3 接收与 OLED 初始化。`vision_rx.syscfg` 保留为 SysConfig 方案。

用 UniFlash 的 `MSPM0Gx51x(Bootloader)` 配置下载。`MSPM0Gx51x_BSL.ccxml` 可直接导入。擦除模式选择 `Erase main memory only`，校验选择 `Automatic verification based on the given firmware image`。舵机动力断开，主控复位后先确认 OLED 标题为 `G3519 VISION RX`，再接入 K230 测试发送。

课堂板当前若显示 `K230 RX ONLY`，先使用课堂包里的 `k230_link_test.py` 验证 `PING`/`PONG` 握手。握手和坐标测试对应各自的主控程序。

按课堂包的 UART3 接线，K230 IO9 TX 到 G3519 A25 RX，两板共地，串口设为 115200 8N1。双向握手还要接 G3519 A26 TX 到 K230 IO10 RX。OLED 的时钟脚按课堂包 A22 版接线。
