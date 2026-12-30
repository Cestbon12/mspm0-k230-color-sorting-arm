"""Create a source-focused review/GitHub snapshot; never accesses hardware."""
from pathlib import Path
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'deliverables/ColorSort_MSPM0_K230_Source_20261103'


def main():
    DEST.mkdir(parents=True, exist_ok=False)
    sources = {}

    def copy(relative, target=None):
        source = ROOT / relative
        target = target or relative
        destination = DEST / target
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
        sources[target] = relative

    def tree(relative):
        for source in sorted((ROOT / relative).rglob('*')):
            if source.is_file() and '__pycache__' not in source.parts and source.name != '.gitkeep':
                copy(source.relative_to(ROOT).as_posix())

    for folder in ('firmware/src', 'firmware/include', 'firmware/lib', 'firmware/vendor'):
        tree(folder)
    for file in ('robot_mspm0.uvprojx', 'robot_mspm0.sct', 'startup_mspm0g350x_uvision.s',
                 'Objects/robot_mspm0.hex'):
        copy('firmware/keil/' + file)
    copy('firmware/README.md')
    copy('docs/桌面先看我.txt', '00_先看我.txt')
    copy('docs/testing/源码包验证_20261103.md')
    for file in ('camera_check.py', 'auto_calibrate.py', 'color_detection.py'):
        copy('vision/k230/' + file)
    for file in ('servo_probe.py', 'scan_color.py'):
        copy('vision/k230/' + file, 'vision/k230/archive_k230_pwm/' + file)
    for file in ('bsl_direct.py', 'serial_bridge.ps1', 'hex_image.py', 'bsl_diagnose.py',
                 'check_bench_uart.ps1', 'check_bench_flow.ps1', 'serial_monitor.ps1',
                 'serial_monitor.json', 'build_robot_sim.py', 'robot_sim.py',
                 'robot_sim_backend.c', 'k230_sender.py', 'run_pc_checks.py',
                 'USB直接烧录_自动等待BSL.bat', '只校验并启动_不重写.bat',
                 '烧录后检查串口.bat', '板端三色流程自检_不动舵机.bat',
                 '打开无舵机演练.bat', '打开COM8串口查看.bat'):
        copy('tools/' + file)
    for file in ('test_protocols.c', 'test_workflow.c', 'test_bsl_direct.py'):
        copy('tests/' + file)
    for file in ('代码导航.md', '软件与运行方式.md', 'GitHub上传说明.md', '通信协议.md',
                 'testing/USB_BSL下载准备.md', 'testing/2026-11-03恢复烧录记录.md',
                 'testing/实物接线与首次烧录.md', 'testing/MSPM0首次联调.md',
                 'testing/无舵机演练使用说明.md', 'testing/STLink接线与检测.md'):
        copy('docs/' + file)
    tree('docs/testing/board_results_20261103')
    copy('tools/bsl_direct_logs/20261103_122712.json',
         'docs/testing/board_results_20261103/program_attempt.json')
    copy('hardware/wiring/MSPM0G3507接线.md')

    def write(name, text):
        p = DEST / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding='utf-8')

    write('tools/uniflash/config.json', json.dumps({
        'firmware_sha256': json.loads((ROOT / 'tools/uniflash/config.json').read_text())['firmware_sha256'],
        'note': 'Approved bench image only. Folder name retained for compatibility; no UniFlash dependency.'
    }, indent=2) + '\n')
    write('requirements-pc-optional.txt', '# Only needed for k230_sender.py serial output or optional pyserial BSL transport.\npyserial==3.5\n')
    write('.gitattributes', '* text=auto eol=lf\n*.bat text eol=crlf\n*.hex binary\n*.png binary\n*.zip binary\n')
    write('.gitignore', '''__pycache__/
*.py[cod]
.venv/
.env
.env.*
!.env.example
*.uvguix.*
*.uvoptx
**/Listings/
**/DebugConfig/
**/RTE/
**/Objects/*
*.o
*.obj
*.exe
*.dll
*.axf
*.elf
*.hex
*.bin
*.map
*.log
*.build_log.htm
*.sct
!firmware/keil/robot_mspm0.sct
!firmware/vendor/**/mspm0g3507.sct
!firmware/keil/Objects/robot_mspm0.hex
tools/build/
tools/downloads/
tools/python_deps/
tools/driver_recovery/
tools/bsl_direct_logs/
tools/last_*.json
docs/testing/无舵机演练日志.txt
deliverables/
.DS_Store
Thumbs.db
''')
    write('README.md', '''# 红绿蓝分拣机械臂：MSPM0G3507 + K230

源码整理快照：2026-11-03。主控已烧录并运行 **robot bench v2.1**，整段/分段 CRC、调试串口和三色七步模拟通过。实际舵机动作、整臂标定、视觉到抓取闭环尚未完成。

## 先打开这几份文件

- [每个环节的重要代码](docs/代码导航.md)
- [软件与运行方式](docs/软件与运行方式.md)
- [GitHub 上传说明](docs/GitHub上传说明.md)
- [通信协议](docs/通信协议.md) 和 [接线说明](hardware/wiring/MSPM0G3507接线.md)
- [实物验收记录](docs/testing/2026-11-03恢复烧录记录.md)

| 想做什么 | 打开什么 | 使用软件/实际运行位置 |
|---|---|---|
| 查看或修改主控代码 | `firmware/keil/robot_mspm0.uvprojx` | Keil5 编辑/编译；固件运行在 MSPM0 |
| 查看摄像头识别代码 | `vision/k230/color_detection.py` | CanMV IDE K230；程序运行在 K230 |
| 电脑上演练流程 | `tools/打开无舵机演练.bat` | Python 3 + MinGW GCC；运行在电脑 |
| 复测已烧录的主控 | `tools/板端三色流程自检_不动舵机.bat` | PowerShell 7；需要主控 USB |
| 重新下载主控固件 | `tools/USB直接烧录_自动等待BSL.bat` | Python 3 + PowerShell 7/.NET；USB BSL |
| 运行离线测试 | `python tools/run_pc_checks.py` | 电脑上的 Python + GCC，不连接板子 |

## 文件夹

```text
firmware/
  keil/       Keil 工程、启动汇编、链接文件、已实测 HEX
  src/        主控入口、外设驱动、模拟流程、关节配置
  include/    接口和参数头文件
  lib/        K230 协议解析、幻尔总线协议
  vendor/     必要 TI/CMSIS 源码及许可
vision/k230/  相机自检、阈值标定、颜色识别
  archive_k230_pwm/  旧 K230 控云台试验，非当前入口
tools/        电脑模拟、串口、烧录、测试工具
tests/        C/Python 离线测试
docs/         代码导航、软件说明、协议、验收记录
hardware/     接线说明
```

当前默认 `MOTION_OUTPUT_ENABLE=0`、`BUS_PROTOCOL_CONFIRMED=0`。`START RED/GREEN/BLUE` 是模拟流程，不会驱动机械臂。不要只把两个开关打开就当作标定完成。

K230 源码本次只收录，未写入或运行 K230。当前识别主线使用 `@T` 协议，主控为 MSPM0；某些旧脚本注释中的 STM32 是早期名称，不能照其旧引脚接线。

这是便于查看和上传 GitHub 的源码目录，没有自动上传。原工作区继续保留，后续选择一个目录统一开发，避免双份混改。打包信息在 `PACKAGE_MANIFEST.json`，第三方说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
''')
    write('vision/k230/README.md', '''# K230 视觉代码

用 **CanMV IDE K230** 打开，实际运行在 K230 板子；不是电脑 Python，也不是 Keil 工程。

1. `camera_check.py`：相机与显示自检。
2. `auto_calibrate.py`：真实物品/现场光照采样，得到 LAB 阈值；现场效果待验证。
3. `color_detection.py`：识别红绿蓝、稳定判断、像素坐标和 `@T` 串口帧。默认 UART_ENABLED=False。

当前接收主控为 **MSPM0G3507**。预留 UART1：主控 PA18=RX、PA17=TX；K230 GPIO9/10 仍须对照实际板型确认，不能沿用旧 STM32 PA2/PA3 接线。参见 [接线表](../../hardware/wiring/MSPM0G3507接线.md) 和 [通信协议](../../docs/通信协议.md)。

本次只复制现有 Python 文件，未修改其字节内容，也未连接 K230。文件里的某些 STM32 注释及扫描提示来自旧阶段，不能作为当前硬件接线依据。

`archive_k230_pwm/` 保存旧的扫描/引脚试探代码，仅供追溯，不运行。当前方案由 MSPM0 驱动云台，扫描、相机标定和自动抓取闭环还未实现。
''')
    write('vision/k230/archive_k230_pwm/README.md', '''# 旧方案归档：不要作为当前运行入口

`servo_probe.py` 会试探 K230 GPIO 并输出 PWM；`scan_color.py` 会驱动 K230 云台并使用旧 `@C` 报文。二者都不是当前 MSPM0 控制云台、`@T` 数据协议的主线。

原文件字节保留，便于追溯；其中的预设角度、电源、引脚与“不碰限位”等注释未在现有机械臂上验证。不要按该脚本直接接线或运行。当前运行入口在上一级 README。
''')
    write('THIRD_PARTY_NOTICES.md', '''# 第三方来源与许可

`firmware/vendor/mspm0_sdk/` 是 TI MSPM0 SDK 的最小源码子集，版本/提交和原文件 SHA256 记录在 SOURCE_MANIFEST.json。版权和许可原样保留；详见 license_mspm0_sdk_2_11_00_07.txt、manifest_mspm0_sdk_2_11_00_07.html 及源文件头。

`firmware/keil/startup_mspm0g350x_uvision.s` 基于 TI 启动文件，栈预留改为 2048 字节，保留原版权。CMSIS 代码保留 Arm 原始许可。

Keil、CanMV IDE、TI 设备包、Python、GCC、PowerShell 以及可选 pySerial 需按各自许可安装；没有把这些安装程序或系统驱动打包。

项目自有代码尚未单独选择开源许可证，本次没有擅自套用 MIT/GPL。公开仓库之前可按实际需求补充 LICENSE，不能用它覆盖第三方许可证。
''')
    # Correct historical diagnostic-file location in this source snapshot only.
    log = DEST / 'docs/testing/2026-11-03恢复烧录记录.md'
    log.write_text(log.read_text(encoding='utf-8').replace(
        'tools/bsl_direct_logs/20261103_122712.json',
        'board_results_20261103/program_attempt.json'), encoding='utf-8')
    write('docs/目录与代码存放规范.md', '''# 目录规范

主控 MSPM0G3507 C/H 放 firmware；视觉板 K230 Python 放 vision/k230；电脑工具放 tools；测试放 tests；说明放 docs；接线放 hardware。完整导航见 [代码导航](代码导航.md)。

Keil 工程使用相对路径，保留目录结构。旧 K230 PWM 试验放 archive_k230_pwm，不与现行识别入口混用。自动生成的缓存和编译产物按 .gitignore 排除；已验收 HEX 作为一个例外保留。下载器安装包、驱动、个人 IDE 布局和旧仓库 .git 不属于源码。
''')

    project = DEST / 'firmware/keil/robot_mspm0.uvprojx'
    for element in ET.parse(project).findall('.//FilePath'):
        assert (project.parent / element.text.replace('\\', '/')).is_file(), element.text
    for source, dest in ((ROOT / 'firmware/src', DEST / 'firmware/src'),
                         (ROOT / 'firmware/include', DEST / 'firmware/include')):
        for p in source.rglob('*'):
            if p.is_file() and p.name != '.gitkeep':
                assert p.read_bytes() == (dest / p.relative_to(source)).read_bytes()
    # No serial numbers, Windows account paths or installed driver data in config.
    assert 'C:/Users/' not in (DEST / 'tools/uniflash/config.json').read_text()
    manifest = {'snapshot_date': '2026-11-03', 'main_mcu': 'MSPM0G3507',
                'firmware': 'robot bench v2.1', 'original_files': sources,
                'sha256': {p.relative_to(DEST).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in sorted(DEST.rglob('*')) if p.is_file()}}
    write('PACKAGE_MANIFEST.json', json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print('Created source folder:', DEST)
    print('Files:', len(manifest['sha256']) + 1, '(ZIP is created after validation)')


if __name__ == '__main__':
    main()
