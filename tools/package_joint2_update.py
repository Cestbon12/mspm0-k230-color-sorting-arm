"""Stage the reviewed PB19 update, optionally copy into the existing desktop pack."""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
STAGE = ROOT / 'deliverables/PB19_Update_20261116'
DESKTOP = Path(r'C:\Users\airrr\Desktop\机械臂项目代码_20261103')
FILES = [
    *['firmware/joint2_pwm_test/' + name for name in (
        'joint2_pwm_test.uvprojx', 'main.c', 'control.c', 'control.h',
        'test_control.c', 'README.md', 'compile_report.json', 'build.log',
        'Objects/joint2_pwm_test.hex')],
    *['tools/' + name for name in ('joint2_pwm_flash.py', 'joint2_pwm_check.ps1',
        'usb_boot_observe.ps1', 'buslinker_readonly.ps1')],
    *['docs/testing/' + name for name in ('2026-11-16舵机接线核对.md',
        '2026-11-16下载通道对照.md', 'STLink接线与检测.md', 'BusLinker电脑只读检查.md')],
    *['docs/testing/board_results_20261116/' + name for name in (
        'uart_return_usb.json', 'boot_observe_app_restarted.json',
        'boot_observe_long_reset.json')],
]

STATUS = '''2026-11-16 当前状态：PB19 第二关节测试

已准备：Keil5 工程 firmware/joint2_pwm_test/joint2_pwm_test.uvprojx。
目标 MSPM0G3507_Joint2PWM，PB19/TIMG8_CCP1，50Hz；上电不输出PWM。
Keil实际编译0错误0警告；38项电脑控制测试通过。
HEX位于同工程 Objects/joint2_pwm_test.hex。

尚未完成：新程序没有烧入MCU，没有任何舵机运动实测。
板上仍是原 robot bench v2.1，motion=0 armed=0 bus=0。
USB COM5的PING/STATUS双向收发通过；短复位及长复位后均启动旧程序，BSL入口待检查。
目前停止重复按键。可见PA10/PA11四针是串口H8，SWD另有背面H7（PA19/PA20），不能混接。

代码和运行软件：
- firmware/joint2_pwm_test：C源代码，用Keil5编译，编译后的HEX烧入MSPM0G3507运行。
- tools/joint2_pwm_flash.py：电脑Python运行；默认只检查HEX，显式--program才尝试下载。
- tools/joint2_pwm_check.ps1：电脑PowerShell运行，仅查询新程序的PING/STATUS和启动OFF。
- tools/usb_boot_observe.ps1：电脑PowerShell运行，记录启动，不解锁/擦写Flash。
- tools/buslinker_readonly.ps1：电脑PowerShell运行，默认离线；仅准备传统总线读位置检查，硬件尚未试。
- K230训练程序没有更改。原基础工程和PB18底座工程保留。

接线：第二只PWM信号PB19；BusLinker TX到PA13、RX到PA14、GND共地，后续对应UART3。
两只绿色PWM舵机标签DC6～7.4V；VADJ此前3.41V，还没验收调好，不能软件设定此电源板电压。
BusLinker Vin当前接12V直出，上方三只铭牌和额定电压待核实；不能据调试板可接12V就认定舵机可接。
当前12V保持断开，不发送JOINT2运动命令。1500微秒只是行程中点，首次可能大角度转动。

详细状态和日志见 docs/testing/2026-11-16下载通道对照.md。
本更新为原桌面项目的补充包，不是可单独脱离原vendor和keil启动文件的完整工程。
'''


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--copy-desktop', action='store_true')
    args = parser.parse_args()
    STAGE.mkdir(parents=True, exist_ok=True)
    items = {}
    for relative in FILES:
        source = ROOT / relative
        target = STAGE / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        items[relative] = digest(target)
    note = STAGE / '20261116_当前状态.txt'
    note.write_text(STATUS, encoding='utf-8-sig')
    items[note.name] = digest(note)
    manifest = STAGE / 'PB19_UPDATE_MANIFEST_20261116.json'
    manifest.write_text(json.dumps({'date': '2026-11-16', 'flashed': False,
        'motion_tested': False, 'requires_existing_desktop_pack': True,
        'files_sha256': items}, ensure_ascii=False, indent=2), encoding='utf-8')
    if args.copy_desktop:
        if not (DESKTOP / 'PACKAGE_MANIFEST.json').is_file():
            raise RuntimeError('Expected existing desktop source pack was not found')
        backup = DESKTOP / '_updates_backup' / datetime.now().strftime('%Y%m%d_%H%M%S')
        for relative in [*items, manifest.name]:
            source = STAGE / relative
            target = (DESKTOP / relative).resolve()
            if not target.is_relative_to(DESKTOP.resolve()):
                raise RuntimeError('Destination outside desktop source pack')
            if target.exists() and digest(target) != digest(source):
                saved = backup / relative
                saved.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(target, saved)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            if digest(target) != digest(source):
                raise RuntimeError('Copy verification failed: ' + relative)
        print('DESKTOP_UPDATED_AND_HASH_VERIFIED:', DESKTOP)
    print('UPDATE_STAGED:', STAGE, 'files=', len(items) + 1)


if __name__ == '__main__':
    main()
