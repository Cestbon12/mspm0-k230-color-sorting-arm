"""Package the reviewed MAIN revision and isolated BSL policy for local review."""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
NAME = 'MSPM0G3507_BSL配置修订_20261117'
STAGE = ROOT / 'deliverables' / NAME
DESKTOP = Path(r'C:\Users\airrr\Desktop') / NAME
DIRECTORIES = ['firmware/src', 'firmware/include', 'firmware/lib',
    'firmware/vendor', 'firmware/bsl_policy',
    'firmware/archive/20261103_robot_bench_v2_1']
FILES = ['README.md', 'hardware/wiring/MSPM0G3507接线.md',
    *['firmware/keil/' + name for name in ('robot_mspm0.uvprojx',
        'startup_mspm0g350x_uvision.s', 'robot_mspm0.sct',
        'Objects/robot_mspm0.hex', 'Listings/robot_mspm0.map', 'build_v2_2.log')],
    *['tools/' + name for name in ('uniflash_bsl.ps1',
        'uniflash/config.json', 'uniflash/MSPM0G3507_BSL.ccxml',
        'uniflash/manual_bsl_dss.js', 'uniflash/logs/offline_settings.txt')],
    *['docs/testing/' + name for name in ('2026-11-17_BSL配置修订说明.md',
        '2026-11-17_MAIN引脚修订.md', '2026-11-17_TI_UniFlash.md')],
    'docs/testing/board_results_20261117/uart_after_ti_attempt.json',
    'docs/testing/board_results_20261117/ti_main_attempt.txt']
NOTE = '''# MSPM0G3507 BSL配置修订 — 2026-11-17

当前：配置源已准备，MAIN v2.2已编译0错误0警告；本轮没有烧录，未改板上NONMAIN。

先看 docs/testing/2026-11-17_BSL配置修订说明.md。

- Keil主工程：firmware/keil/robot_mspm0.uvprojx。
- SysConfig策略：firmware/bsl_policy/NONMAIN_BSL_ENABLED.syscfg。
- 生成环境：完整MSPM0 SDK2.11.00.07 + SysConfig1.28.x。本包为裁剪SDK，尚未完整生成NONMAIN CRC/HEX。
- PA18专用于BSL触发；USB调试PA10/11保留；K230 PA8/9；BusLinker PA14TX/PA13RX。
- 普通MAIN HEX不包含NONMAIN；BSL策略独立保存，不自动链接，不执行Factory Reset。
- 当前仅电脑文件变化，若板上BSL入口已关，改文件不能通过失效UART入口自行恢复。

本机官方软件：C:/ti/uniflash_9.7.1；当前COM8已核实MSPM0响应，9600、MAIN-only、自动校验已离线检查。
检查_TI配置_不烧录.bat 只用COM9999离线检查；TI_官方MAIN下载.bat才会等待人工BSL并写MAIN。
下载器使用TI官方DSS/驱动，不使用本包未包含的Python协议下载器。
下载MAIN不等于更改NONMAIN策略。今天一次官方下载报Unknown Baud Rate而失败，没有v2.2成功记录；失败后旧应用串口复查通过。
当前12V动力保持断开，不发舵机动作。动作输出和总线协议开关仍为0。

旧v2.1已在firmware/archive归档。PB18/PB19单舵机工程仍保留于原桌面总项目，没有在本包中冒充v2.2。
'''


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--copy-desktop', action='store_true')
    args = parser.parse_args()
    relative_files = set(FILES)
    for directory in DIRECTORIES:
        for source in (ROOT / directory).rglob('*'):
            if source.is_file() and '__pycache__' not in source.parts:
                relative_files.add(source.relative_to(ROOT).as_posix())
    STAGE.mkdir(parents=True, exist_ok=True)
    for relative in sorted(relative_files):
        target = STAGE / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / relative, target)
    (STAGE / '00_配置说明.md').write_text(NOTE, encoding='utf-8-sig')
    for name, flag in [('检查_TI配置_不烧录.bat', ''), ('TI_官方MAIN下载.bat', ' -Program')]:
        bat = '@echo off\r\nsetlocal\r\nset "TASK_PS=%ProgramFiles%\\PowerShell\\7\\pwsh.exe"\r\n'
        bat += 'if not exist "%TASK_PS%" set "TASK_PS=%SystemRoot%\\System32\\WindowsPowerShell\\v1.0\\powershell.exe"\r\n'
        bat += '"%TASK_PS%" -NoLogo -NoProfile -File "%~dp0tools\\uniflash_bsl.ps1"' + flag + '\r\npause\r\n'
        (STAGE / name).write_bytes(bat.encode('ascii'))
    ps_path = STAGE / 'tools/uniflash_bsl.ps1'
    ps_path.write_text(ps_path.read_text(encoding='utf-8-sig'), encoding='utf-8-sig')
    project = STAGE / 'firmware/keil/robot_mspm0.uvprojx'
    tree = ET.parse(project).getroot()
    for node in tree.findall('.//FilePath') + tree.findall('.//ScatterFile'):
        if node.text and not (project.parent / node.text).is_file():
            raise RuntimeError('Missing project dependency: ' + node.text)
    records = {p.relative_to(STAGE).as_posix(): sha(p)
        for p in STAGE.rglob('*') if p.is_file() and p.name != 'REVISION_MANIFEST.json'}
    manifest = {'date': '2026-11-17', 'main_compiled': True, 'flashed': False,
        'nonmain_generated': False, 'nonmain_written': False, 'files_sha256': records}
    (STAGE / 'REVISION_MANIFEST.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
    if args.copy_desktop:
        DESKTOP.mkdir(parents=True, exist_ok=True)
        for source in STAGE.rglob('*'):
            if not source.is_file():
                continue
            target = (DESKTOP / source.relative_to(STAGE)).resolve()
            if not target.is_relative_to(DESKTOP.resolve()):
                raise RuntimeError('Invalid desktop target')
            if target.exists() and sha(target) != sha(source):
                raise RuntimeError('Refusing to overwrite a different desktop revision: ' + str(target))
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            if sha(source) != sha(target):
                raise RuntimeError('Copy checksum mismatch')
        print('DESKTOP_REVISION_VERIFIED:', str(DESKTOP))
    print('STAGED:', str(STAGE), 'files=', len(records) + 1)


if __name__ == '__main__':
    main()
