"""Create a self-contained MAIN-flash bring-up package; never flashes hardware."""
from pathlib import Path
import hashlib
import json
import shutil
import struct
import xml.etree.ElementTree as ET
import zipfile

ROOT = Path(__file__).resolve().parents[1]
NAME = 'MSPM0_FirstBringup_20261101'
DEST = ROOT / 'deliverables' / NAME


from hex_image import check_hex


def copy(relative):
    source = ROOT / relative
    target = DEST / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def main():
    log = (ROOT / 'firmware/keil/build.log').read_text(encoding='utf-8', errors='replace')
    assert '0 Error(s), 0 Warning(s)' in log and 'Code=14228' in log, 'Rebuild current firmware first'
    hex_report = check_hex(ROOT / 'firmware/keil/Objects/robot_mspm0.hex')
    DEST.mkdir(parents=True, exist_ok=False)  # Never replace a user's edited delivery.
    shutil.copytree(ROOT / 'firmware', DEST / 'firmware', ignore=shutil.ignore_patterns(
        'Objects', 'Listings', 'DebugConfig', 'RTE', '*.uvguix.*', '*.log', '__pycache__'))
    for rel in ('firmware/keil/Objects/robot_mspm0.hex', 'firmware/keil/Objects/robot_mspm0.axf',
                'firmware/keil/Listings/robot_mspm0.map', 'firmware/keil/build.log',
                'docs/testing/实物接线与首次烧录.md', 'docs/testing/MSPM0首次联调.md',
                'docs/testing/无舵机演练使用说明.md', 'docs/testing/无舵机演练日志.txt',
                'docs/testing/USB_BSL下载准备.md', 'docs/testing/USB连接检查.md',
                'docs/testing/BSL检测结果.json', 'docs/testing/STLink接线与检测.md',
                'tools/stlink_probe.ps1', 'tools/检查STLink下载器.bat',
                'tools/检测STLink主控连接_不烧录.bat', 'tools/openocd/mspm0_stlink.cfg',
                'tools/bsl_probe.ps1', 'tools/检测USB下载通道.bat',
                'tools/serial_monitor.ps1', 'tools/serial_monitor.json', 'tools/打开COM8串口查看.bat',
                'tools/check_bench_uart.ps1', 'tools/烧录后检查串口.bat',
                'tools/check_bench_flow.ps1', 'tools/板端三色流程自检_不动舵机.bat',
                'tools/bsl_direct.py', 'tools/serial_bridge.ps1', 'tools/bsl_diagnose.py',
                'tools/USB直接烧录_自动等待BSL.bat', 'tools/只校验并启动_不重写.bat',
                'tools/package_bringup.py', 'tools/hex_image.py', 'tests/test_bsl_direct.py',
                'docs/testing/2026-11-03恢复烧录记录.md',
                'docs/testing/USB_BSL历史记录_20261102.md',
                'docs/testing/交付包说明.md',
                'tools/uniflash_bsl.ps1', 'tools/首次USB烧录.bat', 'tools/检查下载配置_不烧录.bat',
                'tools/uniflash/config.json', 'tools/uniflash/MSPM0G3507_BSL.ccxml',
                'tools/uniflash/manual_bsl_dss.js',
                'tools/uniflash/logs/offline_settings.txt',
                'docs/通信协议.md', 'hardware/wiring/MSPM0G3507接线.md',
                'tests/test_protocols.c', 'tests/test_workflow.c'):
        copy(rel)
    for folder in ('tools/bsl_direct_logs', 'tools/driver_recovery',
                   'docs/testing/board_results_20261103'):
        shutil.copytree(ROOT / folder, DEST / folder,
                        ignore=shutil.ignore_patterns('__pycache__'))
    shutil.copytree(ROOT / 'tools/downloads/openocd_f13e839',
                    DEST / 'tools/downloads/openocd_f13e839',
                    ignore=shutil.ignore_patterns('*.tar.gz'))
    shutil.copytree(ROOT / 'tools/openocd/logs', DEST / 'tools/openocd/logs')
    pack = ROOT / 'tools/downloads/TexasInstruments.MSPM0G1X0X_G3X0X_DFP.1.3.1.pack'
    assert hashlib.sha256(pack.read_bytes()).hexdigest() == '071bd317fc0f152ded6b2ae594d79c6fc5eb9952370526b4c14ef5b3b9807860'
    (DEST / 'device_pack').mkdir()
    shutil.copy2(pack, DEST / 'device_pack' / pack.name)
    shutil.copy2(ROOT / 'docs/testing/交付包说明.md', DEST / '先读我_接线与烧录.txt')
    shutil.copy2(ROOT / 'docs/testing/交付包说明.md', DEST / 'README.md')
    (DEST / 'build_report.txt').write_text(
        'Client date: 2026-11-03\nFirmware: robot bench v2.1\n'
        'Board PASS: 16KiB MAIN CRC 9F28C009, all sixteen 1KiB sector CRCs, application start.\n'
        'Board PASS: COM8 115200 PING/STATUS; RED/LEFT GREEN/CENTER BLUE/RIGHT each seven simulated steps.\n'
        'Outputs remain motion=0 armed=0 bus=0; actual servos and K230 link untested.\n'
        'Initial post-write CRC mismatch retained in logs; later fresh-session verification passed without rewriting.\n'
        'BSL uploader offline tests: 10 PASS; default transport Windows .NET.\n'
        'ST-Link V2J37S7 detected. OpenOCD f13e839 offline configuration PASS; target IDCODE not readable yet.\n'
        'UniFlash 9.7.0 installed; CLI offline settings checked; GUI device list unresolved.\n'
        'Build host: MDK 5.24a / Arm Compiler 6.7; below TI supported minimum.\n'
        'Native tests: protocol 65 PASS; workflow 134 PASS; shared DLL demo PASS.\n'
        'HEX validation: checksums, MAIN-only addresses, stack and reset vector PASS.\n'
        + json.dumps(hex_report, indent=2) + '\n\n' + log, encoding='utf-8')
    project = DEST / 'firmware/keil/robot_mspm0.uvprojx'
    for elem in ET.parse(project).findall('.//FilePath'):
        assert (project.parent / elem.text.replace('\\', '/')).resolve().is_file(), elem.text
    # Confirm the packaged defaults, not only their description.
    config = (DEST / 'firmware/include/app_config.h').read_text()
    assert '#define MOTION_OUTPUT_ENABLE 0' in config and '#define BUS_PROTOCOL_CONFIRMED 0' in config
    hashes = {p.relative_to(DEST).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(DEST.rglob('*')) if p.is_file()}
    (DEST / 'SHA256SUMS.json').write_text(json.dumps(hashes, ensure_ascii=False, indent=2), encoding='utf-8')
    archive = DEST.with_suffix('.zip')
    with zipfile.ZipFile(archive, 'x', zipfile.ZIP_DEFLATED) as z:
        for p in sorted(DEST.rglob('*')):
            if p.is_file(): z.write(p, NAME + '/' + p.relative_to(DEST).as_posix())
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
    print(json.dumps(hex_report))
    print('Packaged', len(hashes), 'files. Project source references and ZIP CRC verified.')
    print('Folder:', DEST)
    print('ZIP:', archive)


if __name__ == '__main__':
    main()
