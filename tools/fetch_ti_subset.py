"""Fetch a pinned, source-only subset of TI's public SDK; no installer is run."""
from pathlib import Path
import concurrent.futures, hashlib, json, re, urllib.request

REV = '20807db79aa17b49f87ab8ec87f6b6d63ee2cb32'
ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'firmware/vendor/mspm0_sdk'
BASE = 'https://raw.githubusercontent.com/TexasInstruments/mspm0-sdk/' + REV + '/'
op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
def get(path):
    target = DEST / path
    if not target.exists():
        try:
            data = op.open(BASE + path, timeout=30).read()
        except Exception:
            print('Download failed:', path, flush=True)
            raise
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    return path, target.read_bytes()

pending = set(['source/ti/devices/msp/msp.h',
 'source/ti/devices/msp/m0p/mspm0g350x.h',
 'source/ti/devices/msp/m0p/startup_system_files/keil/startup_mspm0g350x_uvision.s',
 'source/ti/driverlib/dl_uart_main.h', 'source/ti/driverlib/dl_uart.c',
 'source/ti/driverlib/dl_gpio.h', 'source/ti/driverlib/dl_timera.h',
 'source/ti/driverlib/dl_timer.c', 'source/ti/driverlib/m0p/dl_sysctl.h',
 'source/ti/driverlib/m0p/sysctl/dl_sysctl_mspm0g1x0x_g3x0x.c',
 'examples/nortos/LP_MSPM0G3507/driverlib/empty/keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx',
 'examples/nortos/LP_MSPM0G3507/driverlib/empty/keil/mspm0g3507.sct',
 'license_mspm0_sdk_2_11_00_07.txt', 'manifest_mspm0_sdk_2_11_00_07.html'])
done = {}
while pending:
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        results = list(pool.map(get, sorted(pending)))
    pending = set()
    for path, data in results:
        done[path] = hashlib.sha256(data).hexdigest()
        for inc in re.findall(r'#\s*include\s*[<"]([^">]+)', data.decode('utf-8', errors='ignore')):
            if inc in ('cmsis_ccs.h', 'cmsis_csm.h', 'cmsis_iccarm.h'): continue
            if inc.startswith('ti/'):
                if 'm0p/mspm0' in inc and 'mspm0g350x.h' not in inc: continue
                if 'm0p/sysctl/' in inc and 'mspm0g1x0x_g3x0x' not in inc: continue
                dep = 'source/' + inc
            elif inc.startswith(('core_cm0plus', 'cmsis_', 'mpu_')):
                dep = 'source/third_party/CMSIS/Core/Include/' + inc
            else: continue
            if dep not in done: pending.add(dep)
    print('Downloaded', len(done), 'files; pending', len(pending), flush=True)
(DEST / 'SOURCE_MANIFEST.json').write_text(json.dumps({'repository':'https://github.com/TexasInstruments/mspm0-sdk','commit':REV,'sha256':done}, indent=2), encoding='utf-8')
