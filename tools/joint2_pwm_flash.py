"""Flash only the reviewed boot-OFF PB19 image; never sends PWM commands."""
from pathlib import Path
import argparse
import hashlib
import json
import struct
import time
from bsl_direct import BSL, DotNetSerial, ROOT, SIZE, program_image, unlock, verify_image
from hex_image import check_hex

APPROVED_SHA256 = '8b3b5128b94aaa6ff5c9b75149ac7fcf8e8c2600f37b939ce89ba04b860abf0a'


def checked_joint2_image():
    path = ROOT / 'firmware/joint2_pwm_test/Objects/joint2_pwm_test.hex'
    if hashlib.sha256(path.read_bytes()).hexdigest() != APPROVED_SHA256:
        raise ValueError('PB19 firmware changed; review before replacing approved hash')
    description = check_hex(path)
    if description['first'] != '0x0' or int(description['last'], 16) >= SIZE:
        raise ValueError('PB19 image is outside reviewed first 16KiB MAIN')
    image, base = bytearray(b'\xff' * SIZE), 0
    for line in path.read_text(encoding='ascii').splitlines():
        record = bytes.fromhex(line[1:])
        count, address, kind = record[0], int.from_bytes(record[1:3], 'big'), record[3]
        data = record[4:4 + count]
        if kind == 0:
            image[base + address:base + address + count] = data
        elif kind == 2:
            base = int.from_bytes(data, 'big') << 4
        elif kind == 4:
            base = int.from_bytes(data, 'big') << 16
    return bytes(image), description


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM5')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--program', action='store_true')
    modes.add_argument('--verify-only', action='store_true')
    parser.add_argument('--wait', type=int, default=240)
    args = parser.parse_args()
    image, description = checked_joint2_image()
    print('PB19_IMAGE_APPROVED:', json.dumps(description), flush=True)
    if not (args.program or args.verify_only):
        print('OFFLINE_ONLY: no serial port opened; no hardware commands', flush=True)
        return 0
    logs = ROOT / 'tools/bsl_direct_logs'
    logs.mkdir(exist_ok=True)
    tag = time.strftime('%Y%m%d_%H%M%S_joint2_pwm')
    report = {'firmware': 'JOINT2_PWM_TEST v1', 'firmware_sha256': APPROVED_SHA256,
              'port': args.port, 'program_requested': args.program, 'image': description,
              'verified': False, 'application_started': False, 'main_erased': False,
              'confirmed_written_bytes': 0, 'pwm_commands_sent': False}
    port = DotNetSerial(args.port)
    with (logs / (tag + '.txt')).open('w', encoding='utf-8') as transcript:
        def log(message):
            if message == 'MAIN_RANGE_ERASE_OK': report['main_erased'] = True
            if message.startswith('PROGRAM '):
                report['confirmed_written_bytes'] = int(message.split()[1].split('/')[0])
            print(message, flush=True)
            transcript.write(message + '\n')
            transcript.flush()
        try:
            port.open()
            log('READY_AUTO_BSL: motor power OFF; waiting for the agreed manual BSL entry test. No Enter.')
            bsl = BSL(port)
            bsl.wait_connection(args.wait)
            info = bsl.command(b'\x19', 0x31, 25)
            report['device_info'] = info.hex()
            if int.from_bytes(info[11:13], 'little') < 256:
                raise ValueError('Unexpected BSL buffer')
            auth = logs / 'auth_state.json'
            if args.program:
                actual = program_image(bsl, image, auth, log)
            else:
                unlock(bsl, auth)
                actual = verify_image(bsl, image, auth, log)
            report['crc32'] = f'{actual:08X}'
            report['verified'] = True
            bsl.command(b'\x40')
            report['application_started'] = True
            log('START_APPLICATION_ACK: PB19 program boots OFF; no JOINT2 command sent')
        except Exception as exc:
            report['error'] = str(exc)
            log('FAILED: ' + str(exc))
        finally:
            port.close()
            (logs / (tag + '.json')).write_text(json.dumps(report, indent=2), encoding='utf-8')
    return 1 if 'error' in report else 0


if __name__ == '__main__':
    raise SystemExit(main())
