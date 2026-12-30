"""Strict Intel HEX validation shared by packaging and the MAIN-only uploader."""
import argparse
import hashlib
import json
from pathlib import Path
import struct


def check_hex(path, *, main_end=0x20000, sram_end=0x20208000):
    memory = {}
    base = 0
    ended = False
    for line in path.read_text(encoding='ascii').splitlines():
        assert line.startswith(':') and not ended, 'Invalid HEX line or data after EOF'
        data = bytes.fromhex(line[1:])
        assert len(data) == data[0] + 5 and sum(data) % 256 == 0, 'HEX checksum/length'
        count, addr, kind = data[0], int.from_bytes(data[1:3], 'big'), data[3]
        body = data[4:4+count]
        if kind == 0:
            for offset, byte in enumerate(body):
                address = base + addr + offset
                assert 0 <= address < main_end and address not in memory, 'Non-MAIN or overlapping HEX'
                memory[address] = byte
        elif kind == 1:
            assert addr == 0 and count == 0, 'Malformed HEX end record'
            ended = True
        elif kind == 2:
            assert addr == 0 and count == 2, 'Malformed HEX segment base'
            base = int.from_bytes(body, 'big') << 4
        elif kind == 4:
            assert addr == 0 and count == 2, 'Malformed HEX linear base'
            base = int.from_bytes(body, 'big') << 16
        elif kind in (3, 5):
            assert addr == 0 and count == 4, 'Malformed HEX entry record'
        else:
            raise ValueError('Unsupported HEX record')
    assert ended and memory, 'Missing EOF/data'
    stack, reset = struct.unpack('<II', bytes(memory[i] for i in range(8)))
    assert 0x20200000 < stack <= sram_end and stack % 8 == 0, 'Invalid stack vector'
    assert reset & 1 and (reset & ~1) in memory, 'Invalid reset vector'
    return dict(data_bytes=len(memory), first=hex(min(memory)), last=hex(max(memory)),
                initial_sp=hex(stack), reset_vector=hex(reset), main_flash_only=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path)
    parser.add_argument('--sha256', required=True, help='Expected SHA-256 for the reviewed image')
    args = parser.parse_args()
    if not __debug__:
        parser.error('Run the validator without Python optimization.')
    try:
        report = check_hex(args.image)
        digest = hashlib.sha256(args.image.read_bytes()).hexdigest()
        if digest != args.sha256.lower():
            raise ValueError('HEX does not match the reviewed image.')
    except (AssertionError, KeyError, OSError, ValueError) as error:
        parser.error(f'Invalid MAIN image: {error}')
    print(json.dumps(dict(report, sha256=digest), indent=2))


if __name__ == '__main__':
    main()

