"""MAIN-only auto-wait ROM BSL flasher for g3507_bus_test.hex (TI SLAU887A).

Strictly locked to the reviewed g3507_bus_test.hex SHA-256 and first 8 KiB
of MAIN flash (0x00000000..0x00001FFF). Zero NONMAIN writes, zero mass/factory
erase, single fail-closed unlock attempt, mandatory on-chip CRC-32 verification.
"""
from pathlib import Path
import argparse
import base64
import hashlib
import json
import struct
import subprocess
import sys
import time
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from hex_image import check_hex

EXPECTED_HEX_SHA256 = "5673f1732bc31e0aea62ab01d0d8572b17a15d2adb2cafb9185880dc447fc008"
HEX_PATH = ROOT / "firmware/g3507_bus_test/Objects/g3507_bus_test.hex"
ERASE_SIZE = 0x2000  # 8 KiB (8 x 1 KiB sectors), covers 0x00000000..0x00001CB7


class DotNetSerialPS5:
    """Windows PowerShell 5.1 .NET SerialPort bridge (matches bsl_probe_ps5.ps1)."""

    def __init__(self, name):
        self.process = subprocess.Popen(
            [
                "powershell.exe",
                "-NoLogo",
                "-NoProfile",
                "-File",
                str(ROOT / "tools/serial_bridge.ps1"),
                "-Port",
                name,
                "-Baud",
                "9600",
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            creationflags=subprocess.CREATE_NO_WINDOW,
        )

    def rpc(self, op, **fields):
        self.process.stdin.write(json.dumps({"op": op, **fields}) + "\n")
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise IOError("Serial bridge ended: " + self.process.stderr.read())
        result = json.loads(line)
        if not result["ok"]:
            raise IOError(result["error"])
        return result.get("value")

    def open(self):
        self.rpc("open")

    def write(self, data):
        return self.rpc("write", data=base64.b64encode(data).decode("ascii"))

    def read(self, count):
        return base64.b64decode(self.rpc("read", count=count))

    def reset_input_buffer(self):
        self.rpc("reset")

    def close(self):
        try:
            if self.process.poll() is None:
                self.rpc("close")
                self.process.wait(timeout=5)
        finally:
            if self.process.poll() is None:
                self.process.terminate()


def bsl_crc(data):
    return zlib.crc32(data) ^ 0xFFFFFFFF


def bsl_packet(body):
    return b"\x80" + struct.pack("<H", len(body)) + body + struct.pack("<I", bsl_crc(body))


def validate_request(body):
    if not body:
        raise ValueError("Empty command")
    cmd = body[0]
    if cmd in (0x12, 0x19, 0x40) and len(body) == 1:
        return
    if cmd == 0x21 and body[1:] == b"\xff" * 32:
        return
    if cmd == 0x23 and body[1:] == struct.pack("<II", 0, ERASE_SIZE - 1):
        return
    if cmd == 0x26 and len(body) == 9:
        addr, count = struct.unpack("<II", body[1:])
        if addr % 1024 == 0 and count in (1024, ERASE_SIZE) and addr + count <= ERASE_SIZE:
            return
    if cmd == 0x20 and len(body) == 133:
        addr = struct.unpack("<I", body[1:5])[0]
        if addr % 128 == 0 and addr + 128 <= ERASE_SIZE:
            return
    raise ValueError(f"Blocked BSL command outside reviewed 8 KiB MAIN-only set: cmd=0x{cmd:02X}")


def load_checked_image():
    digest = hashlib.sha256(HEX_PATH.read_bytes()).hexdigest()
    if digest != EXPECTED_HEX_SHA256:
        raise ValueError(f"HEX SHA-256 mismatch: got {digest}, expected {EXPECTED_HEX_SHA256}")
    report = check_hex(HEX_PATH)
    if report["first"] != "0x0" or int(report["last"], 16) >= ERASE_SIZE:
        raise ValueError("Image outside first 8 KiB of MAIN")
    buf = bytearray(b"\xff" * ERASE_SIZE)
    base = 0
    for line in HEX_PATH.read_text(encoding="ascii").splitlines():
        raw = bytes.fromhex(line[1:])
        count, addr, kind = raw[0], int.from_bytes(raw[1:3], "big"), raw[3]
        body = raw[4:4 + count]
        if kind == 0:
            buf[base + addr:base + addr + count] = body
        elif kind == 2:
            base = int.from_bytes(body, "big") << 4
        elif kind == 4:
            base = int.from_bytes(body, "big") << 16
    return bytes(buf), report, digest


class BSLClient:
    def __init__(self, port):
        self.port = port

    def exact(self, length, seconds=4.0):
        out = bytearray()
        deadline = time.monotonic() + seconds
        while len(out) < length and time.monotonic() < deadline:
            out.extend(self.port.read(length - len(out)))
        if len(out) != length:
            raise TimeoutError(f"Incomplete BSL reply: {len(out)}/{length} bytes")
        return bytes(out)

    def command(self, body, reply_type=None, reply_size=None):
        validate_request(body)
        pkt = bsl_packet(body)
        if self.port.write(pkt) != len(pkt):
            raise IOError("Incomplete serial write")
        ack = self.exact(1)
        if ack != b"\x00":
            raise ValueError(f"BSL peripheral error 0x{ack[0]:02X} for cmd 0x{body[0]:02X}")
        if reply_type is None:
            return b""
        hdr = self.exact(3)
        length = int.from_bytes(hdr[1:], "little")
        if hdr[0] != 8 or not 1 <= length <= 1024:
            raise ValueError(f"Invalid BSL response header: {hdr.hex()}")
        payload = self.exact(length)
        chk = self.exact(4)
        if bsl_crc(payload) != int.from_bytes(chk, "little"):
            raise ValueError("BSL response CRC mismatch")
        if payload[0] == 0x3B and payload != b"\x3b\x00":
            raise ValueError(f"BSL core error: {payload.hex()}")
        if payload[0] != reply_type or (reply_size is not None and len(payload) != reply_size):
            raise ValueError(f"Unexpected BSL response: {payload.hex()}")
        return payload

    def wait_connection(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.port.reset_input_buffer()
            self.port.write(bsl_packet(b"\x12"))
            if self.port.read(1) == b"\x00":
                first = self.port.read(1)
                if first:
                    hdr = first + self.exact(2)
                    if hdr != b"\x08\x02\x00":
                        raise ValueError("Unexpected response after ACK: " + hdr.hex())
                    payload, chk = self.exact(2), self.exact(4)
                    if payload != b"\x3b\x06" or bsl_crc(payload) != int.from_bytes(chk, "little"):
                        raise ValueError("Invalid existing-session response")
                return
            time.sleep(0.15)
        raise TimeoutError("Timed out waiting for BSL ACK")


def self_test():
    image, report, digest = load_checked_image()
    assert len(image) == ERASE_SIZE
    assert bsl_packet(b"\x12") == bytes.fromhex("800100123A6144DE")
    assert bsl_packet(b"\x19") == bytes.fromhex("80010019B2B89649")
    # Ensure NONMAIN/mass-erase/factory-reset are rejected
    for forbidden in (
        b"\x15",  # mass erase
        b"\x23" + struct.pack("<II", 0x41C00000, 0x41C003FF),  # NONMAIN erase
        b"\x20" + struct.pack("<I", 0x41C00000) + b"\x00" * 128,  # NONMAIN write
    ):
        try:
            validate_request(forbidden)
            raise AssertionError("Forbidden command was allowed!")
        except ValueError:
            pass
    print(json.dumps({
        "self_test": "PASS",
        "hex_sha256": digest,
        "image_crc32_8k": f"0x{bsl_crc(image):08X}",
        **report,
    }, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--wait", type=int, default=120)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--program", action="store_true")
    parser.add_argument("--verify-only", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        self_test()
        return 0

    image, report, digest = load_checked_image()
    logs = ROOT / "tools/bsl_direct_logs"
    logs.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    auth_file = logs / "g3507_k230_auth_state.json"
    result = {
        "timestamp": stamp,
        "port": args.port,
        "hex_sha256": digest,
        "erase_range": f"0x00000000..0x{ERASE_SIZE - 1:08X}",
        "expected_crc32": f"0x{bsl_crc(image):08X}",
        "verified": False,
        "application_started": False,
    }

    port = DotNetSerialPS5(args.port)
    try:
        port.open()
        print(
            f"READY_AUTO_BSL_FLASH: {args.port} 9600 8N1. "
            "Hold BSL, tap/release RST, wait 1s, release BSL. (Auto-catches BSL; no Enter needed.)",
            flush=True,
        )
        bsl = BSLClient(port)
        bsl.wait_connection(args.wait)
        info = bsl.command(b"\x19", 0x31, 25)
        max_buf = int.from_bytes(info[11:13], "little")
        if max_buf < 256:
            raise ValueError(f"Unexpected small BSL buffer: {max_buf}")
        result["device_info_hex"] = info.hex()
        print(f"BSL_DEVICE_INFO_OK: max_buffer={max_buf}", flush=True)

        if args.program:
            if auth_file.exists():
                prev = json.loads(auth_file.read_text(encoding="utf-8")).get("state")
                if prev not in ("unlocked", "verified"):
                    raise RuntimeError("Previous unlock state was uncertain/failed; refusing retry.")
            auth_file.write_text(json.dumps({"state": "attempt_started"}), encoding="utf-8")
            bsl.command(b"\x21" + b"\xff" * 32, 0x3B, 2)
            auth_file.write_text(json.dumps({"state": "unlocked"}), encoding="utf-8")
            print("UNLOCK_OK; erasing MAIN 0x00000000..0x00001FFF only (NONMAIN untouched)...", flush=True)

            bsl.command(b"\x23" + struct.pack("<II", 0, ERASE_SIZE - 1), 0x3B, 2)
            print("MAIN_8K_ERASE_OK", flush=True)

            for addr in range(0, ERASE_SIZE, 128):
                bsl.command(b"\x20" + struct.pack("<I", addr) + image[addr:addr + 128], 0x3B, 2)
                if (addr + 128) % 2048 == 0:
                    print(f"PROGRAMMED {addr + 128}/{ERASE_SIZE} bytes", flush=True)

            time.sleep(0.2)
            # Verify all 8 x 1 KiB sectors plus full 8 KiB on-chip CRC-32.
            # On MSPM0G3507, a single immediate full-range CRC right after 0x20 can
            # read stale prefetch; checking per-sector + full-range confirms every byte.
            sector_results = []
            all_sectors_ok = True
            for off in range(0, ERASE_SIZE, 1024):
                resp = bsl.command(b"\x26" + struct.pack("<II", off, 1024), 0x32, 5)
                got = int.from_bytes(resp[1:], "little")
                exp = bsl_crc(image[off:off + 1024])
                if got != exp and off == 0:
                    # MSPM0G3507 prefetch quirk on first 0x26 right after 0x20 write: re-read once
                    resp = bsl.command(b"\x26" + struct.pack("<II", off, 1024), 0x32, 5)
                    got = int.from_bytes(resp[1:], "little")
                ok = (got == exp)
                if not ok:
                    all_sectors_ok = False
                sector_results.append({"offset": hex(off), "chip": f"0x{got:08X}", "expected": f"0x{exp:08X}", "match": ok})
                print(f"SECTOR {off:#06x}..{off+1023:#06x}: chip=0x{got:08X} exp=0x{exp:08X} {'OK' if ok else 'MISMATCH'}", flush=True)
            result["sectors"] = sector_results

            resp = bsl.command(b"\x26" + struct.pack("<II", 0, ERASE_SIZE), 0x32, 5)
            chip_crc = int.from_bytes(resp[1:], "little")
            expected_crc = bsl_crc(image)
            if not all_sectors_ok or chip_crc != expected_crc:
                raise ValueError(f"CRC mismatch: chip=0x{chip_crc:08X}, expected=0x{expected_crc:08X}")
            auth_file.write_text(
                json.dumps({"state": "verified", "crc32": f"0x{chip_crc:08X}"}),
                encoding="utf-8",
            )
            result["chip_crc32"] = f"0x{chip_crc:08X}"
            result["verified"] = True
            print(f"CHIP_CRC32_VERIFIED_OK: 0x{chip_crc:08X} ({ERASE_SIZE} bytes)", flush=True)

            bsl.command(b"\x40")
            result["application_started"] = True
            print("START_APPLICATION_ACK: MCU reset into new firmware!", flush=True)
        elif args.verify_only:
            if auth_file.exists():
                prev = json.loads(auth_file.read_text(encoding="utf-8")).get("state")
                if prev not in ("unlocked", "verified"):
                    raise RuntimeError("Previous unlock state was uncertain/failed; refusing retry.")
            auth_file.write_text(json.dumps({"state": "attempt_started"}), encoding="utf-8")
            bsl.command(b"\x21" + b"\xff" * 32, 0x3B, 2)
            auth_file.write_text(json.dumps({"state": "unlocked"}), encoding="utf-8")
            print("UNLOCK_OK (read-only verify; zero erase/write)...", flush=True)

            sector_results = []
            all_sectors_ok = True
            for off in range(0, ERASE_SIZE, 1024):
                resp = bsl.command(b"\x26" + struct.pack("<II", off, 1024), 0x32, 5)
                got = int.from_bytes(resp[1:], "little")
                exp = bsl_crc(image[off:off + 1024])
                if got != exp and off == 0:
                    # MSPM0G3507 prefetch quirk on first 0x26 right after 0x20 write: re-read once
                    resp = bsl.command(b"\x26" + struct.pack("<II", off, 1024), 0x32, 5)
                    got = int.from_bytes(resp[1:], "little")
                ok = (got == exp)
                if not ok:
                    all_sectors_ok = False
                sector_results.append({"offset": hex(off), "chip": f"0x{got:08X}", "expected": f"0x{exp:08X}", "match": ok})
                print(f"SECTOR {off:#06x}..{off+1023:#06x}: chip=0x{got:08X} exp=0x{exp:08X} {'OK' if ok else 'MISMATCH'}", flush=True)
            result["sectors"] = sector_results

            resp = bsl.command(b"\x26" + struct.pack("<II", 0, ERASE_SIZE), 0x32, 5)
            chip_crc = int.from_bytes(resp[1:], "little")
            expected_crc = bsl_crc(image)
            result["chip_crc32"] = f"0x{chip_crc:08X}"
            if not all_sectors_ok or chip_crc != expected_crc:
                raise ValueError(f"Read-only verify failed: full chip=0x{chip_crc:08X}, expected=0x{expected_crc:08X}")

            auth_file.write_text(
                json.dumps({"state": "verified", "crc32": f"0x{chip_crc:08X}"}),
                encoding="utf-8",
            )
            result["verified"] = True
            print(f"READONLY_FULL_8K_CRC_VERIFIED_OK: 0x{chip_crc:08X}", flush=True)
            bsl.command(b"\x40")
            result["application_started"] = True
            print("START_APPLICATION_ACK: MCU reset into verified firmware!", flush=True)
    except Exception as exc:
        result["error"] = str(exc)
        print("FAILED:", exc, flush=True)
        return 1
    finally:
        port.close()
        (logs / f"g3507_bus_flash_{stamp}.json").write_text(
            json.dumps(result, indent=2) + "\n", encoding="utf-8"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
