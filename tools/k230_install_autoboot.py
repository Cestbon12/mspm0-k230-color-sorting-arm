"""Install calibrated vision/k230/color_detection.py to K230 /sdcard/main.py for standalone auto-boot.

- Preserves any existing /sdcard/main.py as /sdcard/main.py.bak (once).
- Writes with UART_ENABLED=True, USE_LCD=True, to_ide=False so K230 boots cleanly without a PC.
- Verifies exact file size & SHA-256 on the K230 SD card, then soft-reboots and confirms live @T output.
"""
from pathlib import Path
import argparse
import base64
import hashlib
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/python_deps"))
import serial


def build_autoboot_script() -> bytes:
    src = (ROOT / "vision/k230/color_detection.py").read_text(encoding="utf-8")
    src = src.replace("UART_ENABLED = False", "UART_ENABLED = True", 1)
    src = src.replace("to_ide=True", "to_ide=False", 1)
    cleanup_hook = (
        "time.sleep_ms(300)\n"
        "        try:\n"
        "            for _k in list(getattr(Sensor, '_devs', {}).keys()) if isinstance(getattr(Sensor, '_devs', None), dict) else []:\n"
        "                try: Sensor._devs[_k].stop()\n"
        "                except Exception: pass\n"
        "            if hasattr(Sensor, 'deinit'): Sensor.deinit()\n"
        "        except Exception: pass\n"
        "        try: Display.deinit()\n"
        "        except Exception: pass\n"
        "        try: MediaManager.deinit()\n"
        "        except Exception: pass\n"
        "        time.sleep_ms(120)\n"
        "        sensor = Sensor(width=WIDTH, height=HEIGHT)"
    )
    src = src.replace("sensor = Sensor(width=WIDTH, height=HEIGHT)", cleanup_hook, 1)
    clean_lines = []
    for ln in src.splitlines():
        s = ln.lstrip()
        if s.startswith("#"):
            continue
        clean_lines.append(ln.encode("ascii", errors="ignore").decode("ascii"))
    return ("\n".join(clean_lines) + "\n").encode("ascii")


def wait_for(ser, token: bytes, timeout_s: float) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        chunk = ser.read(512)
        if chunk:
            buf.extend(chunk)
            if token in buf:
                return bytes(buf)
        else:
            time.sleep(0.02)
    return bytes(buf)


def raw_exec(ser, code: str, timeout_s: float = 8.0) -> str:
    ser.reset_input_buffer()
    data = code.encode("ascii")
    for i in range(0, len(data), 128):
        ser.write(data[i:i + 128])
        time.sleep(0.01)
    ser.write(b"\x04")
    # Raw REPL replies: OK<stdout>\x04<stderr>\x04>
    buf = wait_for(ser, b"\x04>", timeout_s)
    if not buf.startswith(b"OK") or b"\x04>" not in buf:
        raise RuntimeError(f"Raw REPL exec error: {buf!r}")
    body = buf[2:]
    parts = body.split(b"\x04")
    stdout = parts[0].decode("utf-8", errors="replace")
    stderr = parts[1].decode("utf-8", errors="replace") if len(parts) > 1 else ""
    if stderr.strip():
        raise RuntimeError(f"K230 stderr: {stderr.strip()}")
    return stdout.strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM7")
    parser.add_argument("--observe", type=float, default=6.0)
    args = parser.parse_args()

    payload = build_autoboot_script()
    expected_sha = hashlib.sha256(payload).hexdigest()
    print(f"Prepared /sdcard/main.py payload: {len(payload)} bytes, SHA-256={expected_sha}")

    ser = serial.Serial(args.port, 115200, timeout=0.05, write_timeout=3.0)
    try:
        # 1. Interrupt running script (works whether currently in normal or raw REPL) & enter Raw REPL
        ser.reset_input_buffer()
        ser.write(b"\x03\x03")
        got = wait_for(ser, b">", 3.5)
        ser.write(b"\x02")  # Ensure normal REPL if interrupted from raw REPL
        got += wait_for(ser, b">>>", 2.0)
        if b">>>" not in got:
            ser.write(b"\x03\x02\r\n")
            got += wait_for(ser, b">>>", 2.0)
        if b">>>" not in got:
            raise RuntimeError(f"Could not reach K230 REPL: {got!r}")

        ser.reset_input_buffer()
        ser.write(b"\x01")
        banner = wait_for(ser, b"raw REPL; CTRL-B to exit", 2.5)
        if b"raw REPL" not in banner:
            raise RuntimeError(f"Failed to enter Raw REPL: {banner!r}")
        time.sleep(0.1)

        # 2. Check /sdcard and back up existing main.py once
        info = raw_exec(
            ser,
            "import os\n"
            "files = os.listdir('/sdcard')\n"
            "print('SD_FILES:', files)\n"
            "if 'main.py' in files and 'main.py.bak' not in files:\n"
            "    with open('/sdcard/main.py', 'rb') as fi, open('/sdcard/main.py.bak', 'wb') as fo:\n"
            "        while True:\n"
            "            d = fi.read(512)\n"
            "            if not d: break\n"
            "            fo.write(d)\n"
            "    print('BACKUP_CREATED: /sdcard/main.py.bak')\n"
            "elif 'main.py.bak' in files:\n"
            "    print('BACKUP_EXISTS: /sdcard/main.py.bak')\n"
            "else:\n"
            "    print('NO_EXISTING_MAIN')\n",
        )
        print(info)

        # 3. Write /sdcard/main.py.tmp in base64 chunks
        raw_exec(ser, "import ubinascii\nf = open('/sdcard/main.py.tmp', 'wb')\n")
        chunk_size = 384
        for off in range(0, len(payload), chunk_size):
            b64 = base64.b64encode(payload[off:off + chunk_size]).decode("ascii")
            raw_exec(ser, f"f.write(ubinascii.a2b_base64('{b64}'))\n")
        raw_exec(ser, "f.close()\n")

        # 4. Verify size + SHA-256 on K230 before atomic rename
        verify = raw_exec(
            ser,
            "import os, uhashlib, ubinascii\n"
            "h = uhashlib.sha256()\n"
            "n = 0\n"
            "with open('/sdcard/main.py.tmp', 'rb') as f:\n"
            "    while True:\n"
            "        d = f.read(512)\n"
            "        if not d: break\n"
            "        h.update(d)\n"
            "        n += len(d)\n"
            "digest = ubinascii.hexlify(h.digest()).decode('ascii')\n"
            "print('VERIFY:', n, digest)\n"
            f"assert n == {len(payload)} and digest == '{expected_sha}', 'MISMATCH'\n"
            "try:\n"
            "    os.remove('/sdcard/main.py')\n"
            "except OSError:\n"
            "    pass\n"
            "os.rename('/sdcard/main.py.tmp', '/sdcard/main.py')\n"
            "if hasattr(os, 'sync'): os.sync()\n"
            "print('INSTALL_OK: /sdcard/main.py')\n",
        )
        print(verify)

        # 5. Exit Raw REPL -> Soft Reboot (Ctrl-D) so K230 genuinely auto-boots /sdcard/main.py!
        ser.reset_input_buffer()
        ser.write(b"\x02")  # Normal REPL
        wait_for(ser, b">>>", 2.0)
        ser.reset_input_buffer()
        ser.write(b"\x04")  # Soft reboot -> runs boot.py + /sdcard/main.py

        deadline = time.monotonic() + args.observe
        out = bytearray()
        while time.monotonic() < deadline:
            chunk = ser.read(512)
            if chunk:
                out.extend(chunk)
            else:
                time.sleep(0.05)
        text = out.decode("utf-8", errors="replace")
        lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
        t_lines = [ln for ln in lines if ln.startswith("@T,")]
        print(f"SOFT_REBOOT_OBSERVE: total_lines={len(lines)}, @T_frames={len(t_lines)}")
        for ln in lines[:6]:
            print("  BOOT:", ln)
        for ln in t_lines[-6:]:
            print("  LIVE:", ln)
        if len(t_lines) < 5:
            raise RuntimeError("Auto-boot did not produce live @T frames after soft reboot!")
        print("AUTOBOOT_VERIFIED_OK")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
