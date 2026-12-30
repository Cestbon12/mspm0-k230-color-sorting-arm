"""Launch calibrated K230 color detection with UART1 enabled in K230 RAM (COM7).

Leaves K230 running continuously (LCD + UART1 10 Hz @T frames) without touching SD card.
"""
from pathlib import Path
import argparse
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/python_deps"))
import serial


def build_k230_script() -> str:
    src = (ROOT / "vision/k230/color_detection.py").read_text(encoding="utf-8")
    src = src.replace("UART_ENABLED = False", "UART_ENABLED = True", 1)
    src = src.replace("to_ide=True", "to_ide=False", 1)
    # Free any leftover camera/display session from K230 boot script before init
    cleanup_hook = (
        "try:\n"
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
    # Strip non-ASCII comment lines to keep Raw REPL transfer fast and ASCII-clean
    clean_lines = []
    for ln in src.splitlines():
        s = ln.lstrip()
        if s.startswith("#"):
            continue
        # Keep only ASCII characters (all code & strings in color_detection.py are ASCII except comments/docstrings)
        clean_lines.append(ln.encode("ascii", errors="ignore").decode("ascii"))
    return "\n".join(clean_lines) + "\n"


def wait_for(ser, token: bytes, timeout_s: float) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        chunk = ser.read(256)
        if chunk:
            buf.extend(chunk)
            if token in buf:
                return bytes(buf)
        else:
            time.sleep(0.03)
    return bytes(buf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM7")
    parser.add_argument("--observe", type=float, default=5.0)
    args = parser.parse_args()

    code = build_k230_script()
    ser = serial.Serial(args.port, 115200, timeout=0.05, write_timeout=3.0)
    try:
        ser.reset_input_buffer()
        ser.write(b"\x03\x03")
        got = wait_for(ser, b">>>", 3.0)
        if b">>>" not in got:
            ser.write(b"\x03\x03\r\n")
            got += wait_for(ser, b">>>", 2.0)

        ser.reset_input_buffer()
        ser.write(b"\x01")  # Enter Raw REPL
        banner = wait_for(ser, b"raw REPL; CTRL-B to exit", 2.0)
        if b"raw REPL" not in banner:
            raise RuntimeError(f"Failed to enter K230 Raw REPL: {banner!r}")
        time.sleep(0.1)
        ser.reset_input_buffer()

        data = code.encode("ascii")
        for i in range(0, len(data), 128):
            ser.write(data[i:i + 128])
            time.sleep(0.015)
        ser.write(b"\x04")  # Execute continuously in RAM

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
        print(f"K230 started on {args.port}; captured {len(lines)} lines:")
        for ln in lines[-12:]:
            print(" ", ln)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
