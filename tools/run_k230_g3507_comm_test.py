"""Run live MSPM0G3507 (COM8) <-> K230 (COM7) bidirectional UART handshake test.

Uses K230's MicroPython Raw REPL on COM7 (runs in RAM, does not modify K230 files)
while reading MSPM0G3507 debug output on COM8 simultaneously.
"""
from pathlib import Path
import argparse
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/python_deps"))
import serial


def enter_raw_repl(port):
    port.reset_input_buffer()
    port.write(b"\x03\x03")
    port.flush()
    time.sleep(0.2)
    port.read(port.in_waiting or 256)
    port.write(b"\x01")  # Ctrl-A: raw REPL
    port.flush()
    deadline = time.monotonic() + 2.0
    buf = b""
    while time.monotonic() < deadline:
        buf += port.read(port.in_waiting or 1)
        if b"raw REPL; CTRL-B to exit" in buf and b">" in buf:
            return
        time.sleep(0.05)
    raise RuntimeError(f"Failed to enter K230 raw REPL: {buf!r}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--k230-port", default="COM7")
    parser.add_argument("--g3507-port", default="COM8")
    parser.add_argument("--seconds", type=float, default=6.0)
    parser.add_argument(
        "--script",
        type=Path,
        default=ROOT / "vision/k230/k230_g3507_comm_test.py",
    )
    args = parser.parse_args()

    # Load script and call main() explicitly (in raw REPL __name__ is '__main__')
    script_bytes = args.script.read_bytes()

    k230 = serial.Serial(args.k230_port, 115200, timeout=0.05, write_timeout=2.0)
    g3507 = serial.Serial(args.g3507_port, 115200, timeout=0.05, write_timeout=1.0)
    g3507.dtr = False
    g3507.rts = False

    try:
        enter_raw_repl(k230)
        print(f"K230 raw REPL ready on {args.k230_port}", flush=True)

        # Reset MSPM0G3507 stats cleanly
        g3507.reset_input_buffer()
        g3507.write(b"\r\nRESET\r\n")
        g3507.flush()
        time.sleep(0.2)

        # Send script in small chunks to avoid RX overflow, then Ctrl-D to execute
        for i in range(0, len(script_bytes), 256):
            k230.write(script_bytes[i:i + 256])
            k230.flush()
            time.sleep(0.02)
        k230.write(b"\x04")  # Ctrl-D: execute
        k230.flush()

        # Expect 'OK' acknowledgement from raw REPL
        ack_deadline = time.monotonic() + 2.0
        ack = b""
        while time.monotonic() < ack_deadline and len(ack) < 2:
            ack += k230.read(2 - len(ack))
        print(f"K230 exec ACK: {ack!r}", flush=True)

        k_buf = ""
        g_buf = ""
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            kc = k230.read(k230.in_waiting or 64)
            if kc:
                k_buf += kc.decode("utf-8", errors="replace")
                while "\n" in k_buf:
                    line, k_buf = k_buf.split("\n", 1)
                    line = line.strip("\r\x04")
                    if line:
                        print(f"[K230  {args.k230_port}] {line}", flush=True)

            gc = g3507.read(g3507.in_waiting or 64)
            if gc:
                g_buf += gc.decode("ascii", errors="replace")
                while "\n" in g_buf:
                    line, g_buf = g_buf.split("\n", 1)
                    line = line.strip("\r")
                    if line:
                        print(f"[G3507 {args.g3507_port}] {line}", flush=True)
            time.sleep(0.02)

        # Send final STATUS query to G3507
        g3507.write(b"STATUS\r\n")
        g3507.flush()
        time.sleep(0.25)
        tail = g3507.read(g3507.in_waiting or 512)
        if tail:
            for ln in tail.decode("ascii", errors="replace").splitlines():
                if ln.strip():
                    print(f"[G3507 {args.g3507_port}] {ln.strip()}", flush=True)
    finally:
        try:
            k230.write(b"\x03\x03")  # Ctrl-C: stop script cleanly (runs finally: uart.deinit())
            k230.flush()
            time.sleep(0.3)
            rem = k230.read(k230.in_waiting or 512)
            if rem:
                for ln in rem.decode("utf-8", errors="replace").splitlines():
                    ln = ln.strip("\r\x04>")
                    if ln:
                        print(f"[K230  {args.k230_port}] {ln}", flush=True)
            k230.write(b"\x02")  # Ctrl-B: exit raw REPL back to normal REPL
            k230.flush()
        except Exception:
            pass
        k230.close()
        g3507.close()


if __name__ == "__main__":
    main()
