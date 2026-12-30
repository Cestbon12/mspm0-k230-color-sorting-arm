"""Run the CanMV sender and the C receiver together using an in-memory byte stream."""

import hashlib
import os
from pathlib import Path
import shutil
import subprocess

from k230_coordinate_test import SAMPLES, encode_frame


def with_checksum(body):
    checksum = 0
    for value in body:
        checksum ^= value
    return body + f"*{checksum:02X}\n".encode("ascii")


def main():
    src = Path(__file__).resolve().parent
    cc = os.getenv("ROBOT_SIM_CC") or shutil.which("gcc")
    if not cc:
        gcc = Path(r"C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe")
        if not gcc.is_file():
            raise SystemExit("GCC was not found. Set ROBOT_SIM_CC to the host compiler path.")
        cc = str(gcc)

    frames = [encode_frame(*sample) for sample in SAMPLES]
    wrong_checksum = int(frames[0][-3:-1], 16) ^ 1
    bad_checksum = frames[0][:-3] + f"{wrong_checksum:02X}\n".encode("ascii")
    stream = b"".join([
        frames[0], frames[1][:-1] + b"\r\n", frames[2],
        bad_checksum,
        with_checksum(b"TEST,RED,111,90"),
        with_checksum(b"TEST,RED,55,181"),
        with_checksum(b"TEST,YELLOW,55,90"),
        with_checksum(b"TEST,RED,-1,90"),
        with_checksum(b"TEST,RED,55,90,1"),
        b"A" * 80 + frames[0],
        b"\x00" + frames[1],
        b"\n",
        encode_frame("BLUE", 0, 0),
        encode_frame("GREEN", 110, 180),
        frames[0][:-1],  # A truncated frame must stay uncommitted.
    ])
    expected = [
        *(f"OK {color} X={x} Y={y} MM" for color, x, y in SAMPLES),
        *(["REJECTED"] * 8),
        "OK BLUE X=0 Y=0 MM",
        "OK GREEN X=110 Y=180 MM",
    ]

    root = src.parents[1]
    build = Path("tools/build")
    (root / build).mkdir(parents=True, exist_ok=True)
    relative_src = src.relative_to(root)
    sources = [relative_src / name for name in ("vision_test_frame.c", "sim_rx.c")]
    digest = hashlib.sha256()
    for path in [*sources, relative_src / "vision_test_frame.h"]:
        digest.update((root / path).read_bytes())
    suffix = ".exe" if os.name == "nt" else ""
    exe = build / ("g3519_vision_rx_sim_" + digest.hexdigest()[:10] + suffix)
    subprocess.run([
        cc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2",
        *map(str, sources), "-o", str(exe),
    ], cwd=root, check=True)
    result = subprocess.run([str(root / exe)], input=stream, capture_output=True, check=True)
    actual = result.stdout.decode("ascii").splitlines()
    if actual != expected:
        raise SystemExit(f"Expected {expected!r}\nReceived {actual!r}")

    for frame, decoded in zip(frames, actual):
        print(frame.decode("ascii").strip(), "->", decoded)
    print("PASS: 5 accepted frames, 8 rejected frames, resynchronized after invalid input.")


if __name__ == "__main__":
    main()
