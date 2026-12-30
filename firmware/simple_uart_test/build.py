"""Build the UART example and export/verify a MAIN-only TI-TXT image. No I/O to hardware."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from hex_image import check_hex


def read_hex(path):
    # Validate checksums, address range, overlap, vectors and EOF first.
    check_hex(path)
    memory, base = {}, 0
    for line in path.read_text(encoding="ascii").splitlines():
        record = bytes.fromhex(line[1:])
        count, offset, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
        if kind == 0:
            memory.update((base + offset + i, b) for i, b in enumerate(record[4:4 + count]))
        elif kind == 2:
            base = int.from_bytes(record[4:6], "big") << 4
        elif kind == 4:
            base = int.from_bytes(record[4:6], "big") << 16
    return memory


def write_titxt(memory, path):
    lines, block, previous = [], [], -2
    for address, byte in sorted(memory.items()):
        if address != previous + 1:
            if block:
                lines.append(" ".join(block))
                block = []
            lines.append(f"@{address:04X}")
        block.append(f"{byte:02X}")
        if len(block) == 16:
            lines.append(" ".join(block))
            block = []
        previous = address
    if block:
        lines.append(" ".join(block))
    path.write_bytes(("\r\n".join(lines + ["q"]) + "\r\n").encode("ascii"))


def read_titxt(path):
    memory, address, ended = {}, None, False
    for line in path.read_text(encoding="ascii").splitlines():
        if ended:
            raise ValueError("Data after TI-TXT terminator")
        if line == "q":
            ended = True
        elif re.fullmatch(r"@[0-9A-Fa-f]+", line):
            address = int(line[1:], 16)
        else:
            tokens = line.split()
            if address is None or not 1 <= len(tokens) <= 16:
                raise ValueError("Invalid TI-TXT data line")
            for token in tokens:
                if not re.fullmatch(r"[0-9A-Fa-f]{2}", token):
                    raise ValueError("Invalid TI-TXT byte")
                if not 0 <= address < 0x20000 or address in memory:
                    raise ValueError("Non-MAIN or overlapping TI-TXT address")
                memory[address] = int(token, 16)
                address += 1
    if not ended or not memory:
        raise ValueError("Missing TI-TXT terminator or data")
    return memory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path,
                        default=Path(r"C:\Keil_v5\ARM\ARMCLANG\bin"))
    args = parser.parse_args()
    objects = HERE / "Objects"
    objects.mkdir(exist_ok=True)
    logs = []

    def run(name, *flags):
        command = [str(args.toolchain / (name + ".exe")), *flags]
        result = subprocess.run(command, cwd=HERE, capture_output=True)
        output = (result.stdout + result.stderr).decode("utf-8", errors="replace")
        logs.append(output)
        (HERE / "build.log").write_text("\n".join(logs), encoding="utf-8")
        print(output, end="")
        if result.returncode != 0:
            raise SystemExit(f"{name} failed: {result.returncode}")

    common = ["--target=arm-arm-none-eabi", "-mcpu=cortex-m0plus", "-mthumb",
              "-std=c99", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
              "-D__MSPM0G3507__", "-D__MICROLIB",
              "-I../vendor/mspm0_sdk/source",
              "-I../vendor/mspm0_sdk/source/third_party/CMSIS/Core/Include"]
    run("armclang", *common, "-c", "main.c", "-o", "Objects/main.o")
    run("armclang", *common, "-c", "../vendor/mspm0_sdk/source/ti/driverlib/dl_uart.c",
        "-o", "Objects/dl_uart.o")
    run("armasm", "--cpu=Cortex-M0+", "--pd", "__MICROLIB SETA 1",
        "../keil/startup_mspm0g350x_uvision.s", "-o", "Objects/startup.o")
    run("armlink", "--cpu=Cortex-M0+", "--library_type=microlib", "--strict",
        "--scatter=../keil/robot_mspm0.sct", "--summary_stderr", "--info=summarysizes",
        "--map", "--list=Objects/simple_uart.map", "Objects/main.o", "Objects/dl_uart.o",
        "Objects/startup.o", "-o", "Objects/simple_uart.axf")
    run("fromelf", "--i32", "--output=Objects/simple_uart.hex", "Objects/simple_uart.axf")

    image = objects / "simple_uart.hex"
    memory = read_hex(image)
    destination = ROOT / "deliverables/MSPM0G3507_Simple_UART"
    destination.mkdir(parents=True, exist_ok=True)
    target = destination / "MSPM0G3507_simple_uart.txt"
    write_titxt(memory, target)
    if read_titxt(target) != memory:
        raise ValueError("TI-TXT and HEX differ")
    # Independently compare the image data with the linker's raw binary output.
    run("fromelf", "--bin", "--output=Objects/simple_uart.bin", "Objects/simple_uart.axf")
    raw = (objects / "simple_uart.bin").read_bytes()
    if min(memory) != 0 or len(raw) != max(memory) + 1:
        raise ValueError("Unexpected binary image extent")
    if any(raw[address] != byte for address, byte in memory.items()):
        raise ValueError("TI-TXT/HEX and ELF binary differ")
    stack, reset = struct.unpack("<II", bytes(memory[i] for i in range(8)))
    report = dict(check_hex(image), format="TI-TXT", file=target.name,
                  txt_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                  binary_sha256=hashlib.sha256(raw).hexdigest(),
                  hex_txt_binary_match=True, initial_sp=hex(stack), reset_vector=hex(reset),
                  hardware_tested=False, hardware_accessed=False)
    (destination / "verification.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
