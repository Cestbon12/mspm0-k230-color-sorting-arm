"""Build MSPM0G3507 dual-channel PWM test firmware and run full static/image audit.

No hardware port is opened by this script.
"""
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

STACK_BUDGET_BYTES = 0x800  # 2048 bytes in startup_mspm0g350x_uvision.s
CORTEX_M0P_EXC_FRAME = 32   # 8 registers (R0-R3, R12, LR, PC, xPSR) stacked by hardware


def read_hex_memory(path):
    report = check_hex(path)
    memory, base = {}, 0
    for line in path.read_text(encoding="ascii").splitlines():
        record = bytes.fromhex(line[1:])
        count, offset, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
        if kind == 0:
            for i, b in enumerate(record[4:4 + count]):
                memory[base + offset + i] = b
        elif kind == 2:
            base = int.from_bytes(record[4:6], "big") << 4
        elif kind == 4:
            base = int.from_bytes(record[4:6], "big") << 16
    return memory, report


def parse_callgraph_max_depths(htm_path):
    text = htm_path.read_text(encoding="utf-8", errors="replace")
    local_sizes = {}
    for m in re.finditer(
        r"<STRONG><a name=\"[^\"]+\"></a>([^<]+)</STRONG>\s*\([^,]+,\s*\d+\s*bytes,\s*Stack size\s*(\d+)\s*bytes",
        text,
    ):
        local_sizes[m.group(1).strip()] = int(m.group(2))

    max_depth_by_fn = {}
    blocks = re.split(r"<P><STRONG><a name=", text)
    for blk in blocks[1:]:
        name_m = re.search(r"</a>([^<]+)</STRONG>", blk)
        if not name_m:
            continue
        fn = name_m.group(1).strip()
        md_m = re.search(r"Max Depth\s*=\s*(\d+)", blk)
        if md_m:
            max_depth_by_fn[fn] = int(md_m.group(1))
    return local_sizes, max_depth_by_fn


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--toolchain",
        type=Path,
        default=Path(r"C:\Keil_v5\ARM\ARMCLANG\bin"),
    )
    args = parser.parse_args()
    objects = HERE / "Objects"
    objects.mkdir(exist_ok=True)
    logs = []

    def run(tool_name, *flags):
        cmd = [str(args.toolchain / (tool_name + ".exe")), *flags]
        result = subprocess.run(cmd, cwd=HERE, capture_output=True)
        out = (result.stdout + result.stderr).decode("utf-8", errors="replace")
        logs.append(f"=== {tool_name} {' '.join(flags)} ===\n{out}")
        (HERE / "build.log").write_text("\n".join(logs), encoding="utf-8")
        print(out, end="")
        if result.returncode != 0:
            raise SystemExit(f"{tool_name} failed with code {result.returncode}")
        return out

    common = [
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m0plus",
        "-mthumb",
        "-std=c99",
        "-O1",
        "-g",
        "-ffunction-sections",
        "-fdata-sections",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-D__MSPM0G3507__",
        "-D__MICROLIB",
        "-I.",
        "-I../vendor/mspm0_sdk/source",
        "-I../vendor/mspm0_sdk/source/third_party/CMSIS/Core/Include",
    ]

    run("armclang", *common, "-c", "pwm_control.c", "-o", "Objects/pwm_control.o")
    run("armclang", *common, "-c", "main.c", "-o", "Objects/main.o")
    run("armclang", *common, "-c", "../vendor/mspm0_sdk/source/ti/driverlib/dl_uart.c", "-o", "Objects/dl_uart.o")
    run("armclang", *common, "-c", "../vendor/mspm0_sdk/source/ti/driverlib/dl_timer.c", "-o", "Objects/dl_timer.o")
    run(
        "armasm",
        "--cpu=Cortex-M0+",
        "--pd",
        "__MICROLIB SETA 1",
        "../keil/startup_mspm0g350x_uvision.s",
        "-o",
        "Objects/startup.o",
    )

    run(
        "armlink",
        "--cpu=Cortex-M0+",
        "--library_type=microlib",
        "--strict",
        "--scatter=../keil/robot_mspm0.sct",
        "--callgraph",
        "--callgraph_file=Objects/g3507_pwm_test.htm",
        "--summary_stderr",
        "--info=stack,summarysizes,totals,unused",
        "--map",
        "--list=Objects/g3507_pwm_test.map",
        "Objects/pwm_control.o",
        "Objects/main.o",
        "Objects/dl_uart.o",
        "Objects/dl_timer.o",
        "Objects/startup.o",
        "-o",
        "Objects/g3507_pwm_test.axf",
    )

    run("fromelf", "--i32", "--output=Objects/g3507_pwm_test.hex", "Objects/g3507_pwm_test.axf")
    run("fromelf", "--bin", "--output=Objects/g3507_pwm_test.bin", "Objects/g3507_pwm_test.axf")

    hex_path = objects / "g3507_pwm_test.hex"
    bin_path = objects / "g3507_pwm_test.bin"
    htm_path = objects / "g3507_pwm_test.htm"
    memory, hex_report = read_hex_memory(hex_path)
    raw_bin = bin_path.read_bytes()

    min_addr = min(memory)
    max_addr = max(memory)
    assert min_addr == 0x00000000, f"Image must start at MAIN 0x00000000, got {min_addr:#x}"
    assert max_addr < 0x00020000, f"Image exceeds MAIN flash: {max_addr:#x}"
    assert len(raw_bin) == max_addr + 1, "Binary extent mismatch"
    assert all(raw_bin[a] == b for a, b in memory.items()), "HEX vs BIN mismatch!"
    assert not hex_report.get("nonmain_written", False), "NONMAIN touched!"

    vectors = struct.unpack("<32I", raw_bin[:128])
    initial_sp = vectors[0]
    reset_vec = vectors[1]
    systick_vec = vectors[15]   # Slot 15
    uart0_vec = vectors[31]     # Slot 31 (IRQ 15)

    assert 0x20200000 < initial_sp <= 0x20208000 and (initial_sp % 8) == 0, f"Bad SP {initial_sp:#x}"
    for label, vec in [
        ("Reset_Handler", reset_vec),
        ("SysTick_Handler", systick_vec),
        ("UART0_IRQHandler", uart0_vec),
    ]:
        assert (vec & 1) == 1 and (vec & ~1) < len(raw_bin), f"Invalid vector {label}: {vec:#x}"

    # Compute 8 KiB padded image CRC-32 (TI MSPM0 ROM BSL polynomial 0xEDB88320, init 0xFFFFFFFF, no final XOR)
    padded_len = ((max_addr + 1 + 1023) // 1024) * 1024
    padded_len = max(padded_len, 8192)
    img = bytearray([0xFF] * padded_len)
    for addr, val in memory.items():
        img[addr] = val

    def crc32_bsl(data):
        crc = 0xFFFFFFFF
        for b in data:
            crc ^= b
            for _ in range(8):
                crc = ((crc >> 1) ^ 0xEDB88320) if (crc & 1) else (crc >> 1)
        return crc & 0xFFFFFFFF

    local_sizes, max_depths = parse_callgraph_max_depths(htm_path)
    main_depth = max_depths.get("main", local_sizes.get("main", -1))
    systick_depth = max_depths.get("SysTick_Handler", local_sizes.get("SysTick_Handler", -1))
    uart0_depth = max_depths.get("UART0_IRQHandler", local_sizes.get("UART0_IRQHandler", -1))
    assert min(main_depth, systick_depth, uart0_depth) >= 0, "Failed to parse callgraph depths"
    # 2 active exception sources (SysTick prio 0 can preempt UART0 prio 1 -> 2 nested frames + 4B align each)
    nested_exc_overhead = 2 * (CORTEX_M0P_EXC_FRAME + 4)
    worst_case_stack = main_depth + uart0_depth + systick_depth + nested_exc_overhead
    headroom = STACK_BUDGET_BYTES - worst_case_stack
    assert headroom >= 1024, f"Insufficient stack headroom: {headroom} bytes"

    audit = {
        **hex_report,
        "firmware": "g3507_pwm_test v1.0",
        "target_mcu": "MSPM0G3507",
        "hex_path": str(hex_path.relative_to(ROOT)).replace("\\", "/"),
        "hex_sha256": hashlib.sha256(hex_path.read_bytes()).hexdigest(),
        "bin_sha256": hashlib.sha256(raw_bin).hexdigest(),
        "hex_bin_exact_match": True,
        "main_range": f"0x{min_addr:08X}..0x{max_addr:08X}",
        "data_bytes": len(memory),
        "bsl_padded_bytes": padded_len,
        "bsl_crc32": f"0x{crc32_bsl(img):08X}",
        "vectors": {
            "initial_sp": f"0x{initial_sp:08X}",
            "Reset_Handler": f"0x{reset_vec:08X}",
            "SysTick_Handler_slot15": f"0x{systick_vec:08X}",
            "UART0_IRQHandler_slot31": f"0x{uart0_vec:08X}",
        },
        "stack_audit": {
            "budget_bytes": STACK_BUDGET_BYTES,
            "heap_bytes": 0,
            "main_max_depth": main_depth,
            "uart0_isr_max_depth": uart0_depth,
            "systick_isr_max_depth": systick_depth,
            "nested_2level_exc_overhead": nested_exc_overhead,
            "worst_case_nested_bytes": worst_case_stack,
            "headroom_bytes": headroom,
            "headroom_percent": round(100.0 * headroom / STACK_BUDGET_BYTES, 1),
        },
        "hardware_accessed": False,
    }
    (HERE / "build_audit.json").write_text(json.dumps(audit, indent=2), encoding="utf-8")
    print("\n=== BUILD & IMAGE AUDIT PASSED ===")
    print(json.dumps(audit, indent=2))


if __name__ == "__main__":
    main()
