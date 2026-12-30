"""Build MSPM0G3507 K230 bidirectional UART test firmware and run full static/image checks.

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
    """Extract max stack depth per entry point from armlink's static callgraph HTML."""
    text = htm_path.read_text(encoding="utf-8", errors="replace")
    depths = {}
    # Match lines like: <P><STRONG><a name="[..]"></a>main</STRONG> (Thumb, ... bytes, Stack size N bytes, ...)
    # and armlink summary lines: Maximum Stack Usage = X bytes + Unknown(Untraceable Function Pointers)
    # Better: parse "Maximum Stack Usage" block for each entry symbol!
    summary = {}
    for m in re.finditer(
        r"Maximum Stack Usage\s*=\s*(\d+)\s*bytes(?:\s*\+\s*([^\r\n<]+))?",
        text,
    ):
        pass

    # Parse armlink --info=stack output or HTML entry points:
    # In armlink HTML, each root entry has:
    # <H3>Maximum Stack Usage = 48 bytes + Unknown(Functions without stacksize, Cycles, Untraceable Function Pointers)</H3>
    # Actually let's also capture each function's local stack and call chain from HTML.
    for m in re.finditer(
        r"<STRONG><a name=\"[^\"]+\"></a>([^<]+)</STRONG>\s*\([^,]+,\s*\d+\s*bytes,\s*Stack size\s*(\d+)\s*bytes",
        text,
    ):
        fn_name = m.group(1).strip()
        local_bytes = int(m.group(2))
        depths[fn_name] = local_bytes

    # Grab armlink's computed "Max Depth = X" (with or without "bytes") per symbol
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
    return depths, max_depth_by_fn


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

    run("armclang", *common, "-c", "comm_protocol.c", "-o", "Objects/comm_protocol.o")
    run("armclang", *common, "-c", "main.c", "-o", "Objects/main.o")
    run(
        "armclang",
        *common,
        "-c",
        "../vendor/mspm0_sdk/source/ti/driverlib/dl_uart.c",
        "-o",
        "Objects/dl_uart.o",
    )
    run(
        "armasm",
        "--cpu=Cortex-M0+",
        "--pd",
        "__MICROLIB SETA 1",
        "../keil/startup_mspm0g350x_uvision.s",
        "-o",
        "Objects/startup.o",
    )

    link_out = run(
        "armlink",
        "--cpu=Cortex-M0+",
        "--library_type=microlib",
        "--strict",
        "--scatter=../keil/robot_mspm0.sct",
        "--callgraph",
        "--callgraph_file=Objects/g3507_k230_comm_test.htm",
        "--summary_stderr",
        "--info=stack,summarysizes,totals,unused",
        "--map",
        "--list=Objects/g3507_k230_comm_test.map",
        "Objects/comm_protocol.o",
        "Objects/main.o",
        "Objects/dl_uart.o",
        "Objects/startup.o",
        "-o",
        "Objects/g3507_k230_comm_test.axf",
    )

    run(
        "fromelf",
        "--i32",
        "--output=Objects/g3507_k230_comm_test.hex",
        "Objects/g3507_k230_comm_test.axf",
    )
    run(
        "fromelf",
        "--bin",
        "--output=Objects/g3507_k230_comm_test.bin",
        "Objects/g3507_k230_comm_test.axf",
    )

    hex_path = objects / "g3507_k230_comm_test.hex"
    bin_path = objects / "g3507_k230_comm_test.bin"
    htm_path = objects / "g3507_k230_comm_test.htm"

    memory, hex_report = read_hex_memory(hex_path)
    raw_bin = bin_path.read_bytes()

    if min(memory) != 0 or len(raw_bin) != max(memory) + 1:
        raise ValueError("Unexpected binary image extent")
    if any(raw_bin[addr] != byte for addr, byte in memory.items()):
        raise ValueError("Intel HEX and ELF binary bytes differ!")

    # Verify key vector table slots against MSPM0G3507:
    # Slot 0: initial SP, Slot 1: Reset_Handler, Slot 15: SysTick_Handler,
    # Slot 29 (IRQ 13): UART1_IRQHandler, Slot 31 (IRQ 15): UART0_IRQHandler.
    vectors = struct.unpack("<32I", raw_bin[:128])
    initial_sp = vectors[0]
    reset_vec = vectors[1]
    systick_vec = vectors[15]
    uart1_vec = vectors[29]
    uart0_vec = vectors[31]

    for label, vec in [
        ("Reset_Handler", reset_vec),
        ("SysTick_Handler", systick_vec),
        ("UART1_IRQHandler", uart1_vec),
        ("UART0_IRQHandler", uart0_vec),
    ]:
        if not (vec & 1) or (vec & ~1) >= len(raw_bin):
            raise ValueError(f"Invalid vector for {label}: {hex(vec)}")

    # Parse static stack usage from linker HTML callgraph
    local_stacks, max_depths = parse_callgraph_max_depths(htm_path)
    main_max = max_depths.get("main", local_stacks.get("main", -1))
    systick_max = max_depths.get("SysTick_Handler", local_stacks.get("SysTick_Handler", -1))
    uart0_max = max_depths.get("UART0_IRQHandler", local_stacks.get("UART0_IRQHandler", -1))
    uart1_max = max_depths.get("UART1_IRQHandler", local_stacks.get("UART1_IRQHandler", -1))

    # Worst-case stack with full 3-level NVIC nesting:
    # main (thread) -> preempted by SysTick (prio 2) -> preempted by UART0 (prio 1) -> preempted by UART1 (prio 0)
    # Plus 1 extra Cortex-M0+ hardware exception frame (32B) + 4B alignment padding per exception (36B worst-case/level).
    nested_exc_overhead = 3 * (CORTEX_M0P_EXC_FRAME + 4)
    worst_case_stack = None
    stack_headroom = None
    if min(main_max, systick_max, uart0_max, uart1_max) >= 0:
        worst_case_stack = main_max + systick_max + uart0_max + uart1_max + nested_exc_overhead
        stack_headroom = STACK_BUDGET_BYTES - worst_case_stack
        if worst_case_stack >= STACK_BUDGET_BYTES:
            raise ValueError(f"Stack overflow risk: worst_case={worst_case_stack} >= {STACK_BUDGET_BYTES}")

    report = {
        **hex_report,
        "target_mcu": "MSPM0G3507",
        "hex_file": str(hex_path.relative_to(ROOT)).replace("\\", "/"),
        "hex_sha256": hashlib.sha256(hex_path.read_bytes()).hexdigest(),
        "bin_sha256": hashlib.sha256(raw_bin).hexdigest(),
        "hex_bin_exact_match": True,
        "vectors": {
            "initial_sp": hex(initial_sp),
            "Reset_Handler": hex(reset_vec),
            "SysTick_Handler": hex(systick_vec),
            "UART1_IRQHandler_slot29": hex(uart1_vec),
            "UART0_IRQHandler_slot31": hex(uart0_vec),
        },
        "stack_audit": {
            "configured_stack_bytes": STACK_BUDGET_BYTES,
            "configured_heap_bytes": 0,
            "main_max_depth_bytes": main_max,
            "SysTick_Handler_max_depth_bytes": systick_max,
            "UART0_IRQHandler_max_depth_bytes": uart0_max,
            "UART1_IRQHandler_max_depth_bytes": uart1_max,
            "nested_exception_hw_frame_bytes_3_levels_incl_align": nested_exc_overhead,
            "worst_case_nested_stack_bytes": worst_case_stack,
            "stack_headroom_bytes": stack_headroom,
        },
        "hardware_accessed": False,
    }

    (objects / "verification.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    print("\n=== VERIFICATION SUMMARY ===")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
