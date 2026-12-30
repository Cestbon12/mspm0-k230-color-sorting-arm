"""Cross-compile and verify the G3519 MAIN-only coordinate receiver."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from hex_image import check_hex


def local(path):
    return os.path.relpath(path, ROOT) if path.is_relative_to(ROOT) else str(path)


def build(sdk, compiler, classroom):
    output = ROOT / "tools/build/g3519_vision_firmware"
    output.mkdir(parents=True, exist_ok=True)
    config = HERE / "keil_board"
    drivers = sdk / "source/ti/driverlib"
    cmsis = sdk / "source/third_party/CMSIS/Core/Include"
    example = sdk / "examples/nortos/LP_MSPM0G3519/driverlib/empty/keil"
    sources = [HERE / "main.c", HERE / "vision_test_frame.c",
               config / "ti_msp_dl_config.c", classroom / "oled.c",
               drivers / "dl_uart.c", drivers / "dl_common.c"]
    startup = example / "startup_mspm0g351x_uvision.s"
    scatter = config / "vision_main.sct"
    for path in [*sources, startup, scatter]:
        if not path.is_file():
            raise FileNotFoundError(path)

    def call(tool, *arguments):
        path = compiler / (tool + (".exe" if os.name == "nt" else ""))
        if not path.is_file():
            raise FileNotFoundError(path)
        subprocess.run([str(path), *arguments], cwd=ROOT, check=True)

    flags = ["--target=arm-arm-none-eabi", "-mcpu=cortex-m0plus", "-mthumb",
             "-std=c11", "-Oz", "-ffunction-sections", "-fdata-sections",
             "-D__MSPM0G3519__", "-Wall", "-Wextra"]
    flags += ["-I" + local(path) for path in (HERE, config, classroom, sdk / "source", cmsis)]
    objects = []
    for source in sources:
        obj = output / (source.stem + ".o")
        call("armclang", *flags, "-c", local(source), "-o", local(obj))
        objects.append(local(obj))

    startup_obj = output / "startup.o"
    call("armasm", "--cpu=Cortex-M0plus", "-o", local(startup_obj), local(startup))
    objects.append(local(startup_obj))
    elf = output / "g3519_vision_rx.axf"
    link_map = output / "g3519_vision_rx.map"
    call("armlink", "--cpu=Cortex-M0plus", "--strict", "--entry=Reset_Handler",
         "--scatter", local(scatter), "--map", "--list", local(link_map),
         "--output", local(elf), *objects)

    candidate = output / "g3519_vision_rx_candidate.hex"
    call("fromelf", "--i32", "--output", local(candidate), local(elf))
    report = check_hex(candidate, main_end=0x80000, sram_end=0x20210000)
    report["sha256"] = hashlib.sha256(candidate.read_bytes()).hexdigest()
    final = output / "g3519_vision_rx.hex"
    candidate.replace(final)
    print(json.dumps(report, indent=2))
    print(final)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path,
                        default=ROOT / "tools/build/g3519_toolchain/mspm0-sdk")
    parser.add_argument("--keil-bin", type=Path, default=Path("C:/Keil_v5/ARM/ARMCLANG/bin"))
    parser.add_argument("--classroom", type=Path,
                        default=ROOT / "tools/build/robot1_classroom_review/firmware/g3519_wiring_test")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Run without Python optimization to validate the HEX image.")
    build(args.sdk.resolve(), args.keil_bin.resolve(), args.classroom.resolve())


if __name__ == "__main__":
    main()
