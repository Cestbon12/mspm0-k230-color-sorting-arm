"""Build the read-only G3519 UART7 servo scanner with Keil Arm Compiler 6."""

import hashlib
from pathlib import Path
import subprocess
import sys


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from hex_image import check_hex


def main():
    if not __debug__:
        raise SystemExit("Run without Python optimization so HEX validation is enabled.")

    app = HERE.relative_to(ROOT)
    sdk = Path("tools/build/g3519_toolchain/mspm0-sdk")
    classroom = Path("tools/build/robot1_classroom_review/firmware/g3519_wiring_test")
    bus = Path("firmware/lib/hiwonder_bus")
    output = Path("tools/build/g3519_bus_scan")
    compiler = Path("C:/Keil_v5/ARM/ARMCLANG/bin")
    drivers = sdk / "source/ti/driverlib"
    cmsis = sdk / "source/third_party/CMSIS/Core/Include"
    startup = sdk / "examples/nortos/LP_MSPM0G3519/driverlib/empty/keil/startup_mspm0g351x_uvision.s"
    scatter = Path("firmware/g3519_vision_test/keil_board/vision_main.sct")
    (ROOT / output).mkdir(parents=True, exist_ok=True)

    def run(tool, *args):
        subprocess.run([str(compiler / f"{tool}.exe"), *map(str, args)], cwd=ROOT, check=True)

    flags = ["--target=arm-arm-none-eabi", "-mcpu=cortex-m0plus", "-mthumb", "-std=c11", "-Oz",
             "-ffunction-sections", "-fdata-sections", "-D__MSPM0G3519__", "-Wall", "-Wextra", "-Werror"]
    flags.extend(f"-I{directory}" for directory in (app, classroom, bus, sdk / "source", cmsis))
    sources = [app / "main.c", classroom / "oled.c", bus / "hiwonder_bus.c",
               drivers / "dl_uart.c", drivers / "dl_common.c"]
    objects = []
    for source in sources:
        obj = output / f"{source.stem}.o"
        run("armclang", *flags, "-c", source, "-o", obj)
        objects.append(obj)

    startup_obj = output / "startup.o"
    run("armasm", "--cpu=Cortex-M0plus", "-o", startup_obj, startup)
    elf = output / "g3519_bus_scan.axf"
    run("armlink", "--cpu=Cortex-M0plus", "--strict", "--entry=Reset_Handler", "--scatter", scatter,
        "--map", "--symbols", "--list", output / "g3519_bus_scan.map", "--output", elf, *objects, startup_obj)

    candidate = output / "g3519_bus_scan_candidate.hex"
    run("fromelf", "--i32", "--output", candidate, elf)
    path = ROOT / candidate
    print(check_hex(path, main_end=0x80000, sram_end=0x20210000))
    print("SHA256", hashlib.sha256(path.read_bytes()).hexdigest())
    image = path.with_name("g3519_bus_scan.hex")
    path.replace(image)
    print(image)


if __name__ == "__main__":
    main()
