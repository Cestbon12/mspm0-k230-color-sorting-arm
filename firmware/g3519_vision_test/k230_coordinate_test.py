"""Send synthetic desk coordinates to the G3519 display test from CanMV IDE."""

SAMPLES = (("RED", 55, 90), ("GREEN", 25, 60), ("BLUE", 80, 120))


def encode_frame(color, x_mm, y_mm):
    if color not in ("RED", "GREEN", "BLUE"):
        raise ValueError("Expected RED, GREEN or BLUE")
    if type(x_mm) is not int or type(y_mm) is not int:
        raise ValueError("Coordinates must be integer millimeters")
    if not (0 <= x_mm <= 110 and 0 <= y_mm <= 180):
        raise ValueError("Coordinates are outside the 110 by 180 mm work area")

    body = "TEST,{},{},{}".format(color, x_mm, y_mm).encode("ascii")
    checksum = 0
    for value in body:
        checksum ^= value
    return body + "*{:02X}\n".format(checksum).encode("ascii")


def main():
    import os
    import time
    from machine import FPIOA, UART

    pins = FPIOA()
    pins.set_function(9, FPIOA.UART1_TXD, ie=0, oe=1, pu=1)
    uart = UART(UART.UART1, 115200)
    try:
        for _ in range(3):
            for sample in SAMPLES:
                os.exitpoint()
                packet = encode_frame(*sample)
                if uart.write(packet) != len(packet):
                    raise OSError("Incomplete UART test frame")
                print(packet.decode("ascii").strip())
                time.sleep_ms(1000)
    finally:
        uart.deinit()


if __name__ == "__main__":
    main()
