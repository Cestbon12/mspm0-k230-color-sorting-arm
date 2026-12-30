# 亚博 K230 <-> MSPM0G3507 双向串口通信握手测试 (115200 8N1)
# 在 CanMV IDE K230 中运行；不依赖摄像头和屏幕，专门验证双串口收发链路。
#
# 接线核对（MSPM0G3507 扩展板 Uart1 白座 <-> K230 4 针通讯口）：
#   K230 IO9  (UART1 TX) -> MSPM0G3507 PA9 (UART1 RX)
#   K230 IO10 (UART1 RX) <- MSPM0G3507 PA8 (UART1 TX)
#   K230 GND             -- MSPM0G3507 GND
#   注意供电：插着 K230 USB-C 调试时，不要把扩展板 5V 与 K230 USB-C 同时并联供电。

TX_PIN = 9
RX_PIN = 10
BAUDRATE = 115200
PING_INTERVAL_MS = 1000
MAX_LINE_LEN = 128

# False: 仅做 PING/PONG 双向握手；True: 每次 PING 后附带发送一帧合法的空场 @T 测试帧
SEND_AT_SAMPLE = False


def make_ping_k230(seq):
    return ("PING K230 %d\r\n" % seq).encode("ascii")


def make_pong_k230(seq):
    return ("PONG K230 %d\r\n" % seq).encode("ascii")


def make_empty_at_frame(seq, pan=90, tilt=90):
    body = "T,%d,%d,%d,-1,-1,0,-1,-1,0,-1,-1,0" % (seq & 0xFFFF, pan, tilt)
    checksum = 0
    for b in body.encode("ascii"):
        checksum ^= b
    return ("@%s*%02X\r\n" % (body, checksum)).encode("ascii")


def parse_g3507_line(line):
    """Parse one ASCII line received from MSPM0G3507.

    Returns (kind, seq) where kind is 'PING', 'PONG', or 'UNKNOWN'.
    """
    if line.startswith("PING G3507 "):
        rest = line[11:]
        if rest.isdigit():
            return ("PING", int(rest))
    elif line.startswith("PONG G3507 "):
        rest = line[11:]
        if rest.isdigit():
            return ("PONG", int(rest))
    return ("UNKNOWN", None)


class LineAccumulator:
    """Bounded ASCII line accumulator; discards malformed/overlong lines cleanly."""

    def __init__(self, max_len=MAX_LINE_LEN):
        self.max_len = max_len
        self.buf = bytearray()
        self.discard = False

    def feed_bytes(self, data):
        lines = []
        overflows = 0
        for b in data:
            if b == 13 or b == 10:  # '\r' or '\n'
                if self.discard:
                    self.buf = bytearray()
                    self.discard = False
                    overflows += 1
                elif len(self.buf) > 0:
                    lines.append(self.buf.decode("ascii"))
                    self.buf = bytearray()
            elif self.discard:
                continue
            elif 32 <= b <= 126 and len(self.buf) < self.max_len:
                self.buf.append(b)
            else:
                self.buf = bytearray()
                self.discard = True
        return lines, overflows


def main():
    import os
    import time
    from machine import FPIOA, UART

    fpioa = FPIOA()
    fpioa.set_function(TX_PIN, FPIOA.UART1_TXD, ie=0, oe=1, pu=1)
    fpioa.set_function(RX_PIN, FPIOA.UART1_RXD, ie=1, oe=0, pu=1)
    uart = UART(
        UART.UART1,
        baudrate=BAUDRATE,
        bits=UART.EIGHTBITS,
        parity=UART.PARITY_NONE,
        stop=UART.STOPBITS_ONE,
    )

    acc = LineAccumulator()
    tx_ping = 0
    rx_pong = 0
    rx_ping = 0
    tx_pong = 0
    rx_bad = 0
    last_tx_seq = 0
    last_tx_ms = 0
    last_period_ms = time.ticks_ms()

    print("K230 <-> MSPM0G3507 UART1 COMM TEST START")
    print("TX=IO%d (to G3507 PA9) | RX=IO%d (from G3507 PA8) | %d 8N1" % (TX_PIN, RX_PIN, BAUDRATE))
    print("SEND_AT_SAMPLE =", SEND_AT_SAMPLE)

    try:
        while True:
            os.exitpoint()
            now = time.ticks_ms()

            raw = uart.read()
            if raw:
                lines, overflows = acc.feed_bytes(raw)
                rx_bad += overflows
                for line in lines:
                    kind, seq = parse_g3507_line(line)
                    if kind == "PING":
                        rx_ping += 1
                        pkt = make_pong_k230(seq)
                        written = uart.write(pkt)
                        if written == len(pkt):
                            tx_pong += 1
                            print("[RX] PING G3507 %d -> [TX] PONG K230 %d" % (seq, seq))
                        else:
                            print("[WARN] Incomplete PONG write:", written)
                    elif kind == "PONG":
                        rx_pong += 1
                        if seq == last_tx_seq and tx_ping > 0:
                            rtt = time.ticks_diff(now, last_tx_ms)
                            print("[RX] PONG G3507 %d (rtt=%dms)" % (seq, rtt))
                        else:
                            print("[RX] PONG G3507 %d" % seq)
                    else:
                        rx_bad += 1
                        print("[RX] UNKNOWN:", line[:64])

            if time.ticks_diff(now, last_period_ms) >= PING_INTERVAL_MS:
                last_period_ms = now
                tx_ping += 1
                last_tx_seq = tx_ping
                last_tx_ms = now
                pkt = make_ping_k230(tx_ping)
                written = uart.write(pkt)
                if written != len(pkt):
                    print("[WARN] Incomplete PING write:", written)
                if SEND_AT_SAMPLE:
                    at_pkt = make_empty_at_frame(tx_ping)
                    uart.write(at_pkt)
                print(
                    "[STAT] tx_ping=%d rx_pong=%d rx_ping=%d tx_pong=%d bad=%d"
                    % (tx_ping, rx_pong, rx_ping, tx_pong, rx_bad)
                )

            time.sleep_ms(5)
    except KeyboardInterrupt:
        print("Stopped by user")
    finally:
        try:
            uart.deinit()
        except Exception as exc:
            print("UART deinit error:", exc)


if __name__ == "__main__":
    main()
