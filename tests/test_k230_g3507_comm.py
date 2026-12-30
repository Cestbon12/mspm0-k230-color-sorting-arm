"""Unit tests for vision/k230/k230_g3507_comm_test.py (offline, no hardware)."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "k230_g3507_comm_test", ROOT / "vision/k230/k230_g3507_comm_test.py"
)
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


class TestK230G3507Comm(unittest.TestCase):
    def test_packet_format(self):
        self.assertEqual(MOD.make_ping_k230(1), b"PING K230 1\r\n")
        self.assertEqual(MOD.make_pong_k230(42), b"PONG K230 42\r\n")

    def test_empty_at_frame_xor(self):
        pkt = MOD.make_empty_at_frame(1).decode("ascii")
        self.assertTrue(pkt.startswith("@T,1,90,90,-1,-1,0,-1,-1,0,-1,-1,0*"))
        self.assertTrue(pkt.endswith("\r\n"))
        body, chk = pkt[1:-2].split("*")
        calc = 0
        for b in body.encode("ascii"):
            calc ^= b
        self.assertEqual(chk, f"{calc:02X}")

    def test_parse_g3507_line(self):
        self.assertEqual(MOD.parse_g3507_line("PING G3507 0"), ("PING", 0))
        self.assertEqual(MOD.parse_g3507_line("PING G3507 105"), ("PING", 105))
        self.assertEqual(MOD.parse_g3507_line("PONG G3507 7"), ("PONG", 7))
        self.assertEqual(MOD.parse_g3507_line("PING G3507 -1"), ("UNKNOWN", None))
        self.assertEqual(MOD.parse_g3507_line("PING G3507 12 "), ("UNKNOWN", None))
        self.assertEqual(MOD.parse_g3507_line("GARBAGE"), ("UNKNOWN", None))

    def test_line_accumulator_bounds_and_recovery(self):
        acc = MOD.LineAccumulator(max_len=16)
        lines, ovf = acc.feed_bytes(b"PING G3507 1\r\nPONG G3507 2\n")
        self.assertEqual(lines, ["PING G3507 1", "PONG G3507 2"])
        self.assertEqual(ovf, 0)

        # Overlong line discarded, next line recovered
        lines, ovf = acc.feed_bytes(b"A" * 30 + b"\nPING G3507 3\r\n")
        self.assertEqual(lines, ["PING G3507 3"])
        self.assertEqual(ovf, 1)

        # Control character discarded, next line recovered
        lines, ovf = acc.feed_bytes(b"BAD\x00BYTE\nPONG G3507 4\r\n")
        self.assertEqual(lines, ["PONG G3507 4"])
        self.assertEqual(ovf, 1)


if __name__ == "__main__":
    unittest.main()
