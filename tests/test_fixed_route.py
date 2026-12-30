"""Deterministic K230 -> shared C vision gate -> seven-step dry-run checks.

No serial adapters, cameras, board drivers, or motor drivers are loaded. By
default this builds the same desktop C DLL as robot_sim.py. Use --library to
check an already built DLL instead. This suite verifies software routing only;
it does not validate joint positions, a collision-free path, or a real grasp.
"""
import argparse
import ctypes
import io
import json
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
LIBRARY_PATH = None


def vision_packet(seq, scene, *, bad_checksum=False):
    """Independent fixture encoder for the actual ASCII @T/XOR receiver."""
    slot = {
        'none': (-1, -1, 0, -1, -1, 0, -1, -1, 0),
        'RED': (320, 240, 5120, -1, -1, 0, -1, -1, 0),
        'GREEN': (-1, -1, 0, 320, 240, 5120, -1, -1, 0),
        'BLUE': (-1, -1, 0, -1, -1, 0, 320, 240, 5120),
        'multi': (320, 240, 5120, 180, 260, 4800, 150, 300, 4300),
    }[scene]
    body = ','.join(map(str, ('T', seq & 0xFFFF, 90, 90) + slot))
    checksum = 0
    for byte in body.encode('ascii'):
        checksum ^= byte
    if bad_checksum:
        checksum ^= 1
    return ('@%s*%02X\r\n' % (body, checksum)).encode('ascii')


class Fixture:
    """One DLL instance, explicitly reset for every test; virtual milliseconds."""
    def __init__(self, library_path):
        self.lib = ctypes.CDLL(str(library_path))
        self.lib.Sim_Init.argtypes = []
        self.lib.Sim_Init.restype = None
        self.lib.Sim_Receive.argtypes = [ctypes.c_char_p, ctypes.c_uint]
        self.lib.Sim_Receive.restype = None
        self.lib.Sim_Poll.argtypes = [ctypes.c_uint32]
        self.lib.Sim_Poll.restype = None
        self.lib.Sim_Command.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
        self.lib.Sim_Command.restype = ctypes.c_int
        for name in ('Sim_Status', 'Sim_NextLog'):
            getattr(self.lib, name).argtypes = []
            getattr(self.lib, name).restype = ctypes.c_char_p
        self.now = 0
        self.next_seq = 100
        self.transcript = []
        self.lib.Sim_Init()
        self.drain()

    def drain(self):
        lines = []
        while True:
            raw = self.lib.Sim_NextLog()
            if raw is None:
                break
            lines.append(raw.decode('ascii').rstrip())
        self.transcript.extend(lines)
        return lines

    def status(self):
        return json.loads(self.lib.Sim_Status().decode('ascii'))

    def poll(self, milliseconds=0):
        self.now = (self.now + milliseconds) & 0xFFFFFFFF
        self.lib.Sim_Poll(self.now)
        self.drain()
        return self.status()

    def receive(self, data, *, milliseconds=100, poll=True):
        self.now = (self.now + milliseconds) & 0xFFFFFFFF
        self.lib.Sim_Receive(data, len(data))
        if poll:
            self.lib.Sim_Poll(self.now)
        self.drain()
        return self.status()

    def observe(self, scene, *, seq=None, milliseconds=100, bad_checksum=False):
        if seq is None:
            seq = self.next_seq
        self.next_seq = (seq + 1) & 0xFFFF
        return self.receive(vision_packet(seq, scene, bad_checksum=bad_checksum),
                            milliseconds=milliseconds)

    def command(self, text):
        self.lib.Sim_Command(text.encode('ascii'), self.now)
        lines = self.drain()
        return self.status(), lines

    def prepare(self, scene='RED', *, first_seq=None):
        if first_seq is not None:
            self.next_seq = first_seq
        for frame_scene in ('none', 'none', scene, scene, scene):
            self.observe(frame_scene)
        return self.status()


class FixedRouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        global LIBRARY_PATH
        if LIBRARY_PATH is None:
            from build_robot_sim import build_library
            LIBRARY_PATH = build_library()
        cls.library_path = Path(LIBRARY_PATH).resolve()

    def setUp(self):
        self.sim = Fixture(self.library_path)

    def assert_not_ready(self):
        status = self.sim.status()
        self.assertEqual(status['vision_ready'], 0, status)
        return status

    def assert_evidence_cleared(self):
        status = self.assert_not_ready()
        self.assertEqual(status['vision_empty'], 0, status)
        self.assertEqual(status['vision_stable'], 0, status)
        return status

    def assert_start_rejected(self):
        previous = self.sim.status()
        status, lines = self.sim.command('START VISION')
        self.assertTrue(any('ERR DRY VISION_NOT_READY' in line for line in lines), lines)
        self.assertEqual(status['state'], previous['state'], status)
        self.assertEqual(status['ticket'], previous['ticket'], status)
        return status

    def assert_start(self, color, bin_name):
        status, lines = self.sim.command('START VISION')
        self.assertEqual(status['state'], 'RUNNING', (status, lines))
        self.assertEqual(status['color'], color, status)
        self.assertEqual(status['bin'], bin_name, status)
        return status

    def finish(self, color, bin_name):
        for step in range(7):
            status = self.sim.status()
            self.assertEqual(status['state'], 'RUNNING', status)
            self.assertEqual(status['step'], step, status)
            if step == 4:
                self.assertEqual(status['pose'], 'PLACE_' + color, status)
            self.sim.poll(1000)
        status = self.sim.status()
        self.assertEqual((status['state'], status['color'], status['bin']),
                         ('DONE', color, bin_name), status)

    def test_no_observations_cannot_start(self):
        self.assert_start_rejected()
        self.assertEqual(self.sim.status()['state'], 'IDLE')

    def test_each_color_traverses_real_receiver_and_all_seven_steps(self):
        for color, bin_name in (('RED', 'LEFT'), ('GREEN', 'CENTER'), ('BLUE', 'RIGHT')):
            with self.subTest(color=color):
                self.sim = Fixture(self.library_path)
                status = self.sim.prepare(color)
                self.assertEqual(status['vision_ready'], 1, status)
                self.assertEqual(status['vision_color'], color, status)
                self.assertEqual(status['state'], 'IDLE', status)
                self.assert_start(color, bin_name)
                self.finish(color, bin_name)
                self.assertEqual(sum('DRY DONE ' in line for line in self.sim.transcript), 1)

    def test_ready_does_not_automatically_start(self):
        self.sim.prepare()
        for _ in range(10):
            status = self.sim.observe('RED')
            self.assertEqual(status['state'], 'IDLE', status)
        self.assertEqual(status['vision_ready'], 1, status)

    def test_one_empty_frame_is_insufficient(self):
        self.sim.observe('none')
        for _ in range(3):
            self.sim.observe('RED')
        self.assert_start_rejected()

    def test_two_empty_frames_separated_by_target_are_not_consecutive(self):
        for scene in ('none', 'RED', 'none', 'RED', 'RED', 'RED'):
            self.sim.observe(scene)
        self.assert_start_rejected()

    def test_two_empty_then_only_two_target_frames_are_insufficient(self):
        for scene in ('none', 'none', 'RED', 'RED'):
            self.sim.observe(scene)
        self.assert_start_rejected()
        self.sim.observe('RED')
        self.assert_start('RED', 'LEFT')

    def test_visible_target_without_clear_scene_is_rejected(self):
        for _ in range(8):
            self.sim.observe('GREEN')
        self.assert_start_rejected()

    def test_duplicate_sequence_clears_even_previously_ready_evidence(self):
        self.sim.prepare()
        self.sim.observe('RED', seq=(self.sim.next_seq - 1) & 0xFFFF)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_nonconsecutive_sequence_clears_evidence(self):
        self.sim.prepare()
        self.sim.observe('RED', seq=(self.sim.next_seq + 1) & 0xFFFF)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_backward_sequence_clears_evidence(self):
        self.sim.prepare()
        self.sim.observe('RED', seq=(self.sim.next_seq - 2) & 0xFFFF)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_sequence_wraparound_is_consecutive(self):
        status = self.sim.prepare('BLUE', first_seq=65534)
        self.assertEqual(status['vision_ready'], 1, status)
        self.assert_start('BLUE', 'RIGHT')

    def test_sequence_zero_is_valid_for_first_observation(self):
        status = self.sim.prepare('GREEN', first_seq=0)
        self.assertEqual(status['vision_ready'], 1, status)
        self.assert_start('GREEN', 'CENTER')

    def test_multicolor_clears_all_evidence(self):
        self.sim.prepare()
        self.sim.observe('multi')
        self.assert_evidence_cleared()
        for _ in range(3):
            self.sim.observe('RED')
        self.assert_start_rejected()

    def test_color_change_cannot_reuse_previous_color_stability(self):
        for scene in ('none', 'none', 'RED', 'RED', 'GREEN'):
            self.sim.observe(scene)
        self.assert_not_ready()
        self.assert_start_rejected()
        for _ in range(2):
            self.sim.observe('GREEN')
        self.assert_start('GREEN', 'CENTER')

    def test_bad_checksum_clears_previously_ready_evidence(self):
        self.sim.prepare()
        self.sim.observe('RED', bad_checksum=True)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_bad_and_valid_frame_in_one_poll_are_all_discarded(self):
        self.sim.prepare()
        seq = self.sim.next_seq
        combined = vision_packet(seq, 'RED', bad_checksum=True) + vision_packet(seq + 1, 'RED')
        self.sim.next_seq = (seq + 2) & 0xFFFF
        self.sim.receive(combined)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_multiple_valid_frames_in_one_poll_do_not_satisfy_stability(self):
        self.sim.observe('none')
        self.sim.observe('none')
        seq = self.sim.next_seq
        combined = b''.join(vision_packet(seq + i, 'RED') for i in range(3))
        self.sim.next_seq = (seq + 3) & 0xFFFF
        self.sim.receive(combined)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_receiver_overrun_clears_previously_ready_evidence(self):
        self.sim.prepare()
        self.sim.receive(b'x' * 400)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_fragmented_frame_counts_only_after_complete_packet(self):
        self.sim.observe('none')
        self.sim.observe('none')
        self.sim.observe('RED')
        self.sim.observe('RED')
        seq = self.sim.next_seq
        packet = vision_packet(seq, 'RED')
        self.sim.next_seq = (seq + 1) & 0xFFFF
        self.sim.receive(packet[:10], milliseconds=10)
        self.assert_not_ready()
        status = self.sim.receive(packet[10:], milliseconds=10)
        self.assertEqual(status['vision_ready'], 1, status)
        self.assert_start('RED', 'LEFT')

    def test_freshness_boundary_499_ms_still_ready_500_ms_clears(self):
        self.sim.prepare()
        self.assertEqual(self.sim.poll(499)['vision_ready'], 1)
        self.sim.poll(1)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_freshness_timeout_is_correct_across_millisecond_wrap(self):
        self.sim.now = 0xFFFFFE0B
        self.sim.prepare()
        self.assertEqual(self.sim.now, 0xFFFFFFFF)
        self.assertEqual(self.sim.poll(499)['vision_ready'], 1)
        self.sim.poll(1)
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_after_timeout_new_target_frames_alone_cannot_rearm(self):
        self.sim.prepare()
        self.sim.poll(500)
        for _ in range(3):
            self.sim.observe('RED')
        self.assert_start_rejected()
        self.sim.prepare('GREEN')
        self.assert_start('GREEN', 'CENTER')

    def test_busy_flow_locks_selected_color_and_ignores_new_observations(self):
        self.sim.prepare('RED')
        initial = self.assert_start('RED', 'LEFT')
        for scene in ('none', 'none', 'GREEN', 'GREEN', 'GREEN'):
            status = self.sim.observe(scene)
            self.assertEqual((status['color'], status['bin']), ('RED', 'LEFT'), status)
            self.assertEqual(status['ticket'], initial['ticket'], status)
        self.assert_not_ready()
        self.sim.command('START VISION')
        self.assertEqual(self.sim.status()['ticket'], initial['ticket'])
        # Execution is an intentionally fixed dry-run once manually started;
        # later visibility does not retarget the in-progress object.
        self.sim.poll(500)
        self.assertEqual(self.sim.status()['step'], 1)
        for _ in range(6):
            self.sim.poll(1000)
        self.assertEqual((self.sim.status()['state'], self.sim.status()['bin']), ('DONE', 'LEFT'))

    def test_reset_after_done_requires_new_clear_and_manual_command(self):
        self.sim.prepare()
        self.assert_start('RED', 'LEFT')
        self.finish('RED', 'LEFT')
        self.sim.command('RESET')
        for _ in range(4):
            self.sim.observe('RED')
        self.assert_start_rejected()
        status = self.sim.prepare('BLUE')
        self.assertEqual(status['state'], 'IDLE', status)
        self.assert_start('BLUE', 'RIGHT')

    def test_reset_after_stop_requires_new_clear(self):
        self.sim.prepare()
        self.assert_start('RED', 'LEFT')
        status, _ = self.sim.command('STOP')
        self.assertEqual(status['state'], 'ABORTED', status)
        self.sim.command('RESET')
        for _ in range(3):
            self.sim.observe('RED')
        self.assert_start_rejected()
        self.sim.prepare('GREEN')
        self.assert_start('GREEN', 'CENTER')

    def test_reset_while_idle_discards_previously_ready_evidence(self):
        self.sim.prepare()
        self.sim.command('RESET')
        self.assert_evidence_cleared()
        self.assert_start_rejected()

    def test_paused_observations_cannot_change_locked_route_or_rearm(self):
        self.sim.prepare('BLUE')
        self.assert_start('BLUE', 'RIGHT')
        status, _ = self.sim.command('PAUSE')
        self.assertEqual(status['state'], 'PAUSED', status)
        for scene in ('none', 'none', 'RED', 'RED', 'RED'):
            self.sim.observe(scene)
        self.assert_not_ready()
        self.assertEqual((self.sim.status()['color'], self.sim.status()['bin']), ('BLUE', 'RIGHT'))
        self.sim.command('RESUME')
        self.finish('BLUE', 'RIGHT')


def main():
    global LIBRARY_PATH
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, help='Use an already built shared C DLL')
    parser.add_argument('--report', type=Path, help='Optional JSON result/transcript artifact')
    args = parser.parse_args()
    if args.library is not None:
        LIBRARY_PATH = args.library.resolve(strict=True)
    capture = io.StringIO()
    runner = unittest.TextTestRunner(stream=capture, verbosity=2)
    result = runner.run(unittest.defaultTestLoader.loadTestsFromTestCase(FixedRouteTests))
    transcript = capture.getvalue()
    print(transcript, end='')
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps({
            'suite': 'fixed_route_shared_c_integration',
            'library': str(LIBRARY_PATH),
            'tests_run': result.testsRun,
            'failures': len(result.failures),
            'errors': len(result.errors),
            'passed': result.wasSuccessful(),
            'serial_ports_opened': False,
            'hardware_drivers_loaded': False,
            'physical_route_validated': False,
            'transcript': transcript,
        }, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    return 0 if result.wasSuccessful() else 1


if __name__ == '__main__':
    raise SystemExit(main())
