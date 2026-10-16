"""码垛颜色映射和实际串口帧的离线回归测试，无需摄像头或串口。"""

import contextlib
import io
from itertools import permutations
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from agv_vision.serial_protocol import STM32Protocol
from test_stack_place import DryRunProtocol, StackPlaceFlow, parse_args


class StackPlaceLogicTest(unittest.TestCase):
    def args(self, slots=(4, 1, 3), extra=()):
        return parse_args([
            '--dry-run', '--first-round-colors', '1', '3', '4',
            '--slot-colors', *map(str, slots), *extra])

    def flow(self, slots=(4, 1, 3), extra=()):
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        flow = StackPlaceFlow(self.args(slots, extra), protocol,
                             lambda z: (100., 100.), emit=Mock())
        return flow, protocol

    def candidate(self, color=1, x=100.):
        return [(dict(color_id=color, cx=x, cy=100.), (12., -50., 375.))]

    def frames(self, protocol, command=None):
        frames = [bytes(c.args[0]) for c in protocol._serial.write.call_args_list]
        return [f for f in frames if command is None or f[1] == command]

    def test_all_slot_permutations_send_matching_color(self):
        for slots in permutations((1, 3, 4)):
            with self.subTest(slots=slots):
                flow, protocol = self.flow(slots)
                for color in (1, 3, 4):
                    for _ in range(3):
                        flow.step(self.candidate(color))
                    self.assertEqual(flow.phase, 'WAIT_DONE')
                    frame = self.frames(protocol, 0x44)[-1]
                    slot = slots.index(color) + 1
                    self.assertEqual(frame, bytes([
                        0x39, 0x44, 0, slot, 0, 0, 0, 0, 0x44 ^ slot, 0xff]))
                    count = len(self.frames(protocol))
                    flow.step(self.candidate(color))
                    self.assertEqual(len(self.frames(protocol)), count)
                    protocol.is_crane_done = True
                    flow.step([])
                    self.assertEqual(flow.count, 0)
                self.assertEqual(flow.phase, 'DONE')
                self.assertFalse(self.frames(protocol, 0x42))
                self.assertEqual([f[3] for f in self.frames(protocol, 0x44)],
                                 [slots.index(c) + 1 for c in (1, 3, 4)])

    def test_deadzone_requires_three_consecutive_matching_frames(self):
        flow, protocol = self.flow()
        for interruption in ([], self.candidate(3), self.candidate(x=104.)):
            flow.step(self.candidate())
            flow.step(self.candidate())
            self.assertFalse(self.frames(protocol, 0x44))
            flow.step(interruption)
            self.assertEqual(flow.count, 0)
        for _ in range(3):
            flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol, 0x44)), 1)

    def test_failed_trigger_stops_without_retry(self):
        flow, protocol = self.flow()
        protocol.crane_execute = Mock(return_value=False)
        for _ in range(4):
            flow.step(self.candidate())
        self.assertEqual(flow.phase, 'ERROR')
        protocol.crane_execute.assert_called_once_with(0, slot=2)

    def test_completion_during_send_survives_repeat_mode(self):
        flow, protocol = self.flow(extra=('--place-repeat', '3'))

        def write(frame):
            if frame[1] == 0x44:
                protocol.is_crane_done = True
            return len(frame)

        protocol._serial.write.side_effect = write
        for _ in range(3):
            flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol, 0x44)), 1)
        flow.step([])
        self.assertEqual(flow.index, 1)
        self.assertEqual(flow.slot, 3)

    def test_legacy_protocol_calls_keep_original_payload(self):
        _, protocol = self.flow()
        for action in (0, 1):
            self.assertTrue(protocol.crane_execute(action))
            frame = self.frames(protocol, 0x44)[-1]
            self.assertEqual(frame[2:8], bytes([action, 0, 0, 0, 0, 0]))
        for slot in (-1, 4, 256):
            with self.assertRaises(ValueError):
                protocol.crane_execute(0, slot=slot)

    def test_dry_run_and_legacy_repeat_alias(self):
        args = self.args(extra=('--select-repeat', '1'))
        flow = StackPlaceFlow(args, DryRunProtocol(), lambda z: (100., 100.),
                             emit=Mock())
        for _ in range(3):
            flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_DONE')
        flow.simulate_done()
        flow.step([])
        self.assertEqual(flow.slot, 3)

    def test_missing_or_inconsistent_slot_colors_are_rejected(self):
        base = ['--dry-run', '--first-round-colors', '1', '3', '4']
        for slots in ([], ['1', '1', '3'], ['1', '2', '3']):
            with self.subTest(slots=slots), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    parse_args(base + (['--slot-colors', *slots] if slots else []))
                self.assertEqual(error.exception.code, 2)
        self.assertTrue(parse_args(['--preview-only']).preview_only)


if __name__ == '__main__':
    unittest.main()
