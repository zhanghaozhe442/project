"""码垛0x33目标索引、偏航角和完成反馈的离线回归测试。"""

import contextlib
import io
from itertools import permutations
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from agv_vision.serial_protocol import STM32Protocol
from stack_serial_protocol import StackSTM32Protocol
from test_stack_place import DryRunProtocol, StackPlaceFlow, parse_args


class StackPlaceLogicTest(unittest.TestCase):
    def args(self, slots=(4, 1, 3), extra=()):
        return parse_args([
            '--dry-run', '--first-round-colors', '1', '3', '4',
            '--first-round-positions', '1', '2', '3',
            '--order-colors', '1', '3', '4',
            '--slot-colors', *map(str, slots), *extra])

    def test_order_follows_first_round_physical_rings_instead_of_current_batch_slots(self):
        args = parse_args(['--dry-run', '--first-round-colors', '1', '3', '4',
                           '--first-round-positions', '3', '1', '2',
                           '--slot-colors', '4', '1', '3'])
        self.assertEqual(args.order_colors, [3, 4, 1])

    def test_ring_order_and_matching_slot_for_all_base_and_car_layouts(self):
        for positions in permutations((1, 2, 3)):
            base_colors = dict(zip(positions, (1, 3, 4)))
            for slots in permutations((1, 3, 4)):
                with self.subTest(positions=positions, slots=slots):
                    flow, protocol = self.flow(slots, extra=(
                        '--first-round-positions', *map(str, positions),
                        '--order-colors', '4', '3', '1'))
                    for ring in (1, 2, 3):
                        color = base_colors[ring]
                        self.assertEqual((flow.target_ring, flow.color), (ring, color))
                        candidates = [(dict(color_id=c, cx=100., cy=100.), (10.*c, -50., 200.))
                                      for c in (1, 3, 4)]
                        flow.step(candidates)
                        self.assertEqual(struct.unpack('<hhHf', self.frames(protocol)[-1][2:-2])[:3],
                                         (10*color, -50, slots.index(color) + 1))
                        flow.step(candidates)
                        self.assertEqual(flow.target_ring, ring)
                        protocol.is_crane_done = True
                        count = len(self.frames(protocol))
                        flow.step(candidates)
                        self.assertEqual(len(self.frames(protocol)), count)
                        self.assertIsNone(flow.xyz)
                    self.assertEqual(flow.phase, 'DONE')
                    self.assertIsNone(flow.target_ring)

    def test_visible_later_rings_cannot_skip_missing_current_ring(self):
        flow, protocol = self.flow()
        flow.step(self.candidate(3) + self.candidate(4))
        self.assertEqual((flow.target_ring, flow.color, flow.index), (1, 1, 0))
        self.assertFalse(self.frames(protocol))
        flow.step(self.candidate(1))
        protocol.is_crane_done = True
        flow.step(self.candidate(3))
        self.assertEqual((flow.target_ring, flow.color), (2, 3))
        count = len(self.frames(protocol))
        flow.step(self.candidate(1) + self.candidate(4))
        self.assertEqual(len(self.frames(protocol)), count)
        self.assertEqual(flow.target_ring, 2)

    def test_missing_or_invalid_base_ring_mapping_is_rejected(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parse_args(['--dry-run', '--first-round-colors', '1', '3', '4',
                        '--slot-colors', '4', '1', '3'])
        for mapping in ({}, {1: 1, 3: 1, 4: 3}, {1: 1, 3: 2, 2: 3}):
            args = self.args()
            args.ring_color_map = mapping
            with self.subTest(mapping=mapping), self.assertRaises(ValueError):
                StackPlaceFlow(args, DryRunProtocol(), emit=Mock())

    def test_second_batch_order_rejects_repeated_or_unknown_task_color(self):
        for order in (('1', '1', '4'), ('1', '3', '6')):
            with self.subTest(order=order), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    self.args(extra=('--order-colors', *order))

    def flow(self, slots=(4, 1, 3), extra=()):
        protocol = StackSTM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        flow = StackPlaceFlow(self.args(slots, extra), protocol, emit=Mock())
        return flow, protocol

    def candidate(self, color=1, x=100., z=375.):
        return [(dict(color_id=color, cx=x, cy=100.), (12., -50., z))]

    def frames(self, protocol):
        return [bytes(c.args[0]) for c in protocol._serial.write.call_args_list]

    def test_all_slot_permutations_send_current_target_index_only(self):
        for slots in permutations((1, 3, 4)):
            with self.subTest(slots=slots):
                flow, protocol = self.flow(slots)
                for color in (1, 3, 4):
                    start = len(self.frames(protocol))
                    for _ in range(3):
                        flow.step(self.candidate(color))
                    self.assertEqual(flow.phase, 'WAIT_DONE')
                    sent = self.frames(protocol)[start:]
                    self.assertEqual(len(sent), 3)
                    for frame in sent:
                        self.assertEqual(frame[1], 0x33)
                        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]),
                                         (12, -50, slots.index(color) + 1, 0.0))
                    flow.step(self.candidate(color))
                    self.assertEqual(len(self.frames(protocol)), start + 4)
                    protocol.is_crane_done = True
                    flow.step([])
                    self.assertIsNone(flow.xyz)
                self.assertEqual(flow.phase, 'DONE')
                self.assertEqual(flow.place_count, 3)
                self.assertTrue(all(f[1] == 0x33 for f in self.frames(protocol)))
                count = len(self.frames(protocol))
                flow.step(self.candidate())
                self.assertEqual(len(self.frames(protocol)), count)

    def test_first_frame_away_from_old_deadzone_accepts_completion(self):
        flow, protocol = self.flow()
        flow.step(self.candidate(x=300.))
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertEqual(len(self.frames(protocol)), 1)
        protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.phase, flow.index, flow.slot), ('ALIGN', 1, 3))
        self.assertEqual(len(self.frames(protocol)), 1)

    def test_invalid_detection_skips_send_without_starting_wait(self):
        flow, protocol = self.flow()
        for candidates in ([], self.candidate(3), self.candidate(z=0.)):
            flow.step(candidates)
            self.assertEqual(flow.phase, 'ALIGN')
            self.assertIsNone(flow.sent_at)
            self.assertFalse(self.frames(protocol))

    def test_failed_rawdata_waits_for_serial_without_resending_old_data(self):
        flow, protocol = self.flow()
        logs = []
        flow.serial_log = logs.append
        flow.clock = Mock(return_value=0.)
        protocol.rawdata_send = Mock(return_value=False)
        protocol.connect = Mock(return_value=False)
        protocol.disconnect = Mock()
        for _ in range(4):
            flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_SERIAL')
        protocol.rawdata_send.assert_called_once_with(12, -50, 2, yaw_angle=0.0)
        protocol.connect.assert_called_once()
        self.assertIn('TX_FAILED RAWDATA(0x33)', logs[0])
        self.assertIn('SERIAL_DISCONNECTED', logs[1])
        self.assertEqual((flow.index, flow.slot), (0, 2))
        self.assertFalse(self.frames(protocol))

    def test_completion_during_first_rawdata_send_is_preserved(self):
        flow, protocol = self.flow()
        calls = []

        def write(frame):
            calls.append(bytes(frame))
            if len(calls) == 1:
                protocol.is_crane_done = True
            return len(frame)

        protocol._serial.write.side_effect = write
        flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertTrue(protocol.is_crane_done)
        flow.step([])
        self.assertEqual(flow.index, 1)
        self.assertEqual(flow.slot, 3)
        self.assertEqual(len(calls), 1)

    def test_dry_run_and_simulated_completion(self):
        args = self.args()
        logs = []
        flow = StackPlaceFlow(args, DryRunProtocol(),
                             emit=Mock(), serial_log=logs.append)
        for _ in range(3):
            flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_DONE')
        flow.simulate_done()
        flow.step([])
        self.assertEqual(flow.slot, 3)
        self.assertTrue(all(log.startswith('DRY ') for log in logs))
        self.assertIn('DRY RX crane_done(0x43) simulated', logs)

    def test_missing_or_inconsistent_slot_colors_are_rejected(self):
        base = ['--dry-run', '--first-round-colors', '1', '3', '4',
                '--first-round-positions', '1', '2', '3']
        for slots in ([], ['1', '1', '3'], ['1', '2', '3']):
            with self.subTest(slots=slots), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    parse_args(base + (['--slot-colors', *slots] if slots else []))
                self.assertEqual(error.exception.code, 2)
        self.assertTrue(parse_args(['--preview-only']).preview_only)

    def test_serial_log_matches_successfully_sent_frames(self):
        flow, protocol = self.flow()
        flow.args.dry_run = False
        logs = []
        flow.serial_log = logs.append
        for _ in range(3):
            flow.step(self.candidate())
        frames = self.frames(protocol)
        self.assertEqual(len(logs), len(frames))
        for log, frame in zip(logs, frames):
            self.assertEqual(len(frame), 14)
            x, y, target, yaw = struct.unpack('<hhHf', frame[2:-2])
            self.assertIn('TX RAWDATA(0x33) x=%d y=%d mm target_index=%d' %
                          (x, y, target), log)
            self.assertIn('yaw_angle=%sdeg' % yaw, log)
            self.assertIn('placement=1 color=red(1) slot=2', log)
            self.assertNotIn(' z=', log)
            self.assertFalse(log.startswith('DRY '))
        flow.step([])
        self.assertEqual(len(logs), len(frames))

    def test_logging_failure_does_not_interrupt_completion_state(self):
        flow, protocol = self.flow()
        flow.serial_log = Mock(side_effect=RuntimeError('logger unavailable'))
        with contextlib.redirect_stderr(io.StringIO()):
            for _ in range(3):
                flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertEqual(len(self.frames(protocol)), 3)
        protocol.is_crane_done = True
        flow.step([])
        self.assertEqual(flow.index, 1)

    def test_ros_arguments(self):
        self.assertEqual(self.args().ros_topic, '/stack_place/serial_log')
        self.assertTrue(self.args(extra=('--ros',)).ros)
        self.assertTrue(self.args(extra=('--no-ros',)).no_ros)
        self.assertEqual(self.args(extra=('--ros-topic', '/custom/log')).ros_topic,
                         '/custom/log')
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.args(extra=('--ros', '--no-ros'))

    def test_rawdata_float_yaw_frame_and_checksum(self):
        for target in (1, 2, 3):
            for yaw in (0.0, -3.625, 0.125, 17.12345, -90.0, 90.0):
                with self.subTest(target=target, yaw=yaw):
                    _, protocol = self.flow()
                    self.assertTrue(protocol.rawdata_send(-32768, 32767, target, yaw))
                    frame, = self.frames(protocol)
                    self.assertEqual(len(frame), 14)
                    self.assertEqual(frame[:2], bytes([0x39, 0x33]))
                    x, y, sent_target, sent_yaw = struct.unpack('<hhHf', frame[2:-2])
                    self.assertEqual((x, y, sent_target), (-32768, 32767, target))
                    self.assertAlmostEqual(sent_yaw, yaw, places=5)
                    checksum = 0
                    for byte in frame[1:-2]:
                        checksum ^= byte
                    self.assertEqual(frame[-2:], bytes([checksum, 0xff]))

    def test_base_rawdata_protocol_has_fourteen_bytes(self):
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        protocol.rawdata_send(12, -50)
        frame, = self.frames(protocol)
        self.assertEqual(len(frame), 14)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, 0, 0.0))

    def test_invalid_index_and_nonfinite_yaw_are_not_sent(self):
        for target in (-1, 0, 4, 375, 1.5):
            _, protocol = self.flow()
            with self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, target, 0.0)
            self.assertFalse(self.frames(protocol))
        for yaw in (float('nan'), float('inf'), -float('inf')):
            _, protocol = self.flow()
            with self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, 2, yaw)
            self.assertFalse(self.frames(protocol))

    def test_raw_depth_stays_local_for_validation(self):
        flow, protocol = self.flow()
        flow.step(self.candidate(z=500.))
        frame, = self.frames(protocol)
        self.assertEqual(struct.unpack('<H', frame[6:8])[0], 2)
        self.assertEqual(flow.xyz[2], 500.)

    def test_rawdata_uses_filtered_vehicle_yaw_and_logs_it(self):
        flow, protocol = self.flow()
        logs = []
        flow.serial_log = logs.append
        for yaw in (1.25, 3.75, 0.0):
            flow.step(self.candidate(), {'ring_count': 2, 'yaw_angle': yaw})
        for frame, expected in zip(self.frames(protocol), (1.25, 2.25, 1.35)):
            self.assertAlmostEqual(struct.unpack('<f', frame[8:12])[0], expected, places=5)
        self.assertTrue(any('yaw_angle=2.25deg' in log for log in logs))
        protocol.is_crane_done = True
        flow.step([])
        self.assertIsNone(flow.yaw_filter.value)
        flow.step(self.candidate(color=3), {'ring_count': 3, 'yaw_angle': -2.5})
        self.assertEqual(struct.unpack('<f', self.frames(protocol)[-1][8:12])[0], -2.5)

    def test_yaw_detection_loss_resets_filter(self):
        invalid_results = (None, {'ring_count': 1, 'yaw_angle': 0.0},
                           {'ring_count': 2, 'yaw_angle': None},
                           {'ring_count': 3, 'yaw_angle': float('nan')})
        for invalid in invalid_results:
            with self.subTest(invalid=invalid):
                flow, protocol = self.flow()
                for result in ({'ring_count': 3, 'yaw_angle': 12.0}, invalid,
                               {'ring_count': 2, 'yaw_angle': -1.25}):
                    flow.step(self.candidate(x=105.), result)
                angles = [struct.unpack('<f', frame[8:12])[0]
                          for frame in self.frames(protocol)]
                self.assertEqual(angles, [12.0, 0.0, -1.25])

    def test_yaw_filter_handles_wraparound(self):
        flow, protocol = self.flow()
        for yaw in (179.0, -179.0):
            flow.step(self.candidate(x=105.), {'ring_count': 3, 'yaw_angle': yaw})
        frame = self.frames(protocol)[-1]
        self.assertAlmostEqual(struct.unpack('<f', frame[8:12])[0], 179.8, places=4)

    def test_timeout_still_stops_connected_wait_without_sending(self):
        flow, protocol = self.flow(extra=('--timeout', '1'))
        flow.clock = Mock(return_value=10.)
        for _ in range(3):
            flow.step(self.candidate())
        flow.clock.return_value = 12.
        flow.step([])
        self.assertEqual(flow.phase, 'ERROR')
        self.assertEqual(len(self.frames(protocol)), 3)

    def test_initial_connection_failure_retries_every_two_seconds(self):
        flow, protocol = self.flow()
        flow.clock = Mock(return_value=0.)
        protocol._connected = False
        protocol.disconnect = Mock()
        attempts = []

        def connect():
            attempts.append(flow.clock())
            protocol._connected = len(attempts) == 3
            return protocol._connected

        protocol.connect = Mock(side_effect=connect)
        for now in (0., 0.5, 1., 2., 3.9, 4.):
            flow.clock.return_value = now
            flow.step(self.candidate())
        self.assertEqual(attempts, [0., 2., 4.])
        self.assertEqual(flow.phase, 'ALIGN')
        self.assertEqual((flow.index, flow.slot), (0, 2))
        self.assertFalse(self.frames(protocol))
        self.assertEqual(protocol.disconnect.call_count, 3)
        flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol)), 1)

    def test_reconnect_resets_old_coordinates_and_yaw(self):
        flow, protocol = self.flow()
        flow.clock = Mock(return_value=0.)
        flow.step(self.candidate(), {'ring_count': 3, 'yaw_angle': 12.})
        self.assertEqual(flow.phase, 'WAIT_DONE')
        protocol._connected = False
        protocol.disconnect = Mock()
        protocol.connect = Mock(return_value=False)
        flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_SERIAL')
        self.assertIsNone(flow.xyz)
        self.assertIsNone(flow.yaw_filter.value)

        def connect():
            protocol._connected = True
            return True

        flow.clock.return_value = 2.
        protocol.connect.side_effect = connect
        flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol)), 1)
        flow.step([(dict(color_id=1, cx=105., cy=100.), (32., -20., 400.))],
                  {'ring_count': 2, 'yaw_angle': -2.5})
        self.assertEqual(struct.unpack('<hhHf', self.frames(protocol)[-1][2:-2]),
                         (32, -20, 2, -2.5))

    def test_wait_done_reconnect_pauses_timeout_and_resumes_fresh_stream(self):
        flow, protocol = self.flow(extra=('--timeout', '1'))
        flow.clock = Mock(return_value=0.)
        for _ in range(3):
            flow.step(self.candidate())
        protocol._connected = False
        protocol.disconnect = Mock()
        protocol.connect = Mock(return_value=False)
        flow.clock.return_value = 0.2
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_SERIAL')
        flow.clock.return_value = 50.
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_SERIAL')

        def connect():
            protocol._connected = True
            return True

        protocol.connect.side_effect = connect
        flow.clock.return_value = 100.
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertAlmostEqual(flow.sent_at, 99.8)
        self.assertIsNone(flow.xyz)
        flow.clock.return_value = 100.1
        flow.step([(dict(color_id=1, cx=100., cy=100.), (32., -20., 400.))])
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertEqual(len(self.frames(protocol)), 4)
        self.assertEqual(struct.unpack('<hhHf', self.frames(protocol)[-1][2:-2]),
                         (32, -20, 2, 0.0))
        self.assertEqual(flow.index, 0)
        protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.phase, flow.index, flow.slot), ('ALIGN', 1, 3))
        self.assertEqual(len(self.frames(protocol)), 4)

    def test_wait_done_keeps_streaming_fresh_xy_and_yaw(self):
        flow, protocol = self.flow()
        flow.clock = Mock(return_value=0.)
        for _ in range(3):
            flow.step(self.candidate(), {'ring_count': 3, 'yaw_angle': 1.25})
        self.assertEqual(flow.phase, 'WAIT_DONE')
        for value in range(4):
            flow.clock.return_value = value + 1.
            flow.step([(dict(color_id=1, cx=100., cy=100.),
                        (20. + value, -40. + value, 375.))],
                      {'ring_count': 2, 'yaw_angle': 3.75})
        frames = self.frames(protocol)
        self.assertEqual(len(frames), 7)
        self.assertEqual(struct.unpack('<hhHf', frames[-1][2:-2])[:3], (23, -37, 2))
        self.assertAlmostEqual(struct.unpack('<f', frames[3][8:12])[0], 2.25)
        self.assertEqual(flow.sent_at, 0.)
        protocol.disconnect = Mock()
        protocol.connect = Mock()
        protocol.is_crane_done = True
        flow.step(self.candidate())
        self.assertEqual((flow.index, flow.slot), (1, 3))
        self.assertEqual(len(self.frames(protocol)), 7)
        protocol.disconnect.assert_not_called()
        protocol.connect.assert_not_called()
        flow.step(self.candidate(color=3))
        self.assertEqual(struct.unpack('<H', self.frames(protocol)[-1][6:8])[0], 3)

    def test_wait_done_stream_does_not_restart_timeout(self):
        flow, protocol = self.flow(extra=('--timeout', '1'))
        flow.clock = Mock(return_value=0.)
        for _ in range(3):
            flow.step(self.candidate())
        for now in (0.2, 0.4, 0.8):
            flow.clock.return_value = now
            flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol)), 6)
        self.assertEqual(flow.sent_at, 0.)
        flow.clock.return_value = 1.1
        flow.step(self.candidate())
        self.assertEqual(flow.phase, 'ERROR')
        self.assertEqual(len(self.frames(protocol)), 6)

    def test_completion_during_wait_done_stream_is_preserved(self):
        flow, protocol = self.flow()
        for _ in range(3):
            flow.step(self.candidate())

        def write(frame):
            protocol.is_crane_done = True
            return len(frame)

        protocol._serial.write.side_effect = write
        flow.step(self.candidate())
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertTrue(protocol.is_crane_done)
        flow.step(self.candidate())
        self.assertEqual(flow.index, 1)
        self.assertEqual(len(self.frames(protocol)), 4)

    def test_completion_already_received_survives_reconnect(self):
        flow, protocol = self.flow()
        for _ in range(3):
            flow.step(self.candidate())
        protocol.is_crane_done = True
        protocol._connected = False
        protocol.disconnect = Mock()

        def connect():
            protocol._connected = True
            return True

        protocol.connect = Mock(side_effect=connect)
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertTrue(protocol.is_crane_done)
        flow.step([])
        self.assertEqual(flow.index, 1)
        self.assertEqual(len(self.frames(protocol)), 3)

    def test_io_errors_during_write_close_and_reconnect_do_not_crash(self):
        flow, protocol = self.flow()
        flow.clock = Mock(return_value=0.)
        protocol.rawdata_send = Mock(side_effect=OSError('USB unplugged'))
        protocol.disconnect = Mock(side_effect=OSError('close failed'))
        protocol.connect = Mock(side_effect=OSError('port not present'))
        flow.step(self.candidate())
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_SERIAL')
        protocol.connect.assert_called_once()
        self.assertFalse(self.frames(protocol))


if __name__ == '__main__':
    unittest.main()
