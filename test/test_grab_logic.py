"""独立抓回的颜色/索引、14字节帧、反馈切换与重连离线测试。"""

import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from stack_serial_protocol import StackSTM32Protocol
from test_grab import GrabFlow, parse_args, run


class GrabLogicTest(unittest.TestCase):
    def args(self, extra=()):
        return parse_args(['--dry-run', '--colors', '2', '1', '4',
                           '--target-indices', '1', '3', '2', *extra])

    def flow(self, extra=()):
        protocol = StackSTM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        flow = GrabFlow(self.args(extra), protocol, emit=Mock(), clock=Mock(return_value=0.))
        return flow, protocol

    def candidate(self, color=2, xyz=(12., -50., 375.), area=100.):
        return [(dict(color_id=color, area=area, cx=100., cy=100.), xyz)]

    def frames(self, protocol):
        frames = [bytes(c.args[0]) for c in protocol._serial.write.call_args_list]
        for frame in frames:
            self.assertEqual(len(frame), 14)
            self.assertEqual(frame[:2], bytes([0x39, 0x33]))
            checksum = 0
            for value in frame[1:-2]:
                checksum ^= value
            self.assertEqual(frame[-2:], bytes([checksum, 0xff]))
        return frames

    def test_explicit_order_and_indices_without_action_commands(self):
        flow, protocol = self.flow()
        protocol.select_ring = Mock(side_effect=AssertionError('no 0x42'))
        protocol.crane_execute = Mock(side_effect=AssertionError('no 0x44'))
        for color, target in ((2, 1), (1, 3), (4, 2)):
            flow.step(self.candidate(color), {'ring_count': 2, 'yaw_angle': -3.625})
            self.assertEqual((flow.phase, flow.color, flow.target_index), ('WAIT_DONE', color, target))
            frame = self.frames(protocol)[-1]
            self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, target, -3.625))
            self.assertEqual(flow.xyz[2], 375.)
            flow.step(self.candidate(color, (20., -40., 400.)))
            self.assertEqual(struct.unpack('<hhHf', self.frames(protocol)[-1][2:-2])[:3],
                             (20, -40, target))
            count = len(self.frames(protocol))
            protocol.is_crane_done = True
            flow.step(self.candidate(color))
            self.assertEqual(len(self.frames(protocol)), count)
        self.assertEqual((flow.phase, flow.index), ('DONE', 3))
        self.assertIsNone(flow.color)
        self.assertIsNone(flow.target_index)
        protocol.select_ring.assert_not_called()
        protocol.crane_execute.assert_not_called()

    def test_argument_ranges_lengths_and_variable_target_count(self):
        self.assertEqual(self.args().colors, [2, 1, 4])
        args = parse_args(['--dry-run', '--colors', '6', '--indices', '2'])
        self.assertEqual((args.colors, args.target_indices), ([6], [2]))
        args = parse_args(['--dry-run', '--colors', '6', '2', '6', '4',
                           '--indices', '3', '1', '2', '1'])
        self.assertEqual(len(args.colors), 4)
        for argv in ([], ['--colors', '2'],
                     ['--colors', '2', '1', '--indices', '1'],
                     ['--colors', '7', '--indices', '1'],
                     ['--colors', '2', '--indices', '4'],
                     ['--colors', '2', '--indices', '1', '--conf', 'nan']):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parse_args(['--dry-run', *argv])
        self.assertTrue(parse_args(['--preview-only']).preview_only)

    def test_single_target_finishes_on_one_feedback(self):
        args = parse_args(['--dry-run', '--colors', '6', '--indices', '2'])
        _, protocol = self.flow()
        flow = GrabFlow(args, protocol, emit=Mock())
        flow.step(self.candidate(6))
        protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.phase, len(self.frames(protocol))), ('DONE', 1))

    def test_no_detection_invalid_depth_and_largest_same_color(self):
        flow, protocol = self.flow()
        for candidates in ([], self.candidate(1), self.candidate(xyz=(12., -50., 0.)),
                           self.candidate(xyz=(float('nan'), -50., 375.))):
            flow.step(candidates)
        self.assertEqual(flow.phase, 'ALIGN')
        self.assertFalse(self.frames(protocol))
        flow.step(self.candidate(area=200.) + self.candidate(xyz=(80., 90., 500.), area=300.))
        self.assertEqual(struct.unpack('<hhHf', self.frames(protocol)[0][2:-2])[:3], (80, 90, 1))

    def test_feedback_during_first_send_is_preserved(self):
        flow, protocol = self.flow()

        def write(frame):
            protocol.is_crane_done = True
            return len(frame)

        protocol._serial.write.side_effect = write
        flow.step(self.candidate())
        self.assertTrue(protocol.is_crane_done)
        self.assertEqual(flow.phase, 'WAIT_DONE')
        flow.step([])
        self.assertEqual((flow.index, flow.color, flow.target_index), (1, 1, 3))
        self.assertEqual(len(self.frames(protocol)), 1)

    def test_yaw_filter_logs_and_resets_on_target_change(self):
        flow, protocol = self.flow()
        logs = []
        flow.serial_log = logs.append
        for yaw in (1.25, 3.75):
            flow.step(self.candidate(), {'ring_count': 2, 'yaw_angle': yaw})
        self.assertAlmostEqual(struct.unpack('<f', self.frames(protocol)[-1][8:12])[0], 2.25)
        self.assertIn('target_index=1', logs[-1])
        self.assertIn('yaw_angle=2.25deg', logs[-1])
        protocol.is_crane_done = True
        flow.step([])
        self.assertIsNone(flow.yaw_filter.value)
        flow.step(self.candidate(1), {'ring_count': 2, 'yaw_angle': -0.125})
        self.assertEqual(struct.unpack('<f', self.frames(protocol)[-1][8:12])[0], -0.125)

    def test_initial_connection_retries_same_protocol_every_two_seconds(self):
        flow, protocol = self.flow()
        protocol._connected = False
        protocol.disconnect = Mock()
        attempts = []

        def connect():
            attempts.append(flow.clock())
            protocol._connected = len(attempts) == 3
            return protocol._connected

        protocol.connect = Mock(side_effect=connect)
        for now in (0., 1., 2., 3., 4.):
            flow.clock.return_value = now
            flow.step(self.candidate())
        self.assertEqual(attempts, [0., 2., 4.])
        self.assertEqual((flow.phase, flow.index, flow.target_index), ('ALIGN', 0, 1))
        self.assertFalse(self.frames(protocol))
        flow.step(self.candidate())
        self.assertEqual(len(self.frames(protocol)), 1)

    def test_reconnection_preserves_feedback_and_pauses_timeout(self):
        flow, protocol = self.flow(('--timeout', '1'))
        flow.step(self.candidate(), {'ring_count': 2, 'yaw_angle': 12.})
        protocol._connected = False
        protocol.disconnect = Mock()
        protocol.connect = Mock(return_value=False)
        flow.clock.return_value = 0.2
        flow.step([])
        self.assertIsNone(flow.xyz)
        self.assertIsNone(flow.yaw_filter.value)
        self.assertEqual(flow.phase, 'WAIT_SERIAL')
        protocol.is_crane_done = True

        def connect():
            protocol._connected = True
            protocol.is_crane_done = False
            return True

        protocol.connect.side_effect = connect
        flow.clock.return_value = 100.
        flow.step([])
        self.assertEqual(flow.phase, 'WAIT_DONE')
        self.assertAlmostEqual(flow.sent_at, 99.8)
        flow.step([])
        self.assertEqual((flow.index, flow.target_index), (1, 3))
        self.assertEqual(len(self.frames(protocol)), 1)

    def test_write_and_reconnection_oserrors_do_not_crash(self):
        flow, protocol = self.flow()
        protocol.rawdata_send = Mock(side_effect=OSError('USB unplugged'))
        protocol.disconnect = Mock(side_effect=OSError('close failed'))
        protocol.connect = Mock(side_effect=OSError('port unavailable'))
        flow.step(self.candidate())
        flow.step([])
        self.assertEqual((flow.phase, flow.index), ('WAIT_SERIAL', 0))
        self.assertFalse(self.frames(protocol))

    def test_stream_does_not_restart_timeout(self):
        flow, protocol = self.flow(('--timeout', '1'))
        for now in (0., 0.3, 0.8):
            flow.clock.return_value = now
            flow.step(self.candidate())
        self.assertEqual(flow.sent_at, 0.)
        flow.clock.return_value = 1.1
        flow.step(self.candidate())
        self.assertEqual((flow.phase, len(self.frames(protocol))), ('ERROR', 3))

    def test_run_connects_detection_and_serial_without_hardware(self):
        import numpy as np

        args = parse_args(['--colors', '2', '1', '4', '--indices', '1', '3', '2',
                           '--port', '/dev/fake-grab', '--headless', '--no-ros'])
        _, protocol = self.flow()
        protocol.disconnect = Mock()
        camera = Mock()
        camera.read.return_value = (True, np.zeros((480, 640, 3), dtype=np.uint8))

        def write(frame):
            protocol.on_rx_data('crane_done', bytes([0x43, 0xff, 0xff, 0x43]))
            protocol.is_crane_done = True
            return len(frame)

        protocol._serial.write.side_effect = write
        detections = [([], self.candidate(color)) for color in (2, 2, 1, 1, 4, 4)]
        with patch('material_serial.open_camera', return_value=(camera, 2)), \
                patch('material_serial.set_camera_resolution', return_value=(640, 480)), \
                patch('agv_vision.yolo_detector.YoloDetector'), \
                patch('agv_vision.ring_detector.RingDetector') as ring, \
                patch('stack_serial_protocol.StackSTM32Protocol', return_value=protocol), \
                patch('test_grab.detect_candidates', side_effect=detections), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            ring.return_value.process_frame.return_value = {'ring_count': 2, 'yaw_angle': 0.125}
            self.assertEqual(run(args), 0)
        self.assertEqual([struct.unpack('<H', f[6:8])[0] for f in self.frames(protocol)], [1, 3, 2])
        self.assertIn('收到抓回完成反馈 hex=43 ff ff 43', output.getvalue())
        camera.release.assert_called_once()
        protocol.disconnect.assert_called_once()


if __name__ == '__main__':
    unittest.main()
