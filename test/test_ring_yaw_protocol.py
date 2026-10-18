"""0x31浮点偏航角与抓放触发的离线串口回归测试。"""

import contextlib
import io
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from ring_serial_protocol import RingSTM32Protocol
from agv_vision.detection_filter import EmaFilterAngle
from test_ring_place import CRANE_PLACE_REPEAT, RingPlaceTest
from test_ring_place_grab import RingPlaceGrabTest


class RingYawProtocolTest(unittest.TestCase):
    def protocol(self):
        proto = RingSTM32Protocol()
        proto._connected = True
        proto._serial = Mock(is_open=True)
        return proto

    def frames(self, proto):
        frames = [bytes(call.args[0])
                  for call in proto._serial.write.call_args_list]
        for frame in frames:
            self.assertEqual(frame[0], 0x39)
            self.assertEqual(frame[-1], 0xff)
            checksum = 0
            for byte in frame[1:-2]:
                checksum ^= byte
            self.assertEqual(frame[-2], checksum)
        return frames

    def flow(self, cls):
        flow = cls.__new__(cls)
        flow.stm32 = self.protocol()
        flow.yaw_filter = EmaFilterAngle(alpha=0.4)
        flow.ros_pub = None
        flow.args = SimpleNamespace(timeout=0)
        flow.target_ring = 2
        flow.align_center = (12., -50.)
        flow.dz_center = (12., -50.)
        flow.dz_size = (6., 4.)
        flow.dz_frames_required = 2
        flow._dz_count = 0
        flow._place_sent = flow._trig_sent = False
        flow._waiting_done = False
        flow._send_t0 = None
        flow.cc_count = 0
        flow._in_deadzone_px = Mock(return_value=True)
        return flow

    def test_float_yaw_roundtrip_and_checksum(self):
        for yaw in (0., 0.125, -0.375, 17.12345, -90., 90.):
            with self.subTest(yaw=yaw):
                proto = self.protocol()
                self.assertTrue(proto.circle_centre_send(-32768, 32767, 3, yaw))
                frame, = self.frames(proto)
                self.assertEqual(len(frame), 14)
                self.assertEqual(frame[1], 0x31)
                ox, oy, ring, actual = struct.unpack('<hhHf', frame[2:-2])
                self.assertEqual((ox, oy, ring), (-32768, 32767, 3))
                self.assertAlmostEqual(actual, yaw, places=5)

    def test_rawdata_is_fourteen_and_other_commands_are_ten_bytes(self):
        proto = self.protocol()
        proto.rawdata_send(12, -50, 375)
        proto.select_ring(2)
        proto.crane_execute(0)
        self.assertEqual([len(frame) for frame in self.frames(proto)], [14, 10, 10])

    def test_disconnected_does_not_write(self):
        proto = self.protocol()
        proto._connected = False
        self.assertFalse(proto.circle_centre_send(1, 2, 3, -1.25))
        proto._serial.write.assert_not_called()

    def test_place_stream_carries_yaw_and_never_rotates(self):
        for cls in (RingPlaceTest, RingPlaceGrabTest):
            with self.subTest(script=cls.__name__):
                flow = self.flow(cls)
                step = flow.step_align if cls is RingPlaceTest else flow.step_place
                with contextlib.redirect_stdout(io.StringIO()):
                    for _ in range(3):
                        step({'yaw_angle': -3.625, 'ring_count': 3, 'stable': False},
                             {2: (12., -50.)})
                frames = self.frames(flow.stm32)
                circle_frames = [frame for frame in frames if frame[1] == 0x31]
                self.assertEqual(len(circle_frames), 3)
                for frame in circle_frames:
                    self.assertEqual(struct.unpack('<hhHf', frame[2:-2]),
                                     (0, 0, 2, -3.625))
                self.assertNotIn(0x61, [frame[1] for frame in frames])
                repeats = CRANE_PLACE_REPEAT if cls is RingPlaceTest else 0
                self.assertEqual(sum(frame[1] == 0x44 for frame in frames), repeats)
                if cls is RingPlaceGrabTest:
                    self.assertTrue(all(frame[1] == 0x31 for frame in frames))

    def test_sent_yaw_is_smoothed_without_truncating(self):
        for cls in (RingPlaceTest, RingPlaceGrabTest):
            with self.subTest(script=cls.__name__):
                flow = self.flow(cls)
                flow._in_deadzone_px.return_value = False
                step = flow.step_align if cls is RingPlaceTest else flow.step_place
                for yaw in (1.25, 3.75, 0.0):
                    step({'yaw_angle': yaw, 'ring_count': 2}, {2: (12., -50.)})
                sent = [struct.unpack('<hhHf', f[2:-2])[-1]
                        for f in self.frames(flow.stm32) if f[1] == 0x31]
                for actual, expected in zip(sent, (1.25, 2.25, 1.35)):
                    self.assertAlmostEqual(actual, expected, places=5)

    def test_yaw_filter_handles_wraparound(self):
        for cls in (RingPlaceTest, RingPlaceGrabTest):
            with self.subTest(script=cls.__name__):
                flow = self.flow(cls)
                flow._in_deadzone_px.return_value = False
                step = flow.step_align if cls is RingPlaceTest else flow.step_place
                for yaw in (179., -179.):
                    step({'yaw_angle': yaw, 'ring_count': 3}, {2: (12., -50.)})
                frame = [f for f in self.frames(flow.stm32) if f[1] == 0x31][-1]
                self.assertAlmostEqual(struct.unpack('<f', frame[8:12])[0],
                                       179.8, places=4)

    def test_invalid_yaw_resets_history(self):
        invalid_results = ({'yaw_angle': 0., 'ring_count': 1}, {},
                           {'yaw_angle': None, 'ring_count': 2},
                           {'yaw_angle': float('nan'), 'ring_count': 3},
                           {'yaw_angle': float('inf'), 'ring_count': 3})
        for cls in (RingPlaceTest, RingPlaceGrabTest):
            for invalid in invalid_results:
                with self.subTest(script=cls.__name__, invalid=invalid):
                    flow = self.flow(cls)
                    flow._in_deadzone_px.return_value = False
                    step = flow.step_align if cls is RingPlaceTest else flow.step_place
                    step({'yaw_angle': 12., 'ring_count': 3}, {2: (12., -50.)})
                    step(invalid, {2: (12., -50.)})
                    self.assertIsNone(flow.yaw_filter.value)
                    step({'yaw_angle': -2.5, 'ring_count': 2}, {2: (12., -50.)})
                    sent = [struct.unpack('<f', f[8:12])[0]
                            for f in self.frames(flow.stm32) if f[1] == 0x31]
                    self.assertEqual(sent, [12., 0., -2.5])

    def test_restart_clears_yaw_history(self):
        for cls in (RingPlaceTest, RingPlaceGrabTest):
            with self.subTest(script=cls.__name__):
                flow = self.flow(cls)
                flow.detector = Mock()
                flow.slot_tracker = Mock()
                flow.ring_seq = [1, 2, 3]
                flow.yaw_filter.update(8.5)
                with contextlib.redirect_stdout(io.StringIO()):
                    flow.restart()
                self.assertIsNone(flow.yaw_filter.value)

    def test_grab_only_streams_coordinates_without_action_commands(self):
        flow = self.flow(RingPlaceGrabTest)
        flow.converter = Mock()
        flow.material_detector = Mock()
        flow.material_detector.detect_all.return_value = [
            {'color_id': 2, 'area': 100., 'box': (90., 90., 110., 110.)}]
        flow.material_detector.box_width_to_mm.return_value = (12., -50., 375.)
        with contextlib.redirect_stdout(io.StringIO()):
            flow.step_grab(None)
            self.assertEqual([frame[1] for frame in self.frames(flow.stm32)], [0x33])
            flow.step_grab(None)
            flow.step_grab(None)
        self.assertEqual([frame[1] for frame in self.frames(flow.stm32)],
                         [0x33, 0x33, 0x33])

    def test_place_grab_keeps_original_order_without_deadzone(self):
        flow = self.flow(RingPlaceGrabTest)
        flow.phase = 'place'
        flow.target_ring = 1
        flow.place_idx = flow.grab_idx = 0
        flow.place_count = flow.grab_count = 0
        flow.detector = Mock()
        flow.converter = Mock()
        flow.material_detector = Mock()
        flow.material_detector.box_width_to_mm.return_value = (80., 90., 375.)
        flow.stm32.crane_execute = Mock(side_effect=AssertionError('0x44 must not be sent'))
        flow.stm32.select_ring = Mock(side_effect=AssertionError('0x42 must not be sent'))
        with contextlib.redirect_stdout(io.StringIO()):
            for ring in (1, 2, 3):
                self.assertEqual((flow.phase, flow.target_ring), ('place', ring))
                start = len(self.frames(flow.stm32))
                flow.step_place({'ring_count': 3, 'yaw_angle': 0.125},
                                {ring: (80., 90.)})
                self.assertTrue(flow._waiting_done)
                flow.step_place({}, {ring: (81., 91.)})
                self.assertEqual([f[1] for f in self.frames(flow.stm32)[start:]],
                                 [0x31, 0x31])
                flow.stm32.is_crane_done = True
                flow.step_place({}, {})
                self.assertEqual(len(self.frames(flow.stm32)), start + 2)
            for ring in (3, 2, 1):
                self.assertEqual((flow.phase, flow.target_ring), ('grab', ring))
                flow.material_detector.detect_all.return_value = [
                    {'color_id': ring, 'area': 100., 'box': (0., 0., 20., 20.)}]
                start = len(self.frames(flow.stm32))
                flow.step_grab(None)
                self.assertTrue(flow._waiting_done)
                flow.step_grab(None)
                self.assertEqual([f[1] for f in self.frames(flow.stm32)[start:]],
                                 [0x33, 0x33])
                flow.stm32.is_crane_done = True
                flow.step_grab(None)
                self.assertEqual(len(self.frames(flow.stm32)), start + 2)
        self.assertEqual((flow.phase, flow.place_count, flow.grab_count), ('done', 3, 3))
        flow.stm32.crane_execute.assert_not_called()
        flow.stm32.select_ring.assert_not_called()

    def test_missing_target_ring_does_not_start_wait_timer(self):
        flow = self.flow(RingPlaceGrabTest)
        flow.target_ring = 1
        flow.step_place({}, {})
        flow.step_place({}, {2: (80., 90.)})
        self.assertEqual([f[1] for f in self.frames(flow.stm32)], [0x31])
        self.assertFalse(flow._waiting_done)
        self.assertIsNone(flow._send_t0)

    def test_failed_coordinates_do_not_start_wait_timer(self):
        flow = self.flow(RingPlaceGrabTest)
        flow.stm32.circle_centre_send = Mock(return_value=False)
        flow.step_place({}, {2: (80., 90.)})
        self.assertFalse(flow._waiting_done)
        flow.material_detector = Mock()
        flow.converter = Mock()
        flow.material_detector.detect_all.return_value = [
            {'color_id': 2, 'area': 100., 'box': (0., 0., 20., 20.)}]
        flow.material_detector.box_width_to_mm.return_value = (80., 90., 375.)
        flow.stm32.rawdata_send = Mock(return_value=False)
        flow.step_grab(None)
        self.assertFalse(flow._waiting_done)
        self.assertIsNone(flow._send_t0)
        self.assertFalse(self.frames(flow.stm32))


if __name__ == '__main__':
    unittest.main()
