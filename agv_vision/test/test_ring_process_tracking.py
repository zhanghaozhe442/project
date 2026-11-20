"""粗加工真实流程与串口帧的环号回归测试，不打开摄像头或串口。"""

import contextlib
import importlib.util
import io
import os
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'test'))
from agv_vision.detection_filter import EmaFilterAngle
from agv_vision.ring_slot_tracker import RingSlotTracker
from agv_vision.ring_detector import RingDetector
from agv_vision.serial_protocol import STM32Protocol

path = os.environ.get('AGV_RING_PROCESS_SCRIPT', str(ROOT / 'test/test_ring_place_grab.py'))
spec = importlib.util.spec_from_file_location('ring_process_under_test', path)
process = importlib.util.module_from_spec(spec)
spec.loader.exec_module(process)


class RingProcessTrackingTests(unittest.TestCase):
    def setUp(self):
        self.flow = f = process.RingPlaceGrabTest.__new__(process.RingPlaceGrabTest)
        f.slot_tracker = RingSlotTracker(match_dist=40)
        f.detector = SimpleNamespace(center_x=240, center_y=150)
        f.args = SimpleNamespace(min_radius=10, timeout=0)
        f.converter = Mock()
        f.converter.ring_offset_to_mm.side_effect = lambda x, y, radius: (x, y)
        f.yaw_filter = EmaFilterAngle(alpha=0.4)
        f.target_ring = 1
        f._slot_px, f._slot_labels = {}, []
        f._dz_count, f.dz_frames_required = 0, 2
        f._waiting_done = False
        f._send_t0 = None
        f.dz_center = (16., -50.)
        f.cc_count = 0
        f.ros_pub = None
        f._in_deadzone_px = Mock(return_value=False)
        f.stm32 = STM32Protocol()
        f.stm32._serial = Mock(is_open=True)
        f.stm32._connected = True
        f.place_colors, f.ring_colors = [4, 1, 2], {1: 2, 2: 1, 3: 4}
        self.frame = np.zeros((300, 480, 3), np.uint8)

    def detect(self, centers):
        key = 'centers_3' if len(centers) == 3 else 'centers_2'
        return self.flow._detect_slots({'detected': True, key: centers, 'min_radius': 20}, self.frame)

    def initialize(self):
        for _ in range(3):
            slots = self.detect([(100, 150), (240, 150), (380, 150)])
        self.assertEqual(set(slots), {1, 2, 3})

    def test_integrated_constructor_selects_numbered_tracker_without_opening_camera(self):
        args = process.parse_args([])
        with patch.object(process, 'YoloDetector'), \
              patch.object(process, 'open_camera', side_effect=AssertionError('不能打开独立相机')), \
              contextlib.redirect_stdout(io.StringIO()):
            flow = process.RingPlaceGrabTest(args, protocol=self.flow.stm32)
        self.assertIsInstance(flow.slot_tracker, process.NumberedRingTracker)
        self.assertIsInstance(flow.digit_reader, process.RingDigitReader)
        self.assertIsInstance(flow.identity_worker, process.AsyncRingIdentifier)
        self.assertIsNone(flow.identity_worker._thread)

    def test_partial_visible_2_3_stays_2_3_in_mm_coordinates_and_labels(self):
        self.initialize()
        slots = self.detect([(240, 150), (380, 150)])
        self.assertEqual(slots, {2: (0., 0.), 3: (140., 0.)})
        self.assertEqual(self.flow._slot_labels, ['2', '3'])

    def test_ring3_leaves_view_with_exposure_changes_keeps_labels_and_serial_ids(self):
        self.initialize()
        for value in (10, 20, 30, 40):
            self.frame[:] = value
            slots = self.detect([(100, 150), (240, 150)])
            self.assertEqual(self.flow._slot_labels, ['1', '2'])
            self.assertEqual(slots, {1: (-140., 0.), 2: (0., 0.)})
        self.flow.target_ring = 2
        self.flow.step_place({}, slots)
        frame = bytes(self.flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(frame[1], 0x31)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (-16, 50, 2, 0.))
        self.flow.stm32._serial.write.reset_mock()
        self.flow.target_ring = 3
        self.flow.step_place({}, slots)
        self.flow.stm32._serial.write.assert_not_called()

    def test_missing_middle_ring_keeps_1_3_for_many_frames(self):
        self.initialize()
        for _ in range(40):
            slots = self.detect([(100, 150), (380, 150)])
            self.assertEqual(set(slots), {1, 3})
        self.assertEqual(self.flow._slot_labels, ['1', '3'])

    def test_actual_ring_detection_and_optical_flow_keep_ids_after_middle_occlusion(self):
        self.flow.detector = RingDetector({
            'hough_method': 'gradient', 'color_detect': False,
            'center_x': 240, 'center_y': 150, 'min_radius': 15,
            'max_radius': 65, 'min_dist': 80, 'hough_gradient_param2': 30})
        frame = np.full((300, 480, 3), 200, np.uint8)
        for x in (100, 240, 380):
            for radius, value in ((52, 0), (42, 200), (30, 0), (10, 200)):
                cv2.circle(frame, (x, 150), radius, (value,) * 3, -1)
        for _ in range(3):
            result = self.flow.detector.process_frame(frame)
            self.assertEqual(len(result.get('centers_3', [])), 3)
            slots = self.flow._detect_slots(result, frame)
        self.assertEqual(set(slots), {1, 2, 3})
        covered = frame.copy()
        covered[:, 175:306] = 200
        result = self.flow.detector.process_frame(covered)
        self.assertEqual(len(result.get('centers_2', [])), 2)
        slots = self.flow._detect_slots(result, covered)
        self.assertEqual(set(slots), {1, 3})
        self.assertEqual(self.flow._slot_labels, ['1', '3'])

    def test_actual_detections_keep_1_2_as_ring3_moves_out_with_no_optical_flow(self):
        self.flow.detector = RingDetector({
            'hough_method': 'gradient', 'color_detect': False,
            'center_x': 240, 'center_y': 150, 'min_radius': 15,
            'max_radius': 65, 'min_dist': 80, 'hough_gradient_param2': 30})

        def scene(shift):
            frame = np.full((300, 480, 3), 200, np.uint8)
            for x in (100 + shift, 240 + shift, 380 + shift):
                for radius, value in ((52, 0), (42, 200), (30, 0), (10, 200)):
                    cv2.circle(frame, (x, 150), radius, (value,) * 3, -1)
            return frame

        for _ in range(3):
            frame = scene(0)
            slots = self.flow._detect_slots(self.flow.detector.process_frame(frame), frame)
        self.assertEqual(set(slots), {1, 2, 3})
        with patch.object(cv2, 'goodFeaturesToTrack', return_value=None):
            for shift in range(10, 171, 10):
                frame = scene(shift)
                result = self.flow.detector.process_frame(frame)
                slots = self.flow._detect_slots(result, frame)
                self.assertTrue({1, 2}.issubset(slots), (shift, self.flow._slot_labels))
        self.assertEqual(set(slots), {1, 2})
        self.assertEqual(self.flow._slot_labels, ['1', '2'])

    def test_initialization_wait_does_not_stream_guessed_ring_coordinates(self):
        slots = self.detect([(240, 150), (380, 150)])
        self.assertEqual(slots, {})
        self.assertEqual(self.flow._slot_labels, ['?', '?'])
        self.flow.step_place({}, slots)
        self.flow.stm32._serial.write.assert_not_called()
        self.assertIn('initializing', self.flow._reason)

    def test_missing_target_does_not_send_ring2_coordinates_under_ring1_id(self):
        self.initialize()
        slots = self.detect([(240, 150), (380, 150)])
        self.flow.last_mm = (123., 456.)
        self.flow.step_place({}, slots)
        self.flow.stm32._serial.write.assert_not_called()
        self.assertEqual(self.flow._dz_count, 0)
        self.assertIsNone(self.flow.last_mm)

    def test_visible_ring3_sends_0x31_with_its_original_physical_id(self):
        self.initialize()
        slots = self.detect([(240, 150), (380, 150)])
        self.flow.target_ring = 3
        self.flow.step_place({}, slots)
        frame = bytes(self.flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(frame[1], 0x31)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (124, 50, 3, 0.))

    def test_grab_keeps_physical_ring_and_task_turntable_slot_mapping(self):
        self.initialize()
        slots = self.detect([(240, 150), (380, 150)])
        self.flow.target_ring = 3
        with contextlib.redirect_stdout(io.StringIO()):
            self.flow.step_grab({}, slots)
        frame = bytes(self.flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(frame[1], 0x33)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (140, 0, 1, 0.))


if __name__ == '__main__':
    unittest.main()
