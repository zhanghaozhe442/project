"""绝对数字环号：无需三环初始化；验证OCR、遮挡及真实串口边界。"""

import importlib.util
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.ring_digit_reader import RingDigitReader, default_model_dir
from agv_vision.ring_detector import RingDetector
import test_ring_process_tracking as fixtures


def observations(labels, centers=None):
    centers = centers or [(100 + index * 140, 150) for index in range(len(labels))]
    return [dict(cx=x, cy=y, ring_id=label, id_confidence=0.99)
            for (x, y), label in zip(centers, labels)]


class AbsoluteRingIdentityTests(unittest.TestCase):
    def confirm(self, tracker, detections):
        for _ in range(3):
            output = tracker.update(detections)
        return [item['slot_id'] for item in output]

    def test_two_rings_initialize_from_digits_without_third(self):
        tracker = NumberedRingTracker()
        self.assertEqual(self.confirm(tracker, observations([2, 3])), [2, 3])

    def test_single_ring_can_establish_absolute_id(self):
        tracker = NumberedRingTracker()
        self.assertEqual(self.confirm(tracker, observations([3])), [3])

    def test_left_to_right_is_not_assumed_to_be_1_2_3(self):
        tracker = NumberedRingTracker()
        self.assertEqual(self.confirm(tracker, observations([3, 1, 2])), [3, 1, 2])

    def test_three_becomes_two_with_no_flow_or_third_ring(self):
        tracker = NumberedRingTracker()
        self.confirm(tracker, observations([1, 2, 3]))
        for _ in range(40):
            self.assertEqual([item['slot_id'] for item in tracker.update(observations([1, 2]))], [1, 2])
        self.assertEqual(tracker.get_missing_slots(), [3])

    def test_duplicate_recognized_digits_are_withheld(self):
        tracker = NumberedRingTracker()
        self.assertEqual(self.confirm(tracker, observations([1, 1, 3])), [3])
        self.assertIn('duplicate', tracker.status)

    def test_one_bad_digit_cannot_immediately_change_confirmed_id(self):
        tracker = NumberedRingTracker()
        self.confirm(tracker, observations([1]))
        self.assertEqual(tracker.update(observations([2])), [])
        self.assertEqual(tracker.update(observations([1])), [])
        self.assertEqual(self.confirm(tracker, observations([1])), [1])

    def test_memory_expires_if_number_remains_unreadable(self):
        tracker = NumberedRingTracker(memory_frames=3)
        self.confirm(tracker, observations([2]))
        for _ in range(3):
            self.assertEqual([item['slot_id'] for item in tracker.update(observations([None]))], [2])
        self.assertEqual(tracker.update(observations([None])), [])
        self.assertEqual(self.confirm(tracker, observations([2])), [2])

    def test_reentry_after_large_camera_jump_uses_digits_without_three_rings(self):
        tracker = NumberedRingTracker(match_dist=30)
        self.confirm(tracker, observations([1, 2, 3]))
        for _ in range(20):
            self.assertEqual(tracker.update([]), [])
        self.assertEqual(self.confirm(tracker, observations([3, 2], [(400, 100), (250, 110)])), [3, 2])
        self.assertLessEqual(len(tracker._tracks), 3)

    def test_unreadable_three_rings_never_get_positional_ids(self):
        tracker = NumberedRingTracker()
        self.assertEqual(self.confirm(tracker, observations([None, None, None])), [])

    def test_conflicting_identity_sources_invalidate_cached_id_immediately(self):
        tracker = NumberedRingTracker()
        self.confirm(tracker, observations([1]))
        conflict = observations([None])
        conflict[0]['id_conflict'] = True
        self.assertEqual(tracker.update(conflict), [])
        self.assertEqual(tracker.update(observations([None])), [])

    def test_background_motion_does_not_prevent_digit_confirmation(self):
        tracker = NumberedRingTracker(match_dist=30)
        motion = np.array([[1., 0., 85.], [0., 1., 0.]])
        with patch.object(tracker, '_camera_motion', return_value=motion):
            self.assertEqual(self.confirm(tracker, observations([1, 2])), [1, 2])

    def test_unidentified_nearby_false_circle_does_not_shrink_spacing_memory(self):
        tracker = NumberedRingTracker()
        self.confirm(tracker, observations([1, 2]))
        tracker.update(observations([1, None], [(100, 150), (120, 150)]))
        self.assertEqual(tracker._spacing, 140.)


class CoveredRingIdentityTests(unittest.TestCase):
    def setUp(self):
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        self.flow, self.frame = case.flow, case.frame
        self.flow.digit_reader = Mock()
        self.flow.slot_tracker = NumberedRingTracker()
        self.flow.ring_colors = {1: 4, 2: 1, 3: 2}
        self.flow._placed_rings = {1, 2, 3}
        self.flow.material_detector = Mock()
        self.flow.material_detector.detect_all.return_value = [
            dict(color_id=4, cx=100., cy=150., conf=0.99),
            dict(color_id=1, cx=240., cy=150., conf=0.99)]
        self.result = dict(detected=True, centers_2=[(100, 150), (240, 150)], min_radius=20)

    def test_placed_material_colors_hold_ids_after_digits_are_covered(self):
        for _ in range(30):
            slots = self.flow._detect_slots(self.result, self.frame)
        self.assertEqual(set(slots), {1, 2})
        self.assertEqual(self.flow._slot_labels, ['1', '2'])

    def test_unplaced_objects_cannot_supply_ring_identity(self):
        self.flow._placed_rings.clear()
        for _ in range(3):
            slots = self.flow._detect_slots(self.result, self.frame)
        self.assertEqual(slots, {})
        self.flow.material_detector.detect_all.assert_not_called()

    def test_material_far_from_circle_cannot_identify_it(self):
        self.flow.material_detector.detect_all.return_value = [dict(color_id=4, cx=400., cy=250., conf=0.99)]
        for _ in range(3):
            slots = self.flow._detect_slots(self.result, self.frame)
        self.assertEqual(slots, {})

    def test_digit_color_disagreement_withholds_identity(self):
        def wrong_digit(frame, detections, result):
            detections[0].update(ring_id=2, id_confidence=0.99)
        self.flow.digit_reader.annotate.side_effect = wrong_digit
        for _ in range(3):
            slots = self.flow._detect_slots(self.result, self.frame)
        self.assertNotIn(1, slots)
        self.assertNotIn('1', self.flow._slot_labels)


HAS_OCR = importlib.util.find_spec('rapidocr') is not None and bool(list(default_model_dir().glob('*rec*.onnx')))


@unittest.skipUnless(HAS_OCR, '需要已安装的OCR依赖及离线模型')
class ActualDigitRecognitionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reader = RingDigitReader()
        cls.reader.load()

    @staticmethod
    def number(label):
        frame = np.full((160, 160, 3), 255, np.uint8)
        text = str(label)
        size, _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 1.3, 3)
        cv2.putText(frame, text, (80 - size[0] // 2, 80 + size[1] // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 0, 0), 3, cv2.LINE_AA)
        return frame

    def test_real_model_recognizes_1_2_3_in_all_four_orientations(self):
        for label in (1, 2, 3):
            for turns in range(4):
                with self.subTest(label=label, turns=turns):
                    frame = np.ascontiguousarray(np.rot90(self.number(label), turns))
                    actual, score = self.reader.read(frame, 80, 80, 60)
                    self.assertEqual(actual, label)
                    self.assertGreaterEqual(score, 0.92)

    def test_blank_and_partial_center_do_not_get_a_number(self):
        blank = np.full((160, 160, 3), 255, np.uint8)
        self.assertEqual(self.reader.read(blank, 80, 80, 60), (None, 0.))
        self.assertEqual(self.reader.read(self.number(3), 5, 5, 60), (None, 0.))

    def test_real_ocr_partial_pair_drives_original_ids_on_wire(self):
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        flow = case.flow
        flow.digit_reader = self.reader
        flow.slot_tracker = NumberedRingTracker()
        frame = np.full((300, 480, 3), 255, np.uint8)
        for x, label in ((100, 2), (300, 3)):
            tile = self.number(label)
            frame[70:230, x - 80:x + 80] = tile
        result = dict(detected=True, centers_2=[(100, 150), (300, 150)], min_radius=60)
        for _ in range(3):
            slots = flow._detect_slots(result, frame)
        self.assertEqual(flow._slot_labels, ['2', '3'])
        self.assertEqual(set(slots), {2, 3})
        flow.target_ring = 3
        flow.step_place({}, slots)
        wire = bytes(flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(wire[1], 0x31)
        self.assertEqual(struct.unpack('<hhHf', wire[2:-2])[2], 3)

    def test_outer_circle_roi_labels_digit_but_hough_center_drives_xy(self):
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        flow = case.flow
        flow.digit_reader = self.reader
        flow.slot_tracker = NumberedRingTracker()
        frame = np.full((300, 480, 3), 255, np.uint8)
        for x, label in ((120, 2), (320, 3)):
            frame[70:230, x - 80:x + 80] = self.number(label)
        # 数字框有意偏离Hough圆心20px，并超出最小圆的ROI。
        result = dict(detected=True, centers_2=[(100, 150), (300, 150)], min_radius=10,
                      circles=[(100, 150, 60), (100, 150, 10), (300, 150, 60), (300, 150, 10)])
        for _ in range(3):
            slots = flow._detect_slots(result, frame)
        self.assertEqual(flow._slot_labels, ['2', '3'])
        self.assertEqual(slots, {2: (-140., 0.), 3: (60., 0.)})
        flow.target_ring = 3
        flow.step_place({}, slots)
        wire = bytes(flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(struct.unpack('<hhHf', wire[2:-2]), (44, 50, 3, 0.))

    def test_actual_hough_and_ocr_keep_reversed_absolute_ids_after_ring_leaves(self):
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        flow = case.flow
        flow.digit_reader = self.reader
        flow.slot_tracker = NumberedRingTracker()
        flow.detector = RingDetector(dict(hough_method='gradient', color_detect=False,
                                         min_radius=15, max_radius=75, min_dist=100,
                                         hough_gradient_param2=30))

        def scene(labels):
            frame = np.full((320, 640, 3), 240, np.uint8)
            for x, label in labels:
                for radius, value in ((65, 0), (57, 240), (49, 0), (41, 240), (33, 0), (25, 240)):
                    cv2.circle(frame, (x, 160), radius, (value,) * 3, -1)
                text = str(label)
                size, _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
                cv2.putText(frame, text, (x - size[0] // 2, 160 + size[1] // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
            return frame

        frame = scene(((120, 3), (320, 2), (520, 1)))
        for _ in range(3):
            slots = flow._detect_slots(flow.detector.process_frame(frame), frame)
        self.assertEqual(flow._slot_labels, ['3', '2', '1'])
        frame = scene(((320, 2), (520, 1)))
        for _ in range(5):
            slots = flow._detect_slots(flow.detector.process_frame(frame), frame)
            self.assertEqual(set(slots), {1, 2})
            self.assertEqual(flow._slot_labels, ['2', '1'])


if __name__ == '__main__':
    unittest.main()
