"""三环编号在遮挡、相机平移和重新定位时的回归测试，不使用相机或串口。"""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.material_detector import MaterialSlotTracker
from agv_vision.ring_slot_tracker import RingSlotTracker


CENTERS = np.array([[100., 150.], [240., 150.], [380., 150.]])


def detections(points):
    return [{'cx': float(x), 'cy': float(y)} for x, y in points]


def ids(result):
    return [item['slot_id'] for item in result]


class MaterialSlotIdentityTests(unittest.TestCase):
    def test_partial_pairs_are_not_renumbered_after_track_expiry(self):
        for keep in ([0, 2], [1, 2], [0, 1]):
            with self.subTest(keep=keep):
                tracker = MaterialSlotTracker(match_dist=40, lost_frames=2, ghost_frames=4)
                tracker.update(detections(CENTERS))
                for _ in range(10):
                    result = tracker.update(detections(CENTERS[keep]))
                    self.assertEqual(ids(result), [index + 1 for index in keep])
                self.assertEqual(ids(tracker.update(detections(CENTERS))), [1, 2, 3])

    def test_visible_slots_exclude_hidden_tracks_still_in_memory(self):
        tracker = MaterialSlotTracker(match_dist=40)
        tracker.update(detections(CENTERS))
        tracker.update(detections(CENTERS[1:]))
        self.assertEqual(tracker.get_visible_slots(), [2, 3])
        self.assertEqual(tracker.get_missing_slots(), [1])

    def test_ghost_ids_are_not_reused_for_an_unrelated_detection(self):
        tracker = MaterialSlotTracker(match_dist=40, lost_frames=1, ghost_frames=10)
        tracker.update(detections(CENTERS))
        tracker.update(detections(CENTERS[:1]))
        result = tracker.update(detections([[100, 150], [600, 150]]))
        self.assertEqual(ids(result), [1])
        self.assertEqual(result[0]['cx'], 100)


class RingSlotTrackerTests(unittest.TestCase):
    def initialize(self, tracker=None, frame=None):
        tracker = tracker or RingSlotTracker(match_dist=40)
        for _ in range(3):
            result = tracker.update(detections(CENTERS), frame=frame)
        self.assertEqual(ids(result), [1, 2, 3])
        return tracker

    def texture(self):
        noise = np.random.default_rng(2026).integers(0, 256, (300, 480), dtype=np.uint8)
        return cv2.GaussianBlur(noise, (5, 5), 0)

    def test_initial_two_rings_do_not_guess_absolute_ids(self):
        tracker = RingSlotTracker()
        for _ in range(10):
            self.assertEqual(tracker.update(detections(CENTERS[1:])), [])
        self.assertFalse(tracker.initialized)

    def test_three_consecutive_frames_are_required_to_initialize(self):
        tracker = RingSlotTracker()
        self.assertEqual(tracker.update(detections(CENTERS)), [])
        self.assertEqual(tracker.update(detections(CENTERS)), [])
        self.assertEqual(ids(tracker.update(detections(CENTERS))), [1, 2, 3])

    def test_incomplete_frame_breaks_initialization_streak(self):
        tracker = RingSlotTracker()
        tracker.update(detections(CENTERS))
        tracker.update(detections(CENTERS[1:]))
        self.assertEqual(tracker.update(detections(CENTERS)), [])
        self.assertEqual(tracker.update(detections(CENTERS)), [])
        self.assertEqual(ids(tracker.update(detections(CENTERS))), [1, 2, 3])

    def test_partial_pairs_keep_physical_ids_during_long_occlusion(self):
        for keep in ([0, 2], [1, 2], [0, 1]):
            with self.subTest(keep=keep):
                tracker = self.initialize()
                for _ in range(60):
                    self.assertEqual(ids(tracker.update(detections(CENTERS[keep]))),
                                     [index + 1 for index in keep])
                self.assertEqual(ids(tracker.update(detections(CENTERS))), [1, 2, 3])

    def test_detection_order_does_not_change_ids(self):
        tracker = self.initialize()
        self.assertEqual(ids(tracker.update(detections(CENTERS[[2, 0]]))), [3, 1])

    def test_hidden_anchors_are_not_returned_as_observed_coordinates(self):
        tracker = self.initialize()
        result = tracker.update(detections(CENTERS[2:]))
        self.assertEqual(ids(result), [3])
        self.assertEqual(tracker.get_missing_slots(), [1, 2])

    def test_invalid_three_ring_geometry_does_not_initialize(self):
        for points in ([[100, 150], [110, 150], [380, 150]],
                       [[100, 150], [240, 270], [380, 150]]):
            with self.subTest(points=points):
                tracker = RingSlotTracker()
                for _ in range(5):
                    self.assertEqual(tracker.update(detections(points)), [])
                self.assertFalse(tracker.initialized)

    def test_ambiguous_duplicate_detection_is_not_assigned_an_id(self):
        tracker = self.initialize()
        self.assertEqual(tracker.update(detections([CENTERS[0], CENTERS[0]])), [])

    def test_lost_reference_requires_three_rings_to_reinitialize(self):
        tracker = self.initialize(RingSlotTracker(match_dist=40, ghost_frames=4))
        for _ in range(4):
            self.assertEqual(tracker.update([]), [])
        self.assertFalse(tracker.initialized)
        self.assertEqual(tracker.update(detections(CENTERS[1:])), [])
        self.initialize(tracker)

    def test_full_false_geometry_does_not_relabel_existing_tracks(self):
        tracker = self.initialize()
        self.assertEqual(tracker.update(detections([[100, 150], [240, 270], [380, 150]])), [])
        self.assertEqual(tracker.update(detections(CENTERS[1:])), [])
        self.initialize(tracker)

    def test_camera_translation_larger_than_match_gate_uses_real_optical_flow(self):
        frame = self.texture()
        tracker = self.initialize(RingSlotTracker(match_dist=6), frame=frame)
        matrix = np.array([[1., 0., 12.], [0., 1., 3.]])
        moved_frame = cv2.warpAffine(frame, matrix, (frame.shape[1], frame.shape[0]))
        moved_points = CENTERS @ matrix[:, :2].T + matrix[:, 2]
        result = tracker.update(detections(moved_points[1:]), frame=moved_frame)
        self.assertEqual(ids(result), [2, 3])

    def test_camera_rotation_and_scale_preserve_nonadjacent_ring_ids(self):
        frame = self.texture()
        tracker = self.initialize(RingSlotTracker(match_dist=6), frame=frame)
        matrix = cv2.getRotationMatrix2D((240, 150), 3, 1.02)
        moved_frame = cv2.warpAffine(frame, matrix, (frame.shape[1], frame.shape[0]))
        moved_points = CENTERS @ matrix[:, :2].T + matrix[:, 2]
        result = tracker.update(detections(moved_points[[0, 2]]), frame=moved_frame)
        self.assertEqual(ids(result), [1, 3])

    def test_optical_flow_failure_keeps_each_visible_pair_with_position_continuity(self):
        first = np.zeros((300, 480), np.uint8)
        for keep in ([0, 1], [1, 2], [0, 2]):
            with self.subTest(keep=keep):
                tracker = self.initialize(frame=first)
                for step in range(1, 61):
                    changed = np.full_like(first, step)
                    moved = CENTERS + [2. * step, 0.]
                    result = tracker.update(detections(moved[keep]), frame=changed)
                    self.assertEqual(ids(result), [index + 1 for index in keep])
                self.assertEqual(ids(tracker.update(detections(moved), frame=changed)), [1, 2, 3])

    def test_one_missing_detection_frame_does_not_destroy_remembered_ids(self):
        first = np.zeros((300, 480), np.uint8)
        tracker = self.initialize(frame=first)
        self.assertEqual(tracker.update([], frame=np.full_like(first, 20)), [])
        self.assertEqual(ids(tracker.update(detections(CENTERS[:2]),
                                           frame=np.full_like(first, 40))), [1, 2])

    def test_unknown_motion_with_no_detections_expires_reference(self):
        first = np.zeros((300, 480), np.uint8)
        tracker = self.initialize(RingSlotTracker(lost_frames=3), frame=first)
        for value in (10, 20, 30):
            self.assertEqual(tracker.update([], frame=np.full_like(first, value)), [])
        self.assertEqual(tracker.update(detections(CENTERS[:2]),
                                        frame=np.full_like(first, 40)), [])
        self.assertIn('show all 3', tracker.status)

    def test_large_unobserved_jump_stays_uncertain_on_following_partial_frame(self):
        first = np.zeros((300, 480), np.uint8)
        changed = np.full_like(first, 30)
        tracker = self.initialize(frame=first)
        moved = CENTERS[:2] + [70., 0.]
        self.assertEqual(tracker.update(detections(moved), frame=changed), [])
        self.assertEqual(tracker.update(detections(moved), frame=changed), [])
        self.assertIn('uncertain', tracker.status)

    def test_bad_background_motion_does_not_override_two_continuous_ring_detections(self):
        tracker = self.initialize()
        bad_motion = np.array([[1., 0., 85.], [0., 1., 0.]])
        with patch.object(tracker, '_camera_motion', return_value=bad_motion):
            self.assertEqual(ids(tracker.update(detections(CENTERS[:2]))), [1, 2])

    def test_known_motion_can_hold_reference_when_no_rings_are_visible(self):
        frame = self.texture()
        tracker = self.initialize(frame=frame)
        for _ in range(40):
            self.assertEqual(tracker.update([], frame=frame), [])
        self.assertEqual(ids(tracker.update(detections(CENTERS[1:]), frame=frame)), [2, 3])

    def test_frame_resolution_change_invalidates_old_pixel_reference(self):
        frame = self.texture()
        tracker = self.initialize(frame=frame)
        self.assertEqual(tracker.update(detections(CENTERS[1:]), frame=frame[:200, :300]), [])
        self.assertFalse(tracker.initialized)

    def test_nonfinite_detections_do_not_enter_coordinate_outputs(self):
        tracker = self.initialize()
        self.assertEqual(tracker.update([{'cx': float('nan'), 'cy': 150}]), [])
        self.assertEqual(tracker.get_visible_slots(), [])


if __name__ == '__main__':
    unittest.main()
