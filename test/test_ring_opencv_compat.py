"""无摄像头/串口的 OpenCV 圆环兼容回归测试。

运行: python3 -m unittest discover -s test -p test_ring_opencv_compat.py
"""

import math
from pathlib import Path
import sys
import unittest
from unittest import mock
import warnings

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision.ring_detector import RingDetector


def ring_frame(count=3, scale=1, slope=0.0, noise=0):
    frame = np.full((480 // scale, 640 // scale, 3), 200, np.uint8)
    centers = []
    for i in range(count):
        cx = int((320 + (i - (count - 1) / 2) * 120) / scale)
        cy = int(240 / scale + (cx - 320 / scale) * slope)
        centers.append((cx, cy))
        for radius, color in ((55, 0), (42, 200), (30, 0), (10, 200)):
            cv2.circle(frame, (cx, cy), radius // scale, (color,) * 3, -1)
    if noise:
        rng = np.random.RandomState(42)
        frame = np.clip(frame.astype(float) + rng.normal(0, noise, frame.shape),
                        0, 255).astype(np.uint8)
    return frame, centers


class RingOpenCVCompatTest(unittest.TestCase):
    def detector(self, **overrides):
        config = {'hough_method': 'gradient', 'color_detect': False,
                  'stability_frames': 3}
        config.update(overrides)
        return RingDetector(config)

    def assert_centers(self, result, expected):
        self.assertTrue(result['detected'])
        actual = (result.get('centers_3') or result.get('centers_2') or
                  [(result['center_x'], result['center_y'])])
        self.assertEqual(len(actual), len(expected))
        for found, target in zip(actual, expected):
            self.assertLess(math.hypot(found[0] - target[0], found[1] - target[1]), 4)

    def test_classic_detects_one_two_and_three_concentric_targets(self):
        for count in (1, 2, 3):
            with self.subTest(count=count):
                frame, centers = ring_frame(count=count)
                result = self.detector().process_frame(frame)
                self.assert_centers(result, centers)
                for cx, cy in centers:
                    radii = [r for x, y, r in result['circles']
                             if math.hypot(x - cx, y - cy) < 4]
                    self.assertGreaterEqual(len(radii), 3)
                    self.assertAlmostEqual(min(radii), 30, delta=3)
                    self.assertAlmostEqual(max(radii), 55, delta=3)

    def test_noisy_tilted_targets_keep_yaw_and_centers(self):
        for slope in (-0.1, 0.08):
            with self.subTest(slope=slope):
                frame, centers = ring_frame(slope=slope, noise=20)
                result = self.detector().process_frame(frame)
                self.assert_centers(result, centers)
                self.assertAlmostEqual(result['yaw_angle'],
                                       math.degrees(math.atan(slope)), delta=1.5)

    def test_320_pixel_frames(self):
        frame, centers = ring_frame(scale=2)
        result = self.detector(center_x=160, center_y=120, min_radius=6,
                               max_radius=90, min_dist=16).process_frame(frame)
        self.assert_centers(result, centers)

    def test_solid_discs_and_single_annuli_do_not_bypass_group_filter(self):
        for hollow in (False, True):
            with self.subTest(hollow=hollow):
                frame = np.full((480, 640, 3), 200, np.uint8)
                for cx in (200, 320, 440):
                    cv2.circle(frame, (cx, 240), 55, (0, 0, 0), -1)
                    if hollow:
                        cv2.circle(frame, (cx, 240), 35, (200, 200, 200), -1)
                self.assertFalse(self.detector().process_frame(frame)['detected'])

    def test_rectangles_are_not_rings(self):
        frame = np.full((480, 640, 3), 200, np.uint8)
        for inset in (0, 12, 24):
            cv2.rectangle(frame, (240 + inset, 160 + inset),
                          (400 - inset, 320 - inset), (0, 0, 0), 4)
        self.assertFalse(self.detector().process_frame(frame)['detected'])

    def test_radius_bounds_still_control_concentric_filter(self):
        frame, _ = ring_frame()
        self.assertFalse(self.detector(min_radius=35, max_radius=60)
                         .process_frame(frame)['detected'])

    def test_stability_resets_when_targets_disappear(self):
        frame, _ = ring_frame()
        detector = self.detector()
        for _ in range(3):
            result = detector.process_frame(frame)
        self.assertTrue(result['stable'])
        result = detector.process_frame(np.full_like(frame, 200))
        self.assertFalse(result['detected'])
        self.assertFalse(result['stable'])
        self.assertEqual(detector.get_locked_position(), (None, None))

    def test_auto_works_when_alt_constant_is_missing(self):
        frame, centers = ring_frame()
        with mock.patch.dict(cv2.__dict__):
            cv2.__dict__.pop('HOUGH_GRADIENT_ALT', None)
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter('always')
                detector = RingDetector({'color_detect': False})
            self.assertEqual(detector.hough_method, 'gradient')
            self.assertTrue(caught)
            self.assert_centers(detector.process_frame(frame), centers)

    @unittest.skipUnless(hasattr(cv2, 'HOUGH_GRADIENT_ALT'), 'ALT unavailable')
    def test_new_opencv_keeps_original_alt_path(self):
        frame, centers = ring_frame()
        detector = RingDetector({'color_detect': False})
        self.assertEqual(detector.hough_method, 'alt')
        self.assertEqual(detector.hough_param2, 0.85)
        self.assert_centers(detector.process_frame(frame), centers)


if __name__ == '__main__':
    unittest.main()
