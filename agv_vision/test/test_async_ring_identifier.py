"""后台识别不能阻塞定位，也不能用旧图像的坐标或身份覆盖当前检测。"""

from pathlib import Path
import os
import struct
import sys
from threading import Event
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.async_ring_identifier import AsyncRingIdentifier
from agv_vision.numbered_ring_tracker import NumberedRingTracker
import test_ring_process_tracking as fixtures


class AsyncEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.tracker = NumberedRingTracker(memory_seconds=1.5)
        self.current = [dict(cx=100., cy=150.)]
        self.tracker.update(self.current)

    def record(self, sample, label=1):
        return dict(self.current[0], ring_id=label, id_confidence=0.99, _identity_sample=sample)

    def test_replayed_result_does_not_count_as_three_independent_readings(self):
        record = self.record(1)
        for _ in range(10):
            self.tracker.apply_identifications([record])
        self.assertEqual(self.tracker.observed_results(self.current), [])
        self.tracker.apply_identifications([self.record(2)])
        self.tracker.apply_identifications([self.record(3)])
        self.assertEqual(self.tracker.observed_results(self.current)[0]['slot_id'], 1)

    def test_background_old_xy_never_replaces_latest_hough_xy(self):
        record = self.record(1)
        self.current = [dict(cx=120., cy=155.)]
        self.tracker.update(self.current)
        for sample in (1, 2, 3):
            self.tracker.apply_identifications([dict(record, _identity_sample=sample)])
        observed = self.tracker.observed_results(self.current)
        self.assertEqual((observed[0]['cx'], observed[0]['cy']), (120., 155.))

    def test_reset_cannot_reuse_pending_old_track_identity(self):
        record = self.record(1)
        self.tracker.reset()
        self.current = [dict(cx=100., cy=150.)]
        self.tracker.update(self.current)
        for sample in (1, 2, 3):
            self.tracker.apply_identifications([dict(record, _identity_sample=sample)])
        self.assertEqual(self.tracker.observed_results(self.current), [])

    def test_disappearance_breaks_pending_result_association(self):
        record = self.record(1)
        self.tracker.update([])
        self.current = [dict(cx=100., cy=150.)]
        self.tracker.update(self.current)
        for sample in (1, 2, 3):
            self.tracker.apply_identifications([dict(record, _identity_sample=sample)])
        self.assertEqual(self.tracker.observed_results(self.current), [])

    def test_fast_frames_do_not_expire_identity_before_next_background_result(self):
        with patch('agv_vision.numbered_ring_tracker.time.monotonic', return_value=10.):
            for sample in (1, 2, 3):
                self.tracker.apply_identifications([self.record(sample)])
            for _ in range(100):
                self.current = [dict(cx=100., cy=150.)]
                self.assertEqual(self.tracker.update(self.current)[0]['slot_id'], 1)
        with patch('agv_vision.numbered_ring_tracker.time.monotonic', return_value=12.):
            self.assertEqual(self.tracker.update([dict(cx=100., cy=150.)]), [])


class AsyncDeadlineConfigurationTests(unittest.TestCase):
    def result_after_two_seconds(self, worker):
        result = [dict(cx=100., cy=100., ring_id=3, id_confidence=.99)]
        worker._results.put(((), 10., result, None))
        with patch('agv_vision.async_ring_identifier.time.monotonic', return_value=12.):
            return worker.poll()

    def test_computer_default_still_discards_two_second_old_results(self):
        with patch.dict(os.environ, {}, clear=True):
            worker = AsyncRingIdentifier(Mock())
        self.assertEqual(worker.max_age, .8)
        self.assertEqual(self.result_after_two_seconds(worker), [])

    def test_platform_deadline_accepts_slow_result_without_changing_its_identity(self):
        with patch.dict(os.environ, {'AGV_RING_RESULT_MAX_AGE_SEC': '3.5'}):
            worker = AsyncRingIdentifier(Mock())
        self.assertEqual(self.result_after_two_seconds(worker)[0]['ring_id'], 3)

    def test_explicit_deadline_overrides_platform_setting(self):
        with patch.dict(os.environ, {'AGV_RING_RESULT_MAX_AGE_SEC': '3.5'}):
            worker = AsyncRingIdentifier(Mock(), max_age=.8)
        self.assertEqual(self.result_after_two_seconds(worker), [])


class AsyncWorkerTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((80, 80, 3), np.uint8)
        self.workers = []
        self.release = Event()

    def tearDown(self):
        self.release.set()
        for worker in self.workers:
            worker.close(wait=True)

    def worker(self, reader, **kwargs):
        worker = AsyncRingIdentifier(reader, interval=0., **kwargs)
        self.workers.append(worker)
        return worker

    def wait_result(self, worker, context=()):
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            if not worker._results.empty():
                return worker.poll(context)
            time.sleep(0.005)
        self.fail('后台任务未完成')

    def test_latest_pending_frame_replaces_intermediate_frames(self):
        entered = Event()
        processed = []
        def annotate(frame, detections, result):
            processed.append(detections[0]['cx'])
            if len(processed) == 1:
                entered.set()
                self.release.wait(timeout=2.)
            detections[0].update(ring_id=1, id_confidence=0.99)
        worker = self.worker(Mock(annotate=annotate), max_age=10.)
        worker.submit(self.frame, [dict(cx=10, cy=20)], {})
        self.assertTrue(entered.wait(timeout=1.))
        for x in (20, 30):
            worker.submit(self.frame, [dict(cx=x, cy=20)], {})
        self.assertEqual(worker._jobs.qsize(), 1)
        self.release.set()
        deadline = time.monotonic() + 2.
        while len(processed) < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertEqual(processed, [10, 30])

    def test_results_for_old_placement_context_are_discarded(self):
        worker = self.worker(Mock(), max_age=10.)
        worker.submit(self.frame, [dict(cx=10, cy=20)], {}, ((4, 1),))
        self.assertEqual(self.wait_result(worker, ((4, 1), (2, 3))), [])

    def test_expired_result_is_not_applied(self):
        worker = self.worker(Mock(), max_age=0.)
        worker.submit(self.frame, [dict(cx=10, cy=20)], {})
        self.assertEqual(self.wait_result(worker), [])

    def test_worker_failure_is_reported_without_silent_fallback(self):
        worker = self.worker(Mock(annotate=Mock(side_effect=RuntimeError('missing model'))))
        worker.submit(self.frame, [dict(cx=10, cy=20)], {})
        with self.assertRaisesRegex(RuntimeError, 'missing model'):
            self.wait_result(worker)

    def test_slow_ocr_does_not_block_real_process_coordinate_loop(self):
        entered, finished = Event(), Event()
        def annotate(frame, detections, result):
            entered.set()
            self.release.wait(timeout=2.)
            finished.set()
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        flow = case.flow
        flow.slot_tracker = NumberedRingTracker(memory_seconds=1.5)
        flow.identity_worker = self.worker(Mock(annotate=annotate), max_age=10.)
        result = dict(detected=True, centers_2=[(100, 150), (240, 150)], min_radius=20)
        self.assertEqual(flow._detect_slots(result, case.frame), {})
        self.assertTrue(entered.wait(timeout=1.))
        for _ in range(30):
            flow._detect_slots(result, case.frame)
        self.assertFalse(finished.is_set(), '实时线程等待了慢OCR')
        flow.close()
        self.assertFalse(flow.identity_worker.submit(case.frame, [dict(cx=100, cy=150)], {}))

    def test_delayed_identity_uses_current_hough_coordinates_in_serial_frame(self):
        case = fixtures.RingProcessTrackingTests()
        case.setUp()
        flow = case.flow
        flow.slot_tracker = NumberedRingTracker(confirm_frames=1, memory_seconds=1.5)
        flow.identity_worker = Mock()
        flow.identity_worker.poll.return_value = []
        flow._detect_slots(dict(detected=True, center_x=100, center_y=150, min_radius=20), case.frame)
        old = dict(flow.identity_worker.submit.call_args.args[1][0], ring_id=2,
                   id_confidence=0.99, _identity_sample=1)
        flow.identity_worker.poll.return_value = [old]
        slots = flow._detect_slots(dict(detected=True, center_x=120, center_y=150, min_radius=20), case.frame)
        self.assertEqual(slots, {2: (-120., 0.)})
        flow.target_ring = 2
        flow.step_place({}, slots)
        wire = bytes(flow.stm32._serial.write.call_args.args[0])
        self.assertEqual(struct.unpack('<hhHf', wire[2:-2]), (-136, 50, 2, 0.))


if __name__ == '__main__':
    unittest.main()
