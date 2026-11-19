"""模型异步预热、到位确认保留、两批复用及失败处理。"""

from concurrent.futures import Future
import contextlib
import io
import threading
import unittest
from unittest.mock import Mock, patch

import test_task_manager_manual as manual_tests

manager = manual_tests.manager


class TurntableModelPreloadTest(unittest.TestCase):
    def setUp(self):
        harness = manual_tests.TaskManagerManualTest()
        harness.modules = manager.load_tested_modules()
        harness.setUp()
        self.addCleanup(harness.tearDown)
        self.node = harness.node
        self.node._turntable_model_future = Future()
        self.detector = Mock(model_path='/unused.onnx', backend='tensorrt', input_size=320)

    def test_arrival_is_retained_while_warmup_is_pending(self):
        node = self.node
        node.state = manager.STATE_GOTO_MATERIAL
        with contextlib.redirect_stdout(io.StringIO()):
            node.trigger_manual_arrive(source='test')
            node._advance_state_machine()
            self.assertIsNone(node.flow)
            self.assertEqual(node._pending_stage, 'turntable')
            # More ticks return while the worker is unfinished, without another arrival.
            for _ in range(5):
                node._advance_state_machine()
            node._publish_status.assert_called_with(
                'goto_material: arrival confirmed, waiting YOLO warmup')
            node._turntable_model_future.set_result((self.detector, 20.0))
            node._advance_state_machine()
        self.assertEqual(node.state, 'b1_turntable')
        self.assertIs(node.flow.detector, self.detector)
        self.assertIsNone(node._pending_stage)
        self.assertFalse(node._manual_arrive_requested)
        node.modules[0].YoloDetector.assert_not_called()

    def test_both_batches_reuse_warmed_detector_and_keep_stage_configuration(self):
        node = self.node
        node._turntable_model_future.set_result((self.detector, 20.0))
        with contextlib.redirect_stdout(io.StringIO()):
            node._start_stage('turntable')
            first_flow = node.flow
            node._finish_stage()
            node.current_batch = 2
            node._start_stage('turntable')
        self.assertIsNot(node.flow, first_flow)
        self.assertIs(first_flow.detector, self.detector)
        self.assertIs(node.flow.detector, self.detector)
        self.assertEqual(node.flow.order, node.batch2_colors)
        self.assertEqual(node.flow.color_to_ring, {2: 1, 5: 2, 4: 3})
        self.assertEqual(self.detector.conf, node.flow.args.conf)
        self.assertEqual(self.detector.iou, node.flow.args.iou)
        self.assertEqual(self.detector.min_area, node.flow.args.min_area)
        self.detector.set_roi.assert_called_with(node.flow.detect_roi)
        self.detector.set_center.assert_called_with(node.flow.converter.cx, node.flow.converter.cy)
        node.modules[0].YoloDetector.assert_not_called()

    def test_warmup_failure_stops_stage_without_creating_flow(self):
        node = self.node
        node.state = manager.STATE_GOTO_MATERIAL
        node._manual_arrive_requested = True
        node._turntable_model_future.set_exception(RuntimeError('CUDA warmup failed'))
        node.state_machine_tick()
        self.assertEqual(node.state, 'tested_error')
        self.assertIsNone(node.flow)
        self.assertIn('YOLO 预加载/预热失败', node._publish_status.call_args.args[0])
        node.modules[0].YoloDetector.assert_not_called()

    def test_future_becomes_ready_only_after_warmup_and_late_shutdown_releases_model(self):
        entered, release = threading.Event(), threading.Event()
        future = Future()

        def warmup(frame):
            self.assertEqual(frame.shape, (320, 320, 3))
            entered.set()
            self.assertTrue(release.wait(timeout=5.0))

        self.detector.detect_all.side_effect = warmup
        with patch('agv_vision.yolo_detector.YoloDetector', return_value=self.detector):
            worker = threading.Thread(target=self.node._preload_turntable_model,
                                      args=(future, '/unused.onnx'), daemon=True)
            worker.start()
            try:
                self.assertTrue(entered.wait(timeout=5.0))
                self.assertFalse(future.done())
                future.add_done_callback(self.node._release_preloaded_model)
                self.detector.net.close.assert_not_called()
            finally:
                release.set()
                worker.join(timeout=5.0)
        self.assertFalse(worker.is_alive())
        self.assertIs(future.result()[0], self.detector)
        self.detector.net.close.assert_called_once()

    def test_worker_publishes_failure_and_releases_failed_model(self):
        future = Future()
        self.detector.detect_all.side_effect = RuntimeError('warmup error')
        with patch('agv_vision.yolo_detector.YoloDetector', return_value=self.detector):
            self.node._preload_turntable_model(future, '/unused.onnx')
        with self.assertRaisesRegex(RuntimeError, 'warmup error'):
            future.result(timeout=0.1)
        self.detector.net.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
