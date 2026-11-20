"""手动任务的断连诊断与阶段画面回归测试，不打开相机、串口或窗口。"""

import contextlib
import io
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'test'))
import test_task_manager_manual as fixtures

manager = fixtures.manager


class ManualDiagnosticsTests(fixtures.TaskManagerManualTest):
    def setUp(self):
        super().setUp()
        n = self.node
        n.show_debug = False
        n._window_open = False
        n._window_name = 'manual-test'
        n._display_frame = None
        n._display_frame_number = -1
        n._display_state = None
        n._last_frame_time = time.monotonic()
        n._stage_preview = None

    def test_disconnected_navigation_preserves_confirmation_until_connected(self):
        n = self.node
        n._bridge_connected = False
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            n.trigger_manual_arrive()
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
            n.trigger_manual_arrive()
            for _ in range(3):
                n.state_machine_tick()
            self.assertIsNone(n.flow)
            self.assertTrue(n._manual_arrive_requested)
            self.assertIn('waiting serial bridge', n._publish_status.call_args.args[0])
            self.assertIn('arrive_confirmed=yes', n._publish_status.call_args.args[0])
            self.assertEqual([call.args[0].data for call in
                              n.pub_serial_cmd.publish.call_args_list], ['CONNECT'])
            n._bridge_status_callback(SimpleNamespace(data='connected'))
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_turntable')
            self.assertFalse(n._manual_arrive_requested)

    def test_disconnection_pauses_active_stage_but_keeps_preview(self):
        n = self.node
        n.state = 'b1_process'
        n.flow = Mock()
        n._bridge_connected = False
        n._frame_number += 1
        n.state_machine_tick()
        n.flow.step_frame.assert_not_called()
        self.assertEqual(n._consumed_frame, 0)
        self.assertIn('waiting serial bridge', n._publish_status.call_args.args[0])
        n._publish_image.assert_called_once()

    def test_final_manual_return_does_not_require_serial(self):
        n = self.node
        n.state = manager.STATE_GOTO_START
        n._bridge_connected = False
        with contextlib.redirect_stdout(io.StringIO()):
            n.trigger_manual_arrive()
            n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_ALL_DONE)

    def test_automatic_navigation_still_waits_for_serial(self):
        n = self.node
        n.send_nav_cmd = True
        n._bridge_connected = False
        n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_IDLE)
        self.assertIn('waiting serial bridge', n._publish_status.call_args.args[0])
        self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data, 'CONNECT')

    def test_original_navigation_route_encodes_0x21_while_manual_keys_control_arrival(self):
        from agv_vision.serial_bridge_node import SerialBridgeNode
        from agv_vision.serial_protocol import STM32Protocol

        # 使用真实串口桥和协议编码，将写串口替换为内存记录。
        bridge = SerialBridgeNode.__new__(SerialBridgeNode)
        bridge.stm32 = protocol = STM32Protocol()
        protocol._serial = Mock(is_open=True)
        protocol._connected = True
        bridge.get_logger = Mock(return_value=Mock())
        self.node.pub_serial_cmd.publish.side_effect = bridge.cmd_callback
        self.node.send_nav_cmd = True

        # 复用完整两批路线：等待、手动确认、区域作业完成、返回起点。
        super().test_manual_key_press_transitions()

        expected_zones = [zone for zone in (1, 2, 3, 4, 2, 3, 4, 0) for _ in range(10)]
        commands = [call.args[0].data for call in self.node.pub_serial_cmd.publish.call_args_list]
        self.assertEqual(commands, [f'MOVE_ABS {zone}' for zone in expected_zones])
        frames = [bytes(call.args[0]) for call in protocol._serial.write.call_args_list]
        self.assertEqual(len(frames), 80)
        for frame, zone in zip(frames, expected_zones):
            self.assertEqual(frame, bytes([0x39, 0x21, zone, 0, 0, 0, 0, 0, 0x21 ^ zone, 0xff]))

    def test_missing_camera_is_visible_and_cannot_finish_stage(self):
        n = self.node
        n.state = 'b1_turntable'
        n.flow = Mock()
        n._current_frame = None
        n.state_machine_tick()
        self.assertEqual(n.state, 'b1_turntable')
        n.flow.step_frame.assert_not_called()
        self.assertIn('waiting camera', n._publish_status.call_args.args[0])
        display = n._publish_image.call_args.args[0]
        self.assertEqual(display.shape, (610, 640, 3))
        self.assertGreater(np.count_nonzero(display), 0)

    def test_fresh_camera_between_frames_does_not_report_camera_failure(self):
        n = self.node
        n.state = 'b1_turntable'
        n.flow = Mock()
        n.state_machine_tick()
        n._publish_status.assert_not_called()
        n._last_frame_time -= 2.0
        n.state_machine_tick()
        self.assertIn('waiting camera', n._publish_status.call_args.args[0])

    def test_red_task_code_switches_from_green_to_red_on_crane_feedback(self):
        n = self.node
        self.assertTrue(n._apply_task_code('412+321+214+312'))
        with contextlib.redirect_stdout(io.StringIO()):
            n._start_stage('turntable')
            n.flow.phase = self.modules[0].PHASE_TUNE
            n.flow._send_rawdata(12, -50, 200, target_index=1)
            n.crane_done_callback(SimpleNamespace(data=True))
        self.assertEqual(n.flow.done_count, 1)
        self.assertEqual(n.flow._cur_target_color, 1)
        self.assertEqual(n.flow.phase, self.modules[0].PHASE_WAIT)
        self.assertIn('target=red(1) done=1/3', n._publish_status.call_args.args[0])

        # 等待下一颜色期间的重复完成帧，不能再把红色直接算作完成。
        with contextlib.redirect_stdout(io.StringIO()):
            n.crane_done_callback(SimpleNamespace(data=True))
        self.assertEqual((n.flow.done_count, n.flow._cur_target_color), (1, 1))
        self.assertIn('重复或过期反馈', n._publish_status.call_args.args[0])

    def test_crane_feedback_debounce_is_reported_without_skipping_next_color(self):
        n = self.node
        tt = self.modules[0]
        with contextlib.redirect_stdout(io.StringIO()):
            n._start_stage('turntable')
            n.flow.phase = tt.PHASE_TUNE
            n.flow._send_rawdata(12, -50, 200, target_index=1)
            n.flow._last_crane_rx_t = time.time()
            n.crane_done_callback(SimpleNamespace(data=True))
        self.assertEqual(n.flow.done_count, 0)
        self.assertEqual(n.flow._cur_target_color, 4)
        self.assertIn('重复反馈抑制窗口', n._publish_status.call_args.args[0])

    def test_window_enter_confirms_navigation(self):
        n = self.node
        n.state = manager.STATE_GOTO_MATERIAL
        n.show_debug = True
        with patch.object(manager.cv2, 'namedWindow'), \
              patch.object(manager.cv2, 'setMouseCallback'), \
              patch.object(manager.cv2, 'imshow') as show, \
              patch.object(manager.cv2, 'waitKey', return_value=13), \
              contextlib.redirect_stdout(io.StringIO()):
            n._refresh_preview()
        show.assert_called_once()
        self.assertTrue(n._manual_arrive_requested)

    def test_preview_button_confirms_arrival_and_ignores_busy_stage(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_GOTO_QR)
        n._refresh_preview()
        x1, y1, x2, y2 = n._preview_button_rect
        with contextlib.redirect_stdout(io.StringIO()):
            n._on_preview_mouse(manager.cv2.EVENT_LBUTTONDOWN, x1 + 10, y1 + 10, 0, None)
            self.assertTrue(n._manual_arrive_requested)
            n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
        n.state, n.flow = 'b1_turntable', Mock()
        n._manual_arrive_requested = False
        n._on_preview_mouse(manager.cv2.EVENT_LBUTTONDOWN, x1 + 10, y1 + 10, 0, None)
        self.assertFalse(n._manual_arrive_requested)

    def test_preview_button_ignores_click_outside_button(self):
        n = self.node
        n.state = manager.STATE_GOTO_QR
        n._refresh_preview()
        n._on_preview_mouse(manager.cv2.EVENT_LBUTTONDOWN, 1, 1, 0, None)
        self.assertFalse(n._manual_arrive_requested)

    def test_window_failure_keeps_publishing_and_does_not_stop_task(self):
        n = self.node
        n.state = manager.STATE_GOTO_MATERIAL
        n.show_debug = True
        with patch.object(manager.cv2, 'namedWindow', side_effect=manager.cv2.error('headless')):
            n._refresh_preview()
        self.assertFalse(n.show_debug)
        self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
        n._publish_image.assert_called_once()

    def test_all_four_real_scripts_render_their_detection_overlays(self):
        n = self.node
        n._first_round_colors = n._slot_colors = [4, 5, 2]
        for module in self.modules:
            if hasattr(module, 'YoloDetector'):
                module.YoloDetector.return_value.detect_all.return_value = []
        from agv_vision import yolo_detector
        yolo_detector.YoloDetector.return_value.detect_all.return_value = []
        for stage in ('turntable', 'process', 'repository', 'stack'):
            with self.subTest(stage=stage), contextlib.redirect_stdout(io.StringIO()):
                n._start_stage(stage)
                n._frame_number += 1
                n.state_machine_tick()
                self.assertNotEqual(n.state, 'tested_error')
                self.assertEqual(n.stage, stage)
                display = n._publish_image.call_args.args[0]
                self.assertEqual(display.shape[1], n.flow.args.res)
                self.assertGreater(np.count_nonzero(display[:-130]), 0)
                self.assertEqual(np.count_nonzero(n._current_frame), 0)

    def test_overlay_failure_does_not_lose_step_completion(self):
        n = self.node
        n.state, n.stage = 'b1_stack', 'stack'
        n.flow = SimpleNamespace(args=SimpleNamespace(res=640), phase='DONE')
        n._stage_preview = Mock()
        n._stage_preview.error_logged = False
        n._stage_preview.step_frame.return_value = True
        n._stage_preview.draw.side_effect = RuntimeError('bad overlay')
        n._frame_number += 1
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_GOTO_START)
        self.assertIsNone(n.flow)


class StagePreviewTests(unittest.TestCase):
    def test_ring_draw_reuses_results_without_advancing_detector_or_tracker(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        rings, slots = {'detected': False}, {1: (12., -50.)}
        detect = Mock(return_value=rings)
        track = Mock(return_value=slots)
        flow = SimpleNamespace(detector=SimpleNamespace(process_frame=detect),
                               _detect_slots=track, draw=Mock(return_value=frame.copy()))

        def step(image):
            result = flow.detector.process_frame(image)
            flow._detect_slots(result)
            return False

        flow.step_frame = step
        preview = manager.StagePreview('process', flow)
        self.assertFalse(preview.step_frame(frame))
        preview.draw(frame)
        preview.draw(frame)
        detect.assert_called_once_with(frame)
        track.assert_called_once_with(rings)
        self.assertIs(flow.draw.call_args.args[1], rings)
        self.assertIs(flow.draw.call_args.args[2], slots)

    def test_turntable_draw_reuses_yolo_from_same_step(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        detect = Mock(return_value=[])
        flow = SimpleNamespace(detector=SimpleNamespace(detect_all=detect))

        def step(image):
            flow.detector.detect_all(image)
            return False

        def draw(image):
            flow.detector.detect_all(image)
            return image.copy()

        flow.step_frame, flow.draw = step, draw
        preview = manager.StagePreview('turntable', flow)
        preview.step_frame(frame)
        preview.draw(frame)
        self.assertEqual(detect.call_count, 1)
        preview.step_frame(frame.copy())
        preview.draw(frame)
        self.assertEqual(detect.call_count, 2)


if __name__ == '__main__':
    unittest.main()
