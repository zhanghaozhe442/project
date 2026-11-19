"""离线验证接入层的任务路线、二维码映射和完成条件，不打开相机/串口。"""

import contextlib
import io
from itertools import permutations
from pathlib import Path
import sys
import subprocess
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision import task_manager_node_tested as manager


class TestedTaskManagerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.modules = manager.load_tested_modules()

    def setUp(self):
        self.patches = []
        for module in self.modules[:3]:
            p = patch.object(module, 'open_camera', side_effect=AssertionError('集成任务不能打开独立相机'))
            p.start()
            self.patches.append(p)
            if hasattr(module, 'YoloDetector'):
                p = patch.object(module, 'YoloDetector')
                p.start()
                self.patches.append(p)
        from agv_vision import yolo_detector
        p = patch.object(yolo_detector, 'YoloDetector')
        p.start()
        self.patches.append(p)
        self.node = n = manager.TaskManagerNode.__new__(manager.TaskManagerNode)
        n.modules = self.modules
        n._bridge_connected = True
        n._disconnected_at = None
        n._last_connect_request = 0.0
        n.protocol = manager.BridgeProtocol(n)
        n.pub_serial_cmd = Mock()
        n.flow_log = Mock()
        n.get_logger = Mock(return_value=Mock())
        params = {'tested_action_timeout_sec': 0.0, 'tested_model_path': '/unused.onnx',
                  'tested_stack_roi': [0, 0, 640, 480]}
        n.get_parameter = lambda name: SimpleNamespace(value=params[name])
        n._publish_status = Mock()
        n._publish_image = Mock()
        n._send_navigate = Mock()
        n._check_nav_arrived = Mock(return_value=True)
        n._current_frame = np.zeros((480, 640, 3), dtype=np.uint8)
        n._frame_number = n._consumed_frame = 0
        n.current_batch = 1
        n.batch1_colors, n.batch1_positions = [4, 5, 2], [3, 2, 1]
        n.batch2_colors, n.batch2_positions = [2, 5, 4], [3, 1, 2]
        n._first_round_colors, n._slot_colors = [], []
        n.flow = n.stage = None
        n.state = manager.STATE_GOTO_MATERIAL

    def tearDown(self):
        for p in reversed(self.patches):
            p.stop()

    def frame(self):
        self.node._frame_number += 1
        with contextlib.redirect_stdout(io.StringIO()):
            self.node.state_machine_tick()

    def feedback(self):
        if self.node.stage == 'turntable':
            self.node.flow._last_crane_rx_t = 0.0  # 测试不等待真实去抖时窗。
        with contextlib.redirect_stdout(io.StringIO()):
            self.node.crane_done_callback(SimpleNamespace(data=True))

    def commands(self):
        return [c.args[0].data for c in self.node.pub_serial_cmd.publish.call_args_list]

    def start(self, stage):
        with contextlib.redirect_stdout(io.StringIO()):
            self.node._start_stage(stage)
        return self.node.flow

    def run_turntable(self):
        n = self.node
        n.state_machine_tick()  # 到原料区后创建步骤对象。
        flow = n.flow
        colors, positions = n._get_batch_data()
        self.assertEqual(flow.order, colors)
        self.assertEqual(flow.color_to_ring, {color: slot for slot, color in enumerate(colors, 1)})
        flow.tt = Mock(update=Mock(return_value=True))
        flow.detector.detect_all.return_value = [
            {'color_id': colors[0], 'cx': 80, 'cy': 100, 'box': (1, 1, 30, 30)}]
        flow.detector.box_width_to_mm.return_value = (12., -50., 200.)
        flow.dz_frames_required = 1
        self.frame()  # WAIT -> TUNE
        for slot, color in enumerate(colors, 1):
            flow.detector.detect_all.return_value = [
                {'color_id': color, 'cx': 80, 'cy': 100, 'box': (1, 1, 30, 30)}]
            if flow.phase == self.modules[0].PHASE_WAIT:
                self.frame()  # WAIT -> TUNE
            self.frame()  # TUNE -> SETTLE
            self.frame()  # SETTLE -> CRANE (0x42停用)
            self.assertFalse(any(
                c.startswith('SELECT_RING') for c in self.commands()))
            raw = next(c for c in reversed(self.commands()) if c.startswith('RAWDATA '))
            self.assertEqual(int(raw.split()[3]), slot)
            self.frame()  # CRANE_WAIT 继续发 RAWDATA
            self.assertTrue(self.commands()[-1].startswith('RAWDATA '))
            self.feedback()
        self.frame()
        self.assertIsNone(n.flow)
        self.assertEqual(n._slot_colors, list(colors))
        self.assertEqual(n._send_navigate.call_args.args, (3,))

    def run_process(self):
        n = self.node
        n.state_machine_tick()
        flow = n.flow
        colors, positions = n._get_batch_data()
        self.assertEqual(flow.place_order, tuple(positions))
        self.assertEqual(flow.grab_order, tuple(positions))
        ring_colors = dict(zip(positions, colors))
        expected_grab_colors = list(colors)
        self.assertEqual(flow.grab_colors, expected_grab_colors)
        flow.detector.process_frame = Mock(return_value={})
        flow._detect_slots = Mock(return_value={r: (12., -50.) for r in positions})
        for source_slot, ring in enumerate(positions, 1):
            self.assertEqual(flow.target_ring, ring)
            self.frame()
            command = self.commands()[-1].split()
            self.assertEqual(command[0], 'CIRCLE_CENTRE')
            self.assertEqual(int(command[3]), source_slot)
            self.feedback()
            self.frame()
        for ring in positions:
            color = ring_colors[ring]
            target_index = colors.index(color) + 1
            self.assertEqual(flow.target_ring, ring)
            self.frame()
            self.assertEqual(self.commands()[-1],
                             f'RAWDATA 12 -50 {target_index} 0.0')
            self.feedback()
            self.frame()
        self.assertIsNone(n.flow)
        self.assertEqual(n._slot_colors, colors)
        self.assertEqual(n._send_navigate.call_args.args, (4,))

    def test_full_two_batch_route_and_color_mapping(self):
        self.node.state = manager.STATE_GOTO_QR
        self.assertTrue(self.node._apply_task_code('452+321+254+312'))
        self.node.state = manager.STATE_GOTO_MATERIAL
        self.node._send_navigate.reset_mock()
        self.run_turntable()
        self.run_process()
        n = self.node
        n.state_machine_tick()
        flow = n.flow
        self.assertEqual(flow.ring_seq, [3, 2, 1])
        self.assertEqual(flow.placement_colors, [4, 5, 2])
        flow.detector.process_frame = Mock(return_value={})
        flow._detect_slots = Mock(return_value={r: (13., -50.) for r in (1, 2, 3)})
        flow._in_deadzone_px = Mock(return_value=True)
        for _ in range(3):
            self.frame()
            self.feedback()
            self.frame()
        self.assertEqual(n._first_round_colors, [4, 5, 2])
        self.assertEqual(n.color_to_ring, {4: 3, 5: 2, 2: 1})
        self.assertEqual(n.current_batch, 2)
        self.run_turntable()
        self.run_process()
        n.state_machine_tick()
        flow = n.flow
        self.assertEqual(flow.args.first_round_colors, [4, 5, 2])
        self.assertEqual(flow.args.order_colors, [2, 5, 4])
        self.assertEqual(flow.args.slot_colors, [2, 5, 4])
        with patch.object(self.modules[3], 'detect_candidates') as detect:
            flow.ring_detector.process_frame = Mock(return_value={})
            for color in flow.args.order_colors:
                slot = flow.args.slot_colors.index(color) + 1
                detect.return_value = ([], [({'color_id': color, 'cx': 50., 'cy': 60.},
                                             (10., -20., 200.))])
                self.frame()
                self.assertEqual(self.commands()[-1], f'RAWDATA 10 -20 {slot} 0.0')
                self.feedback()
                self.frame()
        self.assertEqual(n._send_navigate.call_args_list,
                         [unittest.mock.call(z) for z in (3, 4, 2, 3, 4, 0)])
        n.state_machine_tick()
        self.assertEqual(n.state, manager.STATE_ALL_DONE)

    def test_stack_uses_saved_first_layer_ring_order_instead_of_second_task_order(self):
        n = self.node
        n.current_batch = 2
        n._first_round_colors = [4, 5, 2]
        n.color_to_ring = {4: 2, 5: 3, 2: 1}
        n._slot_colors = [5, 2, 4]
        flow = self.start('stack')
        self.assertEqual(flow.args.first_round_positions, [2, 3, 1])
        self.assertEqual(flow.args.order_colors, [2, 4, 5])
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (1, 2, 2))
        flow.step([(dict(color_id=2, cx=50., cy=60.), (10., -20., 200.))])
        self.assertEqual(self.commands()[-1], 'RAWDATA 10 -20 2 0.0')
        n.protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (2, 4, 3))

    def test_timer_does_not_reuse_old_camera_frame(self):
        flow = self.start('turntable')
        flow.step_wait = Mock()
        self.node.state_machine_tick()
        self.node.state_machine_tick()
        flow.step_wait.assert_not_called()
        self.frame()
        self.node.state_machine_tick()
        flow.step_wait.assert_called_once()

    def test_navigation_requires_arrival_before_creating_flow(self):
        self.node._check_nav_arrived.return_value = False
        self.frame()
        self.assertIsNone(self.node.flow)

    def test_disconnected_bridge_does_not_send_coordinates(self):
        flow = self.start('process')
        self.node._bridge_connected = False
        flow.step_place = Mock()
        self.frame()
        flow.step_place.assert_not_called()
        self.assertEqual(self.commands(), ['CONNECT'])
        self.assertFalse(self.node.protocol.rawdata_send(1, 2, 3))

    def test_timeout_done_is_not_success(self):
        flow = self.start('process')
        flow.phase = self.modules[1].PHASE_DONE
        self.frame()
        self.assertEqual(self.node.state, 'tested_error')
        self.node._send_navigate.assert_not_called()

    def test_repository_follows_qr_order_and_destination_positions(self):
        self.node.batch1_positions = [2, 3, 1]
        self.node._slot_colors = [4, 5, 2]
        flow = self.start('repository')
        self.assertEqual(flow.ring_seq, [2, 3, 1])
        self.assertEqual(flow.placement_colors, [4, 5, 2])

    def test_repository_follows_actual_car_slot_order(self):
        self.node._slot_colors = [2, 5, 4]
        flow = self.start('repository')
        self.assertEqual(flow.ring_seq, [1, 2, 3])
        self.assertEqual(flow.placement_colors, [2, 5, 4])

    def test_all_color_and_ring_permutations_follow_task_order_through_repository(self):
        n = self.node
        for colors in permutations((1, 4, 6)):
            for positions in permutations((1, 2, 3)):
                with self.subTest(colors=colors, positions=positions):
                    n.current_batch = 1
                    n.batch1_colors, n.batch1_positions = list(colors), list(positions)
                    n.flow = n.stage = None
                    n.state = manager.STATE_GOTO_MATERIAL
                    n.pub_serial_cmd.reset_mock()
                    self.run_turntable()
                    self.run_process()
                    n.state_machine_tick()
                    flow = n.flow
                    flow.detector.process_frame = Mock(return_value={})
                    flow._detect_slots = Mock(return_value={r: (13., -50.) for r in positions})
                    flow._in_deadzone_px = Mock(return_value=True)
                    for color, ring in zip(colors, positions):
                        self.assertEqual(flow.target_ring, ring)
                        self.assertEqual(flow.placement_colors[flow.ring_idx], color)
                        self.frame()
                        self.feedback()
                        self.frame()
                    self.assertIsNone(n.flow)
                    self.assertEqual(n._first_round_colors, list(colors))
                    self.assertEqual(n.color_to_ring, dict(zip(colors, positions)))

    def test_no_stage_ignores_completion(self):
        self.feedback()
        self.assertFalse(self.node.protocol.is_crane_done)

    def test_disconnect_pauses_action_timeout(self):
        flow = self.start('process')
        flow._send_t0 = 100.0
        with patch.object(manager.time, 'monotonic', side_effect=[200., 210.]):
            self.node._bridge_status_callback(SimpleNamespace(data='disconnected'))
            self.node._bridge_status_callback(SimpleNamespace(data='connected'))
        self.assertEqual(flow._send_t0, 110.0)

    def test_invalid_task_does_not_start_navigation(self):
        self.node.state = manager.STATE_GOTO_QR
        self.assertFalse(self.node._apply_task_code('452+331+254+312'))
        self.node._send_navigate.assert_not_called()
        self.assertTrue(self.node._publish_status.call_args.args[0].startswith('task_rejected'))

    def test_goto_qr_navigates_to_next_position_without_scan(self):
        n = self.node
        n.state = manager.STATE_GOTO_QR
        n._goto_qr_nav_sent = False
        n._send_navigate.reset_mock()
        n._check_nav_arrived = Mock(return_value=False)
        self.frame()
        n._send_navigate.assert_called_once_with(1)
        n._check_nav_arrived.return_value = True
        self.frame()
        n._send_navigate.assert_called_with(2)
        self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
        self.assertEqual(n.batch1_colors, [4, 5, 2])

    def test_grab_sender_uses_color_turntable_index_and_ignores_optional_local_depth(self):
        flow = self.start('process')
        self.assertTrue(flow._send_rawdata_grab(4, 12, -50))
        self.assertTrue(flow._send_rawdata_grab(2, 12, -50, 200))
        self.assertEqual(self.commands(),
                         ['RAWDATA 12 -50 1 0.0', 'RAWDATA 12 -50 3 0.0'])

    def test_turntable_uses_fixed_yolo_roi(self):
        flow = self.start('turntable')
        self.assertEqual(flow.detect_roi, [0, 96, 640, 384])
        self.assertEqual(flow.tt.roi, [0, 96, 640, 384])

    def test_turntable_sends_task_target_color_not_other_blocks(self):
        n = self.node
        flow = self.start('turntable')
        flow.tt = Mock(update=Mock(return_value=True))
        flow.detector.box_width_to_mm.return_value = (0., 0., 200.)
        flow.dz_frames_required = 10
        target = {'color_id': n.batch1_colors[0], 'cx': 80, 'cy': 40,
                  'box': (1, 1, 30, 30)}
        other = {'color_id': n.batch1_colors[2], 'cx': 90, 'cy': 190,
                 'box': (1, 1, 30, 30)}
        flow.detector.detect_all.return_value = [target, other]
        self.frame()  # WAIT -> TUNE
        self.frame()  # TUNE 发送 RAWDATA
        raw = [c for c in self.commands() if c.startswith('RAWDATA ')][-1]
        self.assertEqual(raw, 'RAWDATA 0 0 1 0.0')

    def test_turntable_waits_without_moving_when_no_block_visible(self):
        flow = self.start('turntable')
        self.assertEqual(flow.tt.stable_frames_required, 3)
        self.assertEqual(flow.tt.settle_delay, 0.0)
        flow.tt = Mock(update=Mock(return_value=True))
        flow.detector.detect_all.return_value = []
        for _ in range(10):
            self.frame()
        self.assertFalse(any(
            c.startswith('MOVE_REL') for c in self.commands()))
        self.assertEqual(flow.phase, self.modules[0].PHASE_WAIT)

    def test_direct_execution_from_package_directory_loads_outer_package(self):
        package = Path(manager.__file__).resolve().parent
        code = ("import runpy; namespace = runpy.run_path('task_manager_node_tested.py'); "
                "modules = namespace['load_tested_modules'](); "
                "import agv_vision.yolo_detector as y; print(y.__file__); "
                "assert len(modules) == 4")
        result = subprocess.run([sys.executable, '-c', code], cwd=package,
                                capture_output=True, text=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(str(package / 'yolo_detector.py'), result.stdout)


if __name__ == '__main__':
    unittest.main()
