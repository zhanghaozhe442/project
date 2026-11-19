"""单元测试：验证 task_manager_node_manual 的手动按键推进状态机逻辑。"""

import contextlib
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision import task_manager_node_manual as manager


class TaskManagerManualTest(unittest.TestCase):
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

        self.node = n = manager.TaskManagerNodeManual.__new__(manager.TaskManagerNodeManual)
        n.modules = self.modules
        n._bridge_connected = True
        n._disconnected_at = None
        n._last_connect_request = 0.0
        n.require_serial_bridge = True
        n.protocol = manager.BridgeProtocol(n)
        n.pub_serial_cmd = Mock()
        n.pub_qr_trigger = Mock()
        n.flow_log = Mock()
        n.get_logger = Mock(return_value=Mock())
        params = {
            'tested_action_timeout_sec': 0.0,
            'tested_model_path': '/unused.onnx',
            'tested_stack_roi': [0, 0, 640, 480],
            'nav_timeout_sec': 0.0,
            'send_nav_cmd': False,
            'require_serial_bridge': True,
            'skip_qr_wait': False,
            'enable_qr_scan': True,
            'qr_scan_timeout_sec': 6.0,
            'qr_min_consecutive': 2,
            'qr_use_main_camera': True,
            'task_code': '452+321+254+312',
            'qr_search_step_mm': 50,
            'qr_search_max': 10,
        }
        n.get_parameter = lambda name: SimpleNamespace(value=params[name])
        n.nav_timeout = 0.0
        n.send_nav_cmd = False
        n.skip_qr_wait = False
        n.enable_qr_scan = True
        n.qr_scan_timeout = 6.0
        n.qr_min_consecutive = 2
        n.qr_use_main_camera = True
        n.task_code = '452+321+254+312'
        n.qr_detector = Mock()
        n.qr_detector.is_scanning = False
        n.qr_detector.process_frame.return_value = (False, None)
        n.nav_targets = {0: [0, 0, 50], 1: [1, 0, 50], 2: [2, 0, 50], 3: [3, 0, 50], 4: [4, 0, 50]}
        n._publish_status = Mock()
        n._publish_image = Mock()
        n._current_frame = np.zeros((480, 640, 3), dtype=np.uint8)
        n._frame_number = n._consumed_frame = 0
        n.current_batch = 1
        n.batch1_colors, n.batch1_positions = [4, 5, 2], [3, 2, 1]
        n.batch2_colors, n.batch2_positions = [2, 5, 4], [3, 1, 2]
        n._first_round_colors, n._slot_colors = [], []
        n.flow = n.stage = None
        n._car_reached = False
        n._manual_arrive_requested = False
        n._nav_start_time = 0.0
        n._current_nav_zone = 0
        n._nav_prompt_shown = False
        n._last_reminder_time = 0.0
        n._all_done_logged = False
        n._goto_qr_nav_sent = n._qr_arrived = n._qr_trigger_sent = False
        n._qr_scan_trigger_time, n._qr_search_count = 0.0, 0
        n._qr_last_raw = ''
        n.state = manager.STATE_IDLE

    def tearDown(self):
        for p in reversed(self.patches):
            p.stop()

    def test_manual_key_press_transitions(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            # 1. IDLE -> GOTO_QR
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)

            # 在 GOTO_QR 未按键前，不会推进
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)

            # 触发按键 -> 到达二维码区，触发扫码（仍停留在 GOTO_QR 等待扫出任务码）
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertTrue(n._qr_arrived)
            self.assertTrue(n._qr_trigger_sent)
            n.pub_qr_trigger.publish.assert_called_once()

            # 模拟扫码结果到达 -> 解析任务码并下发 QRCODE -> 前往原料区
            n.qr_result_callback(SimpleNamespace(detected=True, data='452+321+254+312'))
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
            qr_cmds = [c.args[0].data for c in n.pub_serial_cmd.publish.call_args_list]
            self.assertEqual(qr_cmds.count('QRCODE 452+321+254+312'), 10)

            # 在 GOTO_MATERIAL 未按键前，等待
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

            # 按键确认到达原料区 -> 进入 turntable 抓取
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_turntable')
            self.assertIsNotNone(n.flow)

            # 模拟 turntable 步骤完成
            n.flow.phase = 'DONE'
            n._finish_stage()
            # turntable 完成后应进入 GOTO_PROC1
            self.assertEqual(n.state, manager.STATE_GOTO_PROC1)

            # 在 GOTO_PROC1 未按键前，等待
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_PROC1)

            # 按键确认到达粗加工区 -> 进入 process
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_process')

            # 模拟 process 步骤完成
            n.flow.place_colors = [4, 5, 2]
            n._finish_stage()
            # process 完成后进入 GOTO_REPO1
            self.assertEqual(n.state, manager.STATE_GOTO_REPO1)

            # 按键确认到达暂存区 -> 进入 repository
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_repository')

            # 模拟 repository 步骤完成
            n.flow.placement_colors = [4, 5, 2]
            n.flow.ring_seq = [3, 2, 1]
            n._finish_stage()
            # 第1轮暂存完成后，切换到批次 2，前往原料区
            self.assertEqual(n.current_batch, 2)
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

            # 按键确认到达原料区 (第2批) -> 进入 turntable
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_turntable')

            # 模拟第2批 turntable 完成
            n.flow.order = [2, 5, 4]
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_PROC2)

            # 按键确认到达粗加工区 (第2批) -> 进入 process
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_process')

            # 模拟第2批 process 完成
            n.flow.place_colors = [2, 5, 4]
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_REPO2)

            # 按键确认到达暂存区 (第2批码垛) -> 进入 stack
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_stack')

            # 模拟第2批 stack 完成
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_START)

            # 按键确认返回起点 -> ALL_DONE
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_ALL_DONE)

    def test_stack_uses_saved_first_layer_ring_order_and_matches_car_slots(self):
        n = self.node
        n.current_batch = 2
        n._first_round_colors = [4, 5, 2]
        n.color_to_ring = {4: 2, 5: 3, 2: 1}
        n._slot_colors = [5, 2, 4]
        n._start_stage('stack')
        flow = n.flow
        self.assertEqual(flow.args.first_round_positions, [2, 3, 1])
        self.assertEqual(flow.args.order_colors, [2, 4, 5])
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (1, 2, 2))
        flow.step([(dict(color_id=2, cx=50., cy=60.), (10., -20., 200.))])
        self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data, 'RAWDATA 10 -20 2 0.0')
        n.protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (2, 4, 3))

    def test_task_cmd_callback(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state = manager.STATE_GOTO_PROC1
            self.assertFalse(n._manual_arrive_requested)
            n._task_cmd_callback(SimpleNamespace(data='next'))
            self.assertTrue(n._manual_arrive_requested)
            self.assertTrue(n._check_nav_arrived())
            self.assertFalse(n._manual_arrive_requested)

    def test_ignore_key_during_stage(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state = 'b1_process'
            n.trigger_manual_arrive()
            self.assertFalse(n._manual_arrive_requested)

    def test_qr_main_camera_scan_and_invalid_retry(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertTrue(n._qr_arrived)

            # 非法任务码：继续保持扫码并重新触发
            n._frame_number = 1
            n.qr_detector.process_frame.return_value = (True, 'INVALID-QR')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertEqual(n.pub_qr_trigger.publish.call_count, 2)

            # 合法任务码：解析更新批次颜色和环位，下发 STM32 并切换至原料区
            n._frame_number = 2
            n.qr_detector.process_frame.return_value = (True, ' 156+321+516+231\n')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
            self.assertEqual(n.batch1_colors, [1, 5, 6])
            self.assertEqual(n.batch1_positions, [3, 2, 1])
            self.assertEqual(n.batch2_colors, [5, 1, 6])
            self.assertEqual(n.batch2_positions, [2, 3, 1])
            qr_cmds = [c.args[0].data for c in n.pub_serial_cmd.publish.call_args_list]
            self.assertEqual(qr_cmds.count('QRCODE 156+321+516+231'), 10)

    def test_qr_timeout_retrigger_and_fallback_cmd(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            n._qr_scan_trigger_time -= 10.0
            n.state_machine_tick()
            self.assertEqual(n._qr_search_count, 1)
            self.assertEqual(n.pub_qr_trigger.publish.call_count, 2)

            n._task_cmd_callback(SimpleNamespace(data='fallback'))
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

    def test_qr_disabled_uses_fixed_task_code(self):
        n = self.node
        n.enable_qr_scan = False
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

    def test_crane_done_updates_turntable_and_non_turntable_stages(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            n.qr_result_callback(SimpleNamespace(detected=True, data='452+321+254+312'))
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_turntable')

            # WAIT 阶段收到 0x43：被忽略且清理 is_crane_done，避免残留到下一帧 TUNE
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertFalse(n.protocol.is_crane_done)
            self.assertEqual(n.flow.done_count, 0)

            # 非 turntable 阶段（process/repository/stack）收到 0x43：置位并立即发布状态日志
            tt = n.modules[0]
            n.flow.phase = tt.PHASE_CRANE
            n.flow._awaiting_grab_feedback = True
            n.flow._last_crane_rx_t = 0.0
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertEqual(n.flow.done_count, 1)

            n.stage = 'process'
            n.state = 'b1_process'
            n.flow = SimpleNamespace(phase='place')
            n.protocol.on_rx_data = None
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertTrue(n.protocol.is_crane_done)
            n._publish_status.assert_called_with('b1_process: rx_crane_done(0x43) phase=place')


if __name__ == '__main__':
    unittest.main()
