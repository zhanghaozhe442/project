"""四组任务码经真实区域流程/串口桥后的映射，不连接任何硬件。"""

import contextlib
import io
from itertools import permutations
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'test'))
import test_task_manager_manual as fixtures
from agv_vision.serial_bridge_node import SerialBridgeNode
from agv_vision.serial_protocol import STM32Protocol


class TaskRouteContractTests(fixtures.TaskManagerManualTest):
    def setUp(self):
        super().setUp()
        self.wire = STM32Protocol()
        self.wire._connected = True
        self.wire._serial = Mock(is_open=True)
        self.bridge = SimpleNamespace(stm32=self.wire, get_logger=lambda: Mock())
        self.node.pub_serial_cmd.publish.side_effect = lambda msg: SerialBridgeNode.cmd_callback(self.bridge, msg)

    def frames(self):
        return [bytes(call.args[0]) for call in self.wire._serial.write.call_args_list]

    def frame(self):
        self.node.flow.step_frame(self.node._current_frame)

    def finish_action(self):
        self.node.crane_done_callback(SimpleNamespace(data=True))
        self.frame()

    def process(self, colors, positions):
        n = self.node
        n._start_stage('process')
        flow = n.flow
        self.assertEqual(flow.place_order, tuple(positions))
        self.assertEqual(flow.grab_order, tuple(positions))
        self.assertEqual(flow.ring_colors, dict(zip(positions, colors)))
        self.assertEqual(n._slot_colors, flow.place_colors)
        flow.detector.process_frame = Mock(return_value={})
        flow._detect_slots = Mock(return_value={r: (12., -50.) for r in positions})
        for ring in positions:
            self.assertEqual(flow.target_ring, ring)
            self.frame()
            self.assertEqual(self.frames()[-1][1], 0x31)
            self.assertEqual(struct.unpack('<hhHf', self.frames()[-1][2:-2])[2], ring)
            self.finish_action()
        for ring in positions:
            self.assertEqual(flow.target_ring, ring)
            color = colors[positions.index(ring)]
            flow.material_detector.detect_all = Mock(return_value=[dict(
                color_id=color, cx=100., cy=100., conf=.99, box=(80,80,120,120))])
            flow.material_detector.box_width_to_mm = Mock(return_value=(12.,-50.,200.))
            self.frame()
            self.assertEqual(self.frames()[-1][1], 0x33)
            self.assertEqual(struct.unpack('<hhHf', self.frames()[-1][2:-2])[2], colors.index(color) + 1)
            self.finish_action()
        n._finish_stage()
        self.assertEqual(n._slot_colors, colors)

    def test_qr_placement_order_preserves_materials_and_route_for_all_position_permutations(self):
        n = self.node
        c1, c2 = [4, 1, 2], [2, 1, 4]
        for first_positions in permutations((1, 2, 3)):
            for second_positions in permutations((1, 2, 3)):
                p1, p2 = list(first_positions), list(second_positions)
                code = '+'.join(''.join(map(str, g)) for g in (c1, p1, c2, p2))
                with self.subTest(code=code), contextlib.redirect_stdout(io.StringIO()):
                    self.assertTrue(n._apply_task_code(code))
                    n._start_stage('turntable')
                    self.assertEqual(n.flow.order, c1)
                    self.assertEqual(n.flow.color_to_ring, {color: slot for slot, color in enumerate(c1, 1)})
                    n._finish_stage()
                    self.process(c1, p1)

                    n._start_stage('repository')
                    flow = n.flow
                    self.assertEqual(flow.ring_seq, p1)
                    self.assertEqual(flow.placement_colors, c1)
                    flow.detector.process_frame = Mock(return_value={})
                    flow._detect_slots = Mock(return_value={r: (12., -50.) for r in p1})
                    flow._in_deadzone_px = Mock(return_value=True)
                    for ring in p1:
                        self.assertEqual(flow.target_ring, ring)
                        self.frame()
                        self.finish_action()
                    n._finish_stage()
                    first_map = dict(zip(c1, p1))
                    self.assertEqual(n.color_to_ring, first_map)

                    n._start_stage('turntable')
                    self.assertEqual(n.flow.order, c2)
                    self.assertEqual(n.flow.color_to_ring, {color: slot for slot, color in enumerate(c2, 1)})
                    n._finish_stage()
                    self.process(c2, p2)

                    n._start_stage('stack')
                    flow = n.flow
                    self.assertEqual(flow.args.first_round_colors, c1)
                    flow.ring_detector.process_frame = Mock(return_value={})
                    start = len(self.frames())
                    # 第一层同色块的位置由第二组确定；第四组不能改变它。
                    def candidates(*args):
                        color = flow.color
                        return [], [(dict(color_id=color, cx=100., cy=100.),
                                     (10. * first_map[color], -50., 200.))]
                    with patch.object(n.modules[3], 'detect_candidates', side_effect=candidates):
                        for slot, color in enumerate(c2, 1):
                            self.assertEqual(flow.color, color)
                            self.frame()
                            frame = self.frames()[-1]
                            self.assertEqual(frame[1], 0x33)
                            self.assertEqual(struct.unpack('<hhHf', frame[2:-2]),
                                             (10 * first_map[color], -50, slot, 0.))
                            self.finish_action()
                    self.assertEqual(flow.phase, 'DONE')
                    self.assertEqual(len(self.frames()) - start, 3)
                    n._finish_stage()
                    self.assertEqual(n.state, fixtures.manager.STATE_GOTO_START)
