"""旧物料脚本迁移为XY+转盘索引后的串口回归测试。"""

import ast
import contextlib
import importlib
import io
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent))
sys.path.insert(0, str(TEST_DIR))

from agv_vision.serial_protocol import STM32Protocol


class RawdataNoDepthTest(unittest.TestCase):
    def protocol(self):
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        return protocol

    def payload(self, protocol):
        frame = bytes(protocol._serial.write.call_args.args[0])
        self.assertEqual(len(frame), 14)
        self.assertEqual(frame[:2], bytes([0x39, 0x33]))
        return struct.unpack('<hhHf', frame[2:-2])

    def test_legacy_tuners_send_indices_instead_of_local_depth(self):
        for module_name, class_name in (('turntable_tune', 'TurntableTuner'),
                                        ('turntable1', 'TurntableTuner'),
                                        ('merge_turntable', 'MergeTurntable'),
                                        ('merge_turntable_loop_seq', 'MergeTurntableLoop')):
            cls = getattr(importlib.import_module(module_name), class_name)
            for target_index in (0, 1, 2, 3):
                with self.subTest(module=module_name, target_index=target_index):
                    flow = cls.__new__(cls)
                    flow.stm32 = self.protocol()
                    flow.send_count = 0
                    flow._pub_tx = Mock()
                    with contextlib.redirect_stdout(io.StringIO()):
                        flow._send_rawdata(12, -50, 375, target_index=target_index)
                    self.assertEqual(self.payload(flow.stm32), (12, -50, target_index, 0.0))
                    self.assertIn('target_index=%d' % target_index, str(flow._pub_tx.call_args))
                    self.assertNotIn('375', str(flow._pub_tx.call_args))

    def test_configured_turntable_mapping_is_forwarded(self):
        for name in ('turntable_tune', 'turntable1'):
            cls = importlib.import_module(name).TurntableTuner
            flow = cls.__new__(cls)
            flow.stm32 = self.protocol()
            flow.color_to_ring = {4: 3}
            flow._selected_colors = set()
            flow.send_count = 0
            flow._pub_tx = flow._send_select_ring = Mock()
            flow._send_rawdata_with_ring(12, -50, 375, color_id=4)
            self.assertEqual(self.payload(flow.stm32), (12, -50, 3, 0.0))

    def test_ring_grab_sends_turntable_index_and_tuner_sends_zero(self):
        from test_ring_place_grab import RingPlaceGrabTest
        from ring_place_tune import RingPlaceTuner

        flow = RingPlaceGrabTest.__new__(RingPlaceGrabTest)
        flow.stm32 = self.protocol()
        flow.ros_pub = None
        flow.place_colors = [4, 5, 2]
        self.assertTrue(flow._send_rawdata_grab(2, 12, -50, 375))
        self.assertEqual(self.payload(flow.stm32), (12, -50, 3, 0.0))
        self.assertTrue(flow._send_rawdata_grab(4, 12, -50, 375))
        self.assertEqual(self.payload(flow.stm32), (12, -50, 1, 0.0))
        flow = RingPlaceTuner.__new__(RingPlaceTuner)
        flow.stm32 = self.protocol()
        flow.raw_count = 0
        flow.i = 2
        flow._pub_tx = Mock()
        flow._send_rawdata(12, -50, 375)
        self.assertEqual(self.payload(flow.stm32), (12, -50, 0, 0.0))

    def test_ros_bridges_optional_index_and_invalid_depth(self):
        # 直接执行实际cmd_callback，无需初始化ROS节点或连接硬件。
        for relative in ('agv_vision/serial_bridge_node.py',
                         'agv_vision/agv_vision/serial_bridge_node.py'):
            source = TEST_DIR.parent / relative
            tree = ast.parse(source.read_text())
            method = next(node for node in ast.walk(tree)
                          if isinstance(node, ast.FunctionDef) and node.name == 'cmd_callback')
            namespace = {}
            exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
            for command, expected in (('RAWDATA 12 -50', (12, -50, 0, 0.0)),
                                      ('RAWDATA 12 -50 3 0.125', (12, -50, 3, 0.125))):
                protocol = self.protocol()
                logger = Mock()
                node = SimpleNamespace(stm32=protocol, get_logger=lambda: logger)
                namespace['cmd_callback'](node, SimpleNamespace(data=command))
                self.assertEqual(self.payload(protocol), expected)
                logger.error.assert_not_called()
            protocol = self.protocol()
            logger = Mock()
            node = SimpleNamespace(stm32=protocol, get_logger=lambda: logger)
            namespace['cmd_callback'](node, SimpleNamespace(data='RAWDATA 12 -50 375'))
            protocol._serial.write.assert_not_called()
            logger.error.assert_called_once()


if __name__ == '__main__':
    unittest.main()
