"""检查两份入口的串口命令语义与实际字节，不连接串口。"""

import importlib.util
from pathlib import Path
import struct
import runpy
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def load(name, file):
    spec = importlib.util.spec_from_file_location(name, file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


PROTOCOLS = [load('audit_protocol_0', ROOT / 'agv_vision/serial_protocol.py')]
BRIDGES = [load('audit_bridge_0', ROOT / 'agv_vision/serial_bridge_node.py')]


class SerialCommandContractTests(unittest.TestCase):
    def protocol(self, module):
        protocol = module.STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        return protocol

    def invoke(self, bridge_module, protocol_module, command):
        protocol = self.protocol(protocol_module)
        logger = Mock()
        node = SimpleNamespace(stm32=protocol, get_logger=lambda: logger)
        bridge_module.SerialBridgeNode.cmd_callback(node, SimpleNamespace(data=command))
        frames = [bytes(call.args[0]) for call in protocol._serial.write.call_args_list]
        return frames, logger

    def assert_frame(self, frame, opcode, payload):
        self.assertEqual(frame[:2], bytes([0x39, opcode]))
        self.assertEqual(frame[2:-2], payload)
        checksum = opcode
        for byte in payload:
            checksum ^= byte
        self.assertEqual(frame[-2:], bytes([checksum, 0xff]))

    def test_every_bridge_protocol_combination_encodes_the_same_fields(self):
        samples = (
            ('MOVE_ABS 3', 0x21, bytes([3]) + bytes(5)),
            ('MOVE_REL -12 50 30', 0x22, struct.pack('<hhBB', -12, 50, 30, 0)),
            ('CIRCLE_CENTRE -12 50 3 -2.5', 0x31, struct.pack('<hhHf', -12, 50, 3, -2.5)),
            ('RAWDATA -12 50 2 -2.5', 0x33, struct.pack('<hhHf', -12, 50, 2, -2.5)),
            ('RAWDATA -12 50', 0x33, struct.pack('<hhHf', -12, 50, 0, 0.)),
            ('CRANE_EXECUTE 1 3', 0x44, bytes([1, 3]) + bytes(4)),
            ('CRANE_EXECUTE 0', 0x44, bytes(6)),
        )
        for bridge in BRIDGES:
            for protocol in PROTOCOLS:
                for command, opcode, payload in samples:
                    with self.subTest(bridge=bridge.__name__, protocol=protocol.__name__, command=command):
                        frames, logger = self.invoke(bridge, protocol, command)
                        self.assertEqual(len(frames), 1)
                        self.assert_frame(frames[0], opcode, payload)
                        logger.error.assert_not_called()

    def test_invalid_arity_fields_and_extra_depth_do_not_write(self):
        invalid = (
            'MOVE_ABS 1 2 30', 'MOVE_ABS 5', 'MOVE_ABS -1',
            'MOVE_REL 1 2 256', 'CIRCLE_CENTRE 1 2 4', 'CIRCLE_CENTRE nan 2 1',
            'CIRCLE_CENTRE 1 inf 1', 'CIRCLE_CENTRE 1 2 1 nan',
            'RAWDATA 1 2 200', 'RAWDATA 1 2 1 0.0 extra', 'RAWDATA 40000 2 1',
            'RAWDATA inf 2 1', 'CRANE_EXECUTE 2', 'CRANE_EXECUTE 1 4',
            'CRANE_EXECUTE 1 2 extra', 'SELECT_RING 0', 'SELECT_RING 4',
            'LED typo', 'POS_CALI typo 0', 'POS_CALI true 4',
            'CONNECT extra', 'DISCONNECT extra', 'QRCODE 412+321',
            'QRCODE 4129+321+214+312', 'QRCODE 412+321+215+312',
        )
        for bridge in BRIDGES:
            for protocol in PROTOCOLS:
                for command in invalid:
                    with self.subTest(bridge=bridge.__name__, protocol=protocol.__name__, command=command):
                        frames, logger = self.invoke(bridge, protocol, command)
                        self.assertEqual(frames, [])
                        logger.error.assert_called_once()

    def test_qrcode_frame_contains_exactly_fifteen_ascii_bytes_and_correct_xor(self):
        code = '412+321+214+312'
        for bridge in BRIDGES:
            for protocol in PROTOCOLS:
                frames, logger = self.invoke(bridge, protocol, 'QRCODE ' + code)
                self.assertEqual(len(frames), 1)
                frame = frames[0]
                self.assertEqual(len(frame), 20)
                self.assertEqual(frame[:3], bytes([0x3a, 0x81, 15]))
                self.assertEqual(frame[3:-2], code.encode('ascii'))
                checksum = 0
                for byte in frame[1:-2]:
                    checksum ^= byte
                self.assertEqual(frame[-2:], bytes([checksum, 0xff]))
                logger.error.assert_not_called()

    def test_coordinate_0x21_api_cannot_emit_an_ambiguous_packet(self):
        for module in PROTOCOLS:
            protocol = self.protocol(module)
            with self.assertRaisesRegex(ValueError, 'zone ID only'):
                protocol.car_move_abs(100, 200, 30)
            protocol._serial.write.assert_not_called()

    def test_repeated_connect_keeps_one_serial_connection_and_rx_thread(self):
        for module in PROTOCOLS:
            protocol = module.STM32Protocol()
            protocol._start_rx_thread = Mock()
            with patch.object(module.serial, 'Serial', return_value=Mock(is_open=True)) as create:
                self.assertTrue(protocol.connect())
                self.assertTrue(protocol.connect())
            create.assert_called_once()
            protocol._start_rx_thread.assert_called_once()

    def test_response_frames_have_consistent_callbacks_in_both_protocols(self):
        for module in PROTOCOLS:
            for opcode, callback, flag in ((0x39, 'on_car_reached', 'is_car_reached'),
                                            (0x40, 'on_rotate_reached', 'is_rotate_reached'),
                                            (0x43, 'on_crane_done', 'is_crane_done')):
                protocol = self.protocol(module)
                handler = Mock()
                rx_handler = Mock()
                setattr(protocol, callback, handler)
                protocol.on_rx_data = rx_handler
                protocol._rx_running = True
                protocol._serial.read.side_effect = [bytes([opcode]), b'\xff', b'\xff', bytes([opcode]),
                                                     module.serial.SerialException('end of test')]
                protocol._rx_loop()
                handler.assert_called_once_with()
                rx_handler.assert_called_once_with(callback.removeprefix('on_'), bytes([opcode, 0xff, 0xff, opcode]))
                self.assertTrue(getattr(protocol, flag))

    def test_consumed_response_flag_is_not_republished_after_rx_callback(self):
        for module in PROTOCOLS:
            for opcode, flag in ((0x39, 'is_car_reached'), (0x40, 'is_rotate_reached'),
                                 (0x43, 'is_crane_done')):
                with self.subTest(opcode=opcode):
                    protocol = self.protocol(module)
                    observed = []

                    def consume(name, raw):
                        observed.append(getattr(protocol, flag))
                        setattr(protocol, flag, False)

                    protocol.on_rx_data = consume
                    protocol._rx_running = True
                    protocol._serial.read.side_effect = [bytes([opcode]), b'\xff', b'\xff', bytes([opcode]),
                                                         module.serial.SerialException('end')]
                    protocol._rx_loop()
                    self.assertEqual(observed, [True])
                    self.assertFalse(getattr(protocol, flag))

    def test_direct_script_entrypoints_load_the_canonical_outer_protocol(self):
        for relative in ('serial_bridge_node.py', 'agv_vision/serial_bridge_node.py'):
            namespace = runpy.run_path(str(ROOT / 'agv_vision' / relative), run_name='audit_direct')
            protocol_module = sys.modules[namespace['STM32Protocol'].__module__]
            self.assertEqual(Path(protocol_module.__file__).resolve(), ROOT / 'agv_vision/serial_protocol.py')


if __name__ == '__main__':
    unittest.main()
