"""公共0x31/0x33的14字节帧与普通10字节指令回归测试。"""

from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from agv_vision.serial_protocol import STM32Protocol
from ring_serial_protocol import RingSTM32Protocol
from stack_serial_protocol import StackSTM32Protocol


class SerialProtocolFrameTest(unittest.TestCase):
    def protocol(self, cls=STM32Protocol):
        protocol = cls()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        return protocol

    def frame(self, protocol, length, command):
        frame = bytes(protocol._serial.write.call_args.args[0])
        self.assertEqual(len(frame), length)
        self.assertEqual(frame[:2], bytes([0x39, command]))
        checksum = 0
        for byte in frame[1:-2]:
            checksum ^= byte
        self.assertEqual(frame[-2:], bytes([checksum, 0xff]))
        return frame

    def test_both_visual_commands_are_fourteen_bytes_at_all_entrypoints(self):
        for cls in (STM32Protocol, RingSTM32Protocol, StackSTM32Protocol):
            for yaw in (0., 0.125, -3.625, 17.12345):
                with self.subTest(cls=cls.__name__, yaw=yaw):
                    protocol = self.protocol(cls)
                    self.assertTrue(protocol.circle_centre_send(-32768, 32767, 3, yaw))
                    frame = self.frame(protocol, 14, 0x31)
                    x, y, ring, actual = struct.unpack('<hhHf', frame[2:-2])
                    self.assertEqual((x, y, ring), (-32768, 32767, 3))
                    self.assertAlmostEqual(actual, yaw, places=5)
                    self.assertTrue(protocol.rawdata_send(12, -50, 2, yaw))
                    frame = self.frame(protocol, 14, 0x33)
                    x, y, third, actual = struct.unpack('<hhHf', frame[2:-2])
                    self.assertEqual((x, y, third), (12, -50, 2))
                    self.assertAlmostEqual(actual, yaw, places=5)

    def test_ring_identifier_is_two_bytes_and_yaw_starts_at_byte_eight(self):
        protocol = self.protocol()
        protocol.circle_centre_send(15, -9, 300, -3.625)
        frame = self.frame(protocol, 14, 0x31)
        self.assertEqual(frame[6:8], bytes([0x2c, 0x01]))
        self.assertEqual(struct.unpack('<f', frame[8:12])[0], -3.625)

    def test_existing_calls_default_yaw_to_zero_in_fourteen_byte_frames(self):
        protocol = self.protocol()
        protocol.rawdata_send(12, -50)
        frame = self.frame(protocol, 14, 0x33)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, 0, 0.))
        protocol.circle_centre_send(15, -9)
        frame = self.frame(protocol, 14, 0x31)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (15, -9, 0, 0.))

    def test_other_commands_keep_ten_byte_frames(self):
        protocol = self.protocol()
        protocol.select_ring(2)
        self.frame(protocol, 10, 0x42)
        protocol.crane_execute(0)
        self.frame(protocol, 10, 0x44)
        protocol.car_rotate(-12, speed=0)
        self.frame(protocol, 10, 0x61)
        protocol.car_move_rel(12, -50)
        self.frame(protocol, 10, 0x22)

    def test_rawdata_rejects_depth_or_invalid_index_before_writing(self):
        protocol = self.protocol()
        for target in (-1, 4, 375, 1.5):
            with self.subTest(target=target), self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, target)
        protocol._serial.write.assert_not_called()

    def test_rawdata_default_index_is_zero_at_common_entrypoints(self):
        for cls in (STM32Protocol, RingSTM32Protocol):
            protocol = self.protocol(cls)
            protocol.rawdata_send(12, -50, yaw_angle=0.125)
            frame = self.frame(protocol, 14, 0x33)
            self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, 0, 0.125))

    def test_nonfinite_yaw_is_rejected_before_writing(self):
        protocol = self.protocol()
        for value in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, 0, value)
            with self.assertRaises(ValueError):
                protocol.circle_centre_send(12, -50, 2, value)
        protocol._serial.write.assert_not_called()

    def test_disconnected_protocol_does_not_write(self):
        protocol = self.protocol()
        protocol._connected = False
        self.assertFalse(protocol.circle_centre_send(1, 2, 3, 0.125))
        self.assertFalse(protocol.rawdata_send(1, 2, 3, 0.125))
        protocol._serial.write.assert_not_called()


if __name__ == '__main__':
    unittest.main()
