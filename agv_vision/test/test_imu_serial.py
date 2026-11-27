"""0x66位姿帧、单位换算、初始化与断流转发验证。"""

import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from nav_msgs.msg import Odometry
from agv_vision.imu_serial import ImuSerialMixin, encode_imu_pose, odometry_pose_fields
from agv_vision.serial_protocol import STM32Protocol


def odometry(stamp=100_000_000_000, x=0.123, y=-0.456, yaw=math.pi/2):
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_link'
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw/2)
    msg.pose.pose.orientation.w = math.cos(yaw/2)
    return msg


class Bridge(ImuSerialMixin):
    def __init__(self):
        self.now = 100_000_000_000
        self.params = {'imu_forward_enabled': True, 'auto_connect': False}
        self.create_publisher = Mock(return_value=Mock())
        self.create_subscription = Mock(return_value=Mock())
        self.create_timer = Mock(return_value=Mock())
        self.get_logger = Mock(return_value=Mock())
        self._connect = Mock()
        self.stm32 = STM32Protocol()
        self.stm32._connected = True
        self.stm32._serial = Mock(is_open=True)
        self.stm32._serial.write.side_effect = len
        self._init_imu_forwarding()

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now))


class ImuWireTests(unittest.TestCase):
    def test_exact_frame_and_checksum_with_negative_values(self):
        node = Bridge()
        self.assertTrue(node.stm32.imu_pose_send(123, -456, 9000))
        raw = bytes(node.stm32._serial.write.call_args.args[0])
        self.assertEqual(raw, bytes.fromhex('39 66 7B 00 38 FE 28 23 D0 FF'))
        checksum = 0
        for value in raw[1:8]:
            checksum ^= value
        self.assertEqual(raw[8], checksum)

    def test_si_odometry_conversion_uses_full_quaternion_and_normalizes(self):
        msg = odometry()
        self.assertEqual(odometry_pose_fields(msg), (123, -456, 9000))
        msg.pose.pose.orientation.z *= 2
        msg.pose.pose.orientation.w *= 2
        self.assertEqual(odometry_pose_fields(msg), (123, -456, 9000))
        self.assertEqual(odometry_pose_fields(odometry(yaw=-math.pi)), (123, -456, -18000))

    def test_boundary_values_and_overflow_are_explicit(self):
        self.assertEqual(len(encode_imu_pose(-32768, 32767, 18000)), 6)
        for values in ((32768, 0, 0), (0, -32769, 0), (0, 0, 18001), (True, 0, 0), (1.5, 0, 0)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                encode_imu_pose(*values)
        for msg in (odometry(x=33.0), odometry(x=float('nan')), odometry(x=1e308)):
            with self.assertRaises(ValueError):
                odometry_pose_fields(msg)
        msg = odometry()
        msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = 0.0
        with self.assertRaises(ValueError):
            odometry_pose_fields(msg)


class ImuForwardingTests(unittest.TestCase):
    def setUp(self):
        self.mono = 10.0
        self.clock_patch = patch('agv_vision.imu_serial.time.monotonic', side_effect=lambda: self.mono)
        self.clock_patch.start()
        self.addCleanup(self.clock_patch.stop)
        self.node = Bridge()

    def advance(self, seconds):
        self.mono += seconds
        self.node.now += round(seconds * 1e9)

    def ready(self):
        self.node._imu_ready_callback(SimpleNamespace(data=True))

    def test_needs_ready_then_sends_each_sample_once(self):
        node = self.node
        node._imu_odom_callback(odometry())
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()
        self.ready()
        node._imu_forward_tick()
        node._imu_forward_tick()
        node.stm32._serial.write.assert_called_once()
        self.assertEqual(json.loads(node.pub_imu_status.publish.call_args.args[0].data)['yaw_cdeg'], 9000)

    def test_stale_odometry_and_stale_ready_stop_transmission(self):
        node = self.node
        self.ready()
        node._imu_odom_callback(odometry())
        self.advance(0.3)
        self.ready()
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()
        node._imu_odom_callback(odometry(stamp=node.now))
        self.advance(0.3)
        node._imu_odom_callback(odometry(stamp=node.now))
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()

    def test_reset_clears_cached_sample_and_rejects_pre_reset_queue(self):
        node = self.node
        self.ready()
        node._imu_odom_callback(odometry())
        self.advance(0.02)
        node._imu_ready_callback(SimpleNamespace(data=False))
        self.ready()
        node._imu_odom_callback(odometry(stamp=node.now-10_000_000))
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()
        node._imu_odom_callback(odometry(stamp=node.now))
        node._imu_forward_tick()
        node.stm32._serial.write.assert_called_once()

    def test_wrong_frame_invalid_and_out_of_order_samples_cannot_replace_latest(self):
        node = self.node
        self.ready()
        node._imu_odom_callback(odometry())
        node._imu_odom_callback(odometry(stamp=node.now-1, x=10.0))
        self.assertEqual(node._imu_latest[2][0], 123)
        self.advance(0.01)
        msg = odometry(stamp=node.now)
        msg.header.frame_id = 'wrong_odom'
        node._imu_odom_callback(msg)
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()
        self.advance(0.01)
        node._imu_odom_callback(odometry(stamp=node.now, x=33.0))
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()

    def test_future_source_time_is_rejected(self):
        self.ready()
        self.node._imu_odom_callback(odometry(stamp=self.node.now+1_000_000))
        self.node._imu_forward_tick()
        self.node.stm32._serial.write.assert_not_called()

    def test_disconnected_and_partial_write_do_not_count_a_success(self):
        node = self.node
        self.ready()
        node._imu_odom_callback(odometry())
        node.stm32._connected = False
        node._imu_forward_tick()
        node.stm32._serial.write.assert_not_called()
        node.stm32._connected = True
        node.stm32._serial.write.side_effect = lambda frame: 4
        node._imu_forward_tick()
        self.assertEqual(node._imu_sent_count, 0)
        self.assertFalse(node.stm32.is_connected)


if __name__ == '__main__':
    unittest.main()
