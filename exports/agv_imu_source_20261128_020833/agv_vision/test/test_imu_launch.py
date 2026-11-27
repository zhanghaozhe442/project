"""IMU启动配置：单串口所有权、参数覆盖和解算话题转发。"""

from pathlib import Path
import importlib.util
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from agv_vision.imu_launch import imu_bridge_parameters, imu_nodes, validate_imu_port


def context(**values):
    result = LaunchContext()
    result.launch_configurations.update(values)
    return result


class ImuLaunchTests(unittest.TestCase):
    def test_default_visual_launch_does_not_require_imu_packages(self):
        with patch('agv_vision.imu_launch.get_package_prefix') as lookup:
            self.assertEqual(imu_bridge_parameters(context(), ROOT), {'imu_forward_enabled': False})
            self.assertEqual(imu_nodes(context(), ROOT, '/dev/ttyUSB0'), [])
            lookup.assert_not_called()

    def test_same_device_including_symlinks_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            device = Path(folder) / 'device'
            device.touch()
            alias = Path(folder) / 'alias'
            alias.symlink_to(device)
            for imu_port in (str(device), str(alias)):
                with self.subTest(port=imu_port), self.assertRaisesRegex(RuntimeError, '同一串口'):
                    imu_nodes(context(enable_imu='true', imu_port=imu_port), ROOT, str(device))

    def test_driver_port_override_and_algorithm_nodes(self):
        ctx = context(enable_imu='true', imu_port='/dev/test_imu', imu_baud_rate='921600')
        with patch('agv_vision.imu_launch.get_package_prefix', return_value='/test'), \
                patch('agv_vision.imu_launch.validate_imu_port'):
            nodes = imu_nodes(ctx, ROOT, '/dev/test_mcu')
        self.assertEqual(len(nodes), 2)
        values = evaluate_parameters(ctx, nodes[0]._Node__parameters)
        self.assertEqual(values[1], {'port': '/dev/test_imu', 'baudrate': 921600})
        self.assertEqual(Path(values[0]), ROOT / 'config/rcs_imu.yaml')

    def test_enabling_imu_does_not_enable_serial_forwarding(self):
        self.assertEqual(imu_bridge_parameters(context(enable_imu='true',
            imu_algorithm_config='/missing/not_needed.yaml'), ROOT), {'imu_forward_enabled': False})

    def test_standalone_default_reads_without_starting_bridge(self):
        spec = importlib.util.spec_from_file_location('imu_standalone', ROOT / 'launch/imu_serial.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        # 同一个路径在纯读取模式下不应被视为占用中的MCU串口。
        ctx = context(enable_imu='true', source_dir=str(ROOT),
                      imu_port='/dev/test_imu', serial_port='/dev/test_imu')
        with patch('agv_vision.imu_launch.get_package_prefix', return_value='/test'), \
                patch('agv_vision.imu_launch.validate_imu_port'):
            nodes = module._launch_setup(ctx)
        self.assertEqual(len(nodes), 2)
        self.assertEqual([node.node_package for node in nodes], ['rcs_imu', 'rcs_location'])

    def test_standalone_forwarding_requires_explicit_enable(self):
        spec = importlib.util.spec_from_file_location('imu_standalone', ROOT / 'launch/imu_serial.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        ctx = context(enable_imu='true', imu_forward_enabled='true', source_dir=str(ROOT),
                      imu_port='/dev/test_imu', serial_port='/dev/test_mcu', baud_rate='115200')
        with patch('agv_vision.imu_launch.get_package_prefix', return_value='/test'), \
                patch('agv_vision.imu_launch.validate_imu_port'):
            actions = module._launch_setup(ctx)
        self.assertEqual(len(actions), 3)

    def test_missing_port_stops_launch_before_creating_nodes(self):
        with tempfile.TemporaryDirectory() as folder:
            missing = str(Path(folder) / 'missing_imu')
            with patch('agv_vision.imu_launch.Node') as node:
                with self.assertRaisesRegex(RuntimeError, 'IMU 设备不存在'):
                    imu_nodes(context(enable_imu='true', imu_port=missing), ROOT)
                node.assert_not_called()

    def test_regular_file_is_not_a_serial_port(self):
        with tempfile.NamedTemporaryFile() as file:
            with self.assertRaisesRegex(RuntimeError, '不是字符设备'):
                validate_imu_port(file.name)

    def test_pseudo_serial_and_stable_symlink_are_accepted(self):
        master, slave = os.openpty()
        try:
            with tempfile.TemporaryDirectory() as folder:
                alias = Path(folder) / 'imu'
                alias.symlink_to(os.ttyname(slave))
                validate_imu_port(os.ttyname(slave))
                validate_imu_port(str(alias))
        finally:
            os.close(master)
            os.close(slave)

    def test_algorithm_frames_and_topic_are_forwarded_to_bridge(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'algorithm.yaml'
            path.write_text(yaml.safe_dump({'rcs_location_algorithm': {'ros__parameters': {
                'odom_topic': '/custom/odom', 'odom_frame': 'local', 'body_frame': 'robot'}}}))
            values = imu_bridge_parameters(context(enable_imu='true', imu_forward_enabled='true',
                imu_algorithm_config=str(path), imu_send_rate_hz='40.0'), ROOT)
        self.assertEqual(values['imu_odom_topic'], '/custom/odom')
        self.assertEqual((values['imu_odom_frame'], values['imu_body_frame']), ('local', 'robot'))
        self.assertEqual(values['imu_send_rate_hz'], 40.0)


if __name__ == '__main__':
    unittest.main()
