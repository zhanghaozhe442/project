"""独立IMU与两套视觉launch共用的启动配置。"""

from pathlib import Path
import os
import stat

import yaml
from ament_index_python.packages import get_package_prefix
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _value(context, name, default):
    return LaunchConfiguration(name, default=str(default)).perform(context)


def _enabled(context):
    return str(_value(context, 'enable_imu', 'false')).lower() in ('true', '1', 'yes', 'on')


def _forward_enabled(context):
    return (_enabled(context) and
            str(_value(context, 'imu_forward_enabled', 'false')).lower() in ('true', '1', 'yes', 'on'))


def imu_arguments(default_enabled='false'):
    return [
        DeclareLaunchArgument('enable_imu', default_value=default_enabled,
                              description='启动LPMS IMU数据读取和位置解算'),
        DeclareLaunchArgument('imu_forward_enabled', default_value='false',
                              description='显式开启IMU位姿0x66转发；默认只读取数据'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyUSB1', description='IMU独立串口，不可与STM32串口相同'),
        DeclareLaunchArgument('imu_baud_rate', default_value='115200'),
        DeclareLaunchArgument('imu_config', default_value='', description='IMU驱动YAML；留空使用项目config/rcs_imu.yaml'),
        DeclareLaunchArgument('imu_algorithm_config', default_value='', description='解算YAML；留空使用项目config/rcs_location_algorithm.yaml'),
        DeclareLaunchArgument('imu_send_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('imu_data_timeout_sec', default_value='0.25'),
    ]


def _config(context, source_dir, argument, filename):
    path = str(_value(context, argument, '')).strip()
    result = Path(path).expanduser() if path else Path(source_dir) / 'config' / filename
    result = result.resolve()
    if not result.is_file():
        raise RuntimeError('找不到IMU配置: ' + str(result))
    return str(result)


def imu_bridge_parameters(context, source_dir):
    if not _forward_enabled(context):
        return {'imu_forward_enabled': False}
    config = _config(context, source_dir, 'imu_algorithm_config', 'rcs_location_algorithm.yaml')
    with open(config) as stream:
        values = yaml.safe_load(stream)['rcs_location_algorithm']['ros__parameters']
    return {
        'imu_forward_enabled': True,
        'imu_send_rate_hz': float(_value(context, 'imu_send_rate_hz', '20.0')),
        'imu_data_timeout_sec': float(_value(context, 'imu_data_timeout_sec', '0.25')),
        'imu_odom_topic': values.get('odom_topic', '/rcs_location/algorithm/imu/odom'),
        'imu_odom_frame': values.get('odom_frame', 'odom'),
        'imu_body_frame': values.get('body_frame', 'base_link'),
    }


def validate_imu_port(port):
    """启动节点前检查端口，不打开设备、不发送探测命令。"""
    device = Path(port).expanduser()
    try:
        mode = device.stat().st_mode
    except FileNotFoundError:
        available = sorted(str(path) for pattern in ('ttyUSB*', 'ttyACM*', 'serial/by-id/*')
                           for path in Path('/dev').glob(pattern) if path.exists())
        hint = ('当前可见串口: ' + ', '.join(available)) if available else (
            '当前未发现 USB 串口；请检查 IMU 供电、USB 数据线和 USB 转串口连接')
        raise RuntimeError(f'IMU 设备不存在: {device}。{hint}。'
                           '请使用实际设备路径设置 imu_port；/dev/ttyUSB1 只是示例路径') from None
    except PermissionError:
        raise RuntimeError(f'无法访问 IMU 设备路径: {device}，请检查目录访问权限') from None
    if not stat.S_ISCHR(mode):
        raise RuntimeError(f'IMU 端口不是字符设备: {device}，请指定真实串口设备')
    if not os.access(device, os.R_OK | os.W_OK):
        raise RuntimeError(f'IMU 串口无读写权限: {device}，请检查设备所属组与当前用户权限')


def imu_nodes(context, source_dir, serial_port=None):
    if not _enabled(context):
        return []
    imu_port = str(_value(context, 'imu_port', '/dev/ttyUSB1'))
    if serial_port is not None and Path(imu_port).resolve() == Path(serial_port).resolve():
        raise RuntimeError('IMU与STM32不能占用同一串口，请分别指定imu_port和serial_port')
    validate_imu_port(imu_port)
    for package in ('rcs_imu', 'rcs_location'):
        try:
            get_package_prefix(package)
        except LookupError as error:
            raise RuntimeError('请先运行 bash scripts/build_imu.sh，'
                               '再 source .imu_runtime/install/setup.bash') from error
    return [
        Node(package='rcs_imu', executable='rcs_imu_node', name='rcs_imu', output='screen',
             parameters=[_config(context, source_dir, 'imu_config', 'rcs_imu.yaml'),
                         {'port': imu_port, 'baudrate': int(_value(context, 'imu_baud_rate', '115200'))}]),
        Node(package='rcs_location', executable='rcs_location_algorithm_node',
             name='rcs_location_algorithm', output='screen',
             parameters=[_config(context, source_dir, 'imu_algorithm_config', 'rcs_location_algorithm.yaml')]),
    ]
