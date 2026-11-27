"""默认只读取IMU数据与解算；显式开启转发后才启动STM32串口桥。"""

from pathlib import Path
import sys

ROOT = str(Path(__file__).resolve().parents[1])
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from agv_vision.imu_launch import imu_arguments, imu_bridge_parameters, imu_nodes


def _launch_setup(context):
    source = Path(LaunchConfiguration('source_dir').perform(context)).expanduser().resolve()
    port = LaunchConfiguration('serial_port').perform(context)
    params = imu_bridge_parameters(context, source)
    if not params['imu_forward_enabled']:
        return imu_nodes(context, source)
    baud = int(LaunchConfiguration('baud_rate').perform(context))
    actions = imu_nodes(context, source, port)
    script = source / 'agv_vision/serial_bridge_node.py'
    if script.is_file():
        command = [sys.executable, '-u', str(script), '--ros-args',
                   '-p', f'serial_port:={port}', '-p', f'baud_rate:={baud}']
        for key, value in params.items():
            text = str(value).lower() if isinstance(value, bool) else str(value)
            command.extend(['-p', f'{key}:={text}'])
        actions.append(ExecuteProcess(cmd=command, output='screen', cwd=str(source)))
    else:
        actions.append(Node(package='agv_vision', executable='serial_bridge_node', output='screen',
                            parameters=[{'serial_port': port, 'baud_rate': baud, **params}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('source_dir', default_value=ROOT),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        *imu_arguments(default_enabled='true'),
        OpaqueFunction(function=_launch_setup),
    ])
