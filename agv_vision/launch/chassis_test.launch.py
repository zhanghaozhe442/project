"""
底盘单独测试 Launch - 真机串口版, 不带视觉/二维码/塔吊/任务管理, 只测底盘移动

2个节点:
  1. serial_bridge_node  - STM32串口通信 (MOVE_ABS -> 10字节帧发区域索引)
  2. chassis_patrol      - 巡检驱动: 依次 MOVE_ABS 0->1->2->3->4, 等car_reached反馈

真机无 /sim/odom, wait_odom=false 跳过里程计等待, 误差统计显示NaN。

用法:
  ros2 launch agv_vision chassis_test.launch.py            # 巡1圈
  ros2 launch agv_vision chassis_test.launch.py loops:=3   # 巡3圈
  ros2 launch agv_vision chassis_test.launch.py loops:=0   # 无限循环
  ros2 launch agv_vision chassis_test.launch.py serial_port:=/dev/ttyTHS1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # 巡检圈数 (0=无限循环)
    arg_loops = DeclareLaunchArgument(
        'loops', default_value='1',
        description='巡检圈数, 0=无限循环'
    )
    arg_serial_port = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='STM32串口设备路径'
    )
    arg_auto_connect = DeclareLaunchArgument(
        'auto_connect', default_value='true',
        description='是否自动连接串口'
    )

    # 配置文件
    config = os.path.join(
        get_package_share_directory('agv_vision'),
        'config',
        'params.yaml'
    )

    # STM32串口通信桥接 (真机)
    serial_bridge = Node(
        package='agv_vision',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        parameters=[config, {
            'serial_port': LaunchConfiguration('serial_port'),
            'auto_connect': LaunchConfiguration('auto_connect'),
        }],
        output='screen',
    )

    # 巡检驱动 (按区域0->1->2->3->4顺序导航并统计, 真机无odom跳过等待)
    patrol = Node(
        package='agv_vision',
        executable='chassis_patrol',
        name='chassis_patrol',
        parameters=[{
            'route': [0, 1, 2, 3, 4],
            'loops': LaunchConfiguration('loops'),
            'wait_odom': False,
        }],
        output='screen',
    )

    return LaunchDescription([
        arg_loops,
        arg_serial_port,
        arg_auto_connect,
        serial_bridge,
        patrol,
    ])
