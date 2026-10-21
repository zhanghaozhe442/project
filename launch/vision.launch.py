"""
AGV视觉系统 Launch 文件

启动所有视觉相关节点:
  1. camera_node - USB摄像头
  2. qr_scan_node - 二维码扫描
  3. ring_detect_node - 同心圆环检测 (放置微调)
  4. serial_bridge_node - STM32串口通信
  5. task_manager_node - 任务调度 (转盘停止检测+物料颜色识别+抓取编排)
  6. vision_display_node - 可视化显示 (可选)

用法:
  ros2 launch agv_vision vision.launch.py
  ros2 launch agv_vision vision.launch.py display:=false
  ros2 launch agv_vision vision.launch.py serial_port:=/dev/ttyTHS1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # 获取配置文件路径
    config = os.path.join(
        get_package_share_directory('agv_vision'),
        'config',
        'params.yaml'
    )

    # Launch 参数
    arg_display = DeclareLaunchArgument(
        'display', default_value='true',
        description='是否启动可视化显示窗口'
    )
    arg_serial = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyUSB0',
        description='STM32串口设备路径'
    )
    arg_auto_connect = DeclareLaunchArgument(
        'auto_connect', default_value='true',
        description='是否自动连接串口'
    )
    arg_use_qr_camera = DeclareLaunchArgument(
        'use_qr_camera', default_value='true',
        description='是否使用独立扫码摄像头'
    )
    arg_task_manager = DeclareLaunchArgument(
        'task_manager_executable', default_value='task_manager_node',
        description='任务状态机；task_manager_node_tested 使用已测脚本'
    )

    # 摄像头节点
    camera_node = Node(
        package='agv_vision',
        executable='camera_node',
        name='camera_node',
        parameters=[config, {
            'use_qr_camera': LaunchConfiguration('use_qr_camera'),
        }],
        output='screen',
    )

    # 二维码扫描节点
    qr_scan_node = Node(
        package='agv_vision',
        executable='qr_scan_node',
        name='qr_scan_node',
        parameters=[config],
        output='screen',
    )

    # 同心圆环检测节点
    ring_detect_node = Node(
        package='agv_vision',
        executable='ring_detect_node',
        name='ring_detect_node',
        parameters=[config],
        output='screen',
    )

    # 串口通信桥接节点
    serial_bridge_node = Node(
        package='agv_vision',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        parameters=[config, {
            'serial_port': LaunchConfiguration('serial_port'),
            'auto_connect': LaunchConfiguration('auto_connect'),
        }],
        output='screen',
    )

    # 任务管理节点 (编排搬运流程: 扫码→转盘停止→找物料→对准→抓取)
    task_manager_node = Node(
        package='agv_vision',
        executable=LaunchConfiguration('task_manager_executable'),
        name='task_manager_node',
        parameters=[config],
        output='screen',
    )

    # 可视化显示节点 (条件启动)
    vision_display_node = Node(
        package='agv_vision',
        executable='vision_display_node',
        name='vision_display_node',
        parameters=[config],
        condition=IfCondition(LaunchConfiguration('display')),
        output='screen',
    )

    return LaunchDescription([
        arg_display,
        arg_serial,
        arg_auto_connect,
        arg_use_qr_camera,
        arg_task_manager,
        camera_node,
        qr_scan_node,
        ring_detect_node,
        serial_bridge_node,
        task_manager_node,
        vision_display_node,
    ])
