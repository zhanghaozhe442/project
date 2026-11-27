"""一键启动已测任务状态机（源码模式，无需 colcon 安装）。

启动内容：
  1. serial_bridge_node      - STM32 串口桥接
  2. camera_node             - 主摄像头图像
  3. task_manager_node_tested - 已测任务状态机（二维码识别已停用）

用法：
  ros2 launch /home/zhanghaozhe/agv_vision/launch/vision_tested.launch.py
  ros2 launch /home/zhanghaozhe/agv_vision/launch/vision_tested.launch.py \
      serial_port:=/dev/ttyUSB0 task_code:=452+321+254+312
"""

import os
import json
from pathlib import Path
import sys

_LAUNCH_ROOT = str(Path(__file__).resolve().parents[1])
if _LAUNCH_ROOT not in sys.path:
    sys.path.insert(0, _LAUNCH_ROOT)

from agv_vision.runtime_config import load_runtime_config
from agv_vision.imu_launch import imu_arguments, imu_bridge_parameters, imu_nodes

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context):
    source_dir = Path(
        LaunchConfiguration('source_dir').perform(context)
    ).expanduser().resolve()
    serial_port = LaunchConfiguration('serial_port').perform(context)
    baud_rate = int(LaunchConfiguration('baud_rate').perform(context))
    imu_params = imu_bridge_parameters(context, source_dir)
    imu_args = []
    for key, value in imu_params.items():
        text = str(value).lower() if isinstance(value, bool) else str(value)
        imu_args.extend(['-p', f'{key}:={text}'])
    camera_index = int(LaunchConfiguration('main_camera_index').perform(context))
    use_qr_camera = _as_bool(
        LaunchConfiguration('use_qr_camera').perform(context))
    task_code = LaunchConfiguration('task_code').perform(context)
    model_path = LaunchConfiguration('tested_model_path', default=os.environ.get('AGV_YOLO_MODEL', '')).perform(context)
    heartbeat_params = {
        'require_screen_start': _as_bool(LaunchConfiguration('require_screen_start', default='true').perform(context)),
        'require_mcu_heartbeat': _as_bool(LaunchConfiguration('require_mcu_heartbeat', default='false').perform(context)),
        'mcu_heartbeat_timeout_sec': float(LaunchConfiguration('mcu_heartbeat_timeout_sec', default='2.0').perform(context)),
        'mcu_ready_confirm_count': int(LaunchConfiguration('mcu_ready_confirm_count', default='3').perform(context)),
    }
    heartbeat_args = []
    for key, value in heartbeat_params.items():
        heartbeat_args.extend(['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}'])
    nav_timeout = float(LaunchConfiguration('nav_timeout_sec').perform(context))

    package_dir = source_dir / 'agv_vision'
    tested_script = package_dir / 'task_manager_node_tested.py'
    actions = []

    if tested_script.is_file():
        # 源码模式：直接运行源文件，保证使用当前修改，不依赖 colcon 安装。
        pythonpath = str(source_dir)
        if os.environ.get('PYTHONPATH'):
            pythonpath += os.pathsep + os.environ['PYTHONPATH']
        common = {
            'output': 'screen',
            'cwd': str(source_dir),
            'additional_env': {'PYTHONPATH': pythonpath},
        }
        actions.extend([
            ExecuteProcess(
                cmd=[
                    sys.executable, '-u',
                    str(package_dir / 'serial_bridge_node.py'),
                    '--ros-args',
                    '-p', f'serial_port:={serial_port}',
                    '-p', f'baud_rate:={baud_rate}',
                    '-p', 'auto_connect:=true',
                    *imu_args,
                    *heartbeat_args,
                ],
                **common,
            ),
            ExecuteProcess(
                cmd=[
                    sys.executable, '-u',
                    str(package_dir / 'camera_node.py'),
                    '--ros-args',
                    '-p', f'main_camera_index:={camera_index}',
                    '-p', f'use_qr_camera:={str(use_qr_camera).lower()}',
                    '-p', 'frame_width:=640',
                    '-p', 'frame_height:=480',
                ],
                **common,
            ),
            ExecuteProcess(
                cmd=[
                    sys.executable, '-u',
                    str(tested_script),
                    '--ros-args',
                    '-p', f'task_code:={task_code}',
                    *(['-p', 'tested_model_path:=' + json.dumps(model_path)] if model_path else []),
                    *heartbeat_args,
                    '-p', f'nav_timeout_sec:={nav_timeout}',
                    '-p', f'tested_scripts_dir:={source_dir / "test"}',
                ],
                **common,
            ),
        ])
    else:
        # 安装模式：源码目录不可用时，走已安装的 ROS 可执行文件。
        actions.extend([
            Node(
                package='agv_vision',
                executable='serial_bridge_node',
                name='serial_bridge_node',
                parameters=[{
                    'serial_port': serial_port,
                    'baud_rate': baud_rate,
                    'auto_connect': True,
                    **imu_params,
                    **heartbeat_params,
                }],
                output='screen',
            ),
            Node(
                package='agv_vision',
                executable='camera_node',
                name='camera_node',
                parameters=[{
                    'main_camera_index': camera_index,
                    'use_qr_camera': use_qr_camera,
                    'frame_width': 640,
                    'frame_height': 480,
                }],
                output='screen',
            ),
            Node(
                package='agv_vision',
                executable='task_manager_node_tested',
                name='task_manager_node',
                parameters=[{
                    'task_code': task_code,
                    **({'tested_model_path': model_path} if model_path else {}),
                    **heartbeat_params,
                    'nav_timeout_sec': nav_timeout,
                }],
                output='screen',
            ),
        ])

    if not Path(serial_port).exists():
        actions.append(LogInfo(
            msg=f'[警告] 串口不存在: {serial_port}，'
                '串口桥会保持 disconnected，任务状态机不会开始导航'))
    else:
        actions.append(LogInfo(
            msg=f'[信息] 使用串口: {serial_port}, 波特率: {baud_rate}'))

    actions.extend(imu_nodes(context, source_dir, serial_port))
    return actions


def generate_launch_description():
    default_source = str(Path(__file__).resolve().parents[1])

    sg = load_runtime_config(default_source)['startup_gate']
    def _arg_str(v):
        return str(v).lower() if isinstance(v, bool) else str(v)

    return LaunchDescription([
        *imu_arguments(),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='STM32 串口设备路径'),
        DeclareLaunchArgument(
            'baud_rate', default_value='115200',
            description='STM32 串口波特率'),
        DeclareLaunchArgument(
            'main_camera_index', default_value='0',
            description='主摄像头索引'),
        DeclareLaunchArgument(
            'use_qr_camera', default_value='false',
            description='是否打开独立扫码摄像头（二维码已停用，保持 false）'),
        DeclareLaunchArgument(
            'task_code', default_value='452+321+254+312',
            description='二维码停用期间使用的固定任务码'),
        DeclareLaunchArgument(
            'nav_timeout_sec', default_value='30.0',
            description='导航等待到位超时（秒）'),
        DeclareLaunchArgument(
            'source_dir', default_value=default_source,
            description='agv_vision 源码根目录'),
        DeclareLaunchArgument('require_screen_start', default_value=_arg_str(sg['require_screen_start']), description='等待屏幕启动回包45 FF FF 45后放行完整流程'),
        DeclareLaunchArgument('tested_model_path', default_value=os.environ.get('AGV_YOLO_MODEL', ''),
                             description='YOLO .onnx或NX .engine模型；留空使用节点默认值'),
        DeclareLaunchArgument('require_mcu_heartbeat', default_value=_arg_str(sg['require_mcu_heartbeat']), description='可选：额外以0x25限制任务；状态接收始终开启'),
        DeclareLaunchArgument('mcu_heartbeat_timeout_sec', default_value=_arg_str(sg['mcu_heartbeat_timeout_sec']), description='MCU周期状态有效时限秒数'),
        DeclareLaunchArgument('mcu_ready_confirm_count', default_value=_arg_str(sg['mcu_ready_confirm_count']), description='连续独立READY心跳确认次数'),
        OpaqueFunction(function=_launch_setup),
    ])
