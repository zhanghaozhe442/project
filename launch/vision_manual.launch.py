"""一键启动手动按键推进任务状态机（源码模式，无需 colcon 安装）。

启动内容：
  1. serial_bridge_node      - STM32 串口桥接 (执行机械臂/抓取动作)
  2. camera_node             - 主摄像头图像
  3. task_manager_node_manual - 手动按键任务状态机 (按回车推进地点)

默认使用 conda project 环境启动节点，启动前检查 OpenCV 与 ROS Python 依赖。
可用 python_executable:=/环境路径/bin/python3 覆盖解释器。

用法：
  ros2 launch launch/vision_manual.launch.py
  ros2 launch launch/vision_manual.launch.py serial_port:=/dev/ttyUSB0 task_code:=412+321+214+312
"""

import os
from pathlib import Path
import json
import shutil
import subprocess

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


def _resolve_python(configured=''):
    """显式选择 project 环境，避免 ros2 的系统 Python 传给子进程。"""
    if configured:
        found = shutil.which(os.path.expanduser(configured))
        if found:
            return found
        raise RuntimeError('找不到指定的 Python: ' + configured)
    candidates = []
    active = os.environ.get('CONDA_PREFIX', '')
    if active and Path(active).name == 'project':
        candidates.append(Path(active) / 'bin/python3')
    conda_exe = os.environ.get('CONDA_EXE', '')
    if conda_exe:
        candidates.append(Path(conda_exe).parent.parent / 'envs/project/bin/python3')
    candidates.extend(Path.home() / root / 'envs/project/bin/python3'
                      for root in ('miniconda3', 'anaconda3', 'miniforge3', 'mambaforge'))
    candidates.append(Path.home() / '.conda/envs/project/bin/python3')
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    raise RuntimeError('找不到 conda project 环境，请指定 python_executable:=/环境路径/bin/python3')


def _check_python_runtime(executable):
    probe = ('import json,sys,cv2,rclpy,cv_bridge,serial,numpy; '
             'print(json.dumps({"python":sys.executable,"opencv":cv2.__version__}))')
    try:
        result = subprocess.run([executable, '-c', probe], check=True,
                                capture_output=True, text=True, timeout=15)
        runtime = json.loads(result.stdout.strip().splitlines()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError) as error:
        details = getattr(error, 'stderr', '') or str(error)
        raise RuntimeError('视觉 Python 环境检查失败: ' + executable + '\n' + details) from error
    if int(runtime['opencv'].split('.')[0]) < 5:
        raise RuntimeError(f"视觉任务需要 OpenCV >= 5.0，当前 {runtime['opencv']}: {executable}")
    return runtime


def _launch_setup(context):
    source_dir = Path(
        LaunchConfiguration('source_dir').perform(context)
    ).expanduser().resolve()
    serial_port = LaunchConfiguration('serial_port').perform(context)
    baud_rate = int(LaunchConfiguration('baud_rate').perform(context))
    camera_index = int(LaunchConfiguration('main_camera_index').perform(context))
    qr_camera_index = int(LaunchConfiguration('qr_camera_index').perform(context))
    use_qr_camera = _as_bool(
        LaunchConfiguration('use_qr_camera').perform(context))
    enable_qr_scan = _as_bool(
        LaunchConfiguration('enable_qr_scan').perform(context))
    task_code = LaunchConfiguration('task_code').perform(context).strip()
    task_code_args = ['-p', f'task_code:={task_code}'] if task_code else []
    ring_defaults = {
        'ring_digit_backend': 'cnn', 'ring_digit_model_dir': '',
        'ring_confirm_readings': 3, 'ring_change_readings': 5,
        'ring_cache_sec': 3.0, 'ring_digit_interval_sec': 0.1,
        'process_3_to_1_dy_mm': 0.0, 'storage_3_to_1_dx_mm': 0.0,
        'shift_ratio': 0.7, 'shift_time_ds': 0, 'shift_equal_spacing_confirmed': False,
    }
    ring_params = {}
    ring_args = []
    for name, default in ring_defaults.items():
        value = LaunchConfiguration(name, default=str(default)).perform(context)
        typed = _as_bool(value) if isinstance(default, bool) else type(default)(value)
        ring_params[name] = typed
        if value:
            ring_args.extend(['-p', f'{name}:={json.dumps(value) if name == "ring_digit_model_dir" else value}'])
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
    skip_qr_wait = _as_bool(LaunchConfiguration('skip_qr_wait').perform(context))

    python_executable = _resolve_python(LaunchConfiguration('python_executable').perform(context))
    runtime = _check_python_runtime(python_executable)
    python_bin = Path(python_executable).parent
    runtime_env = {'PATH': str(python_bin) + os.pathsep + os.environ.get('PATH', '')}
    if (python_bin.parent / 'conda-meta').is_dir():
        runtime_env.update(CONDA_PREFIX=str(python_bin.parent), CONDA_DEFAULT_ENV=python_bin.parent.name)

    package_dir = source_dir / 'agv_vision'
    manual_script = package_dir / 'task_manager_node_manual.py'
    actions = [LogInfo(msg=f"[视觉运行环境] Python: {runtime['python']}, OpenCV: {runtime['opencv']}")]

    if manual_script.is_file():
        pythonpath = str(source_dir)
        if os.environ.get('PYTHONPATH'):
            pythonpath += os.pathsep + os.environ['PYTHONPATH']
        common = {
            'output': 'screen',
            'cwd': str(source_dir),
            'additional_env': {**runtime_env, 'PYTHONPATH': pythonpath},
        }
        actions.extend([
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'serial_bridge_node.py'),
                    '--ros-args',
                    '-p', f'serial_port:={serial_port}',
                    '-p', f'baud_rate:={baud_rate}',
                    '-p', 'auto_connect:=true',
                    *heartbeat_args,
                ],
                **common,
            ),
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'camera_node.py'),
                    '--ros-args',
                    '-p', f'main_camera_index:={camera_index}',
                    '-p', f'qr_camera_index:={qr_camera_index}',
                    '-p', f'use_qr_camera:={str(use_qr_camera).lower()}',
                    '-p', 'frame_width:=640',
                    '-p', 'frame_height:=480',
                ],
                **common,
            ),
            *([ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'qr_scan_node.py'),
                ],
                **common,
            )] if use_qr_camera and enable_qr_scan else []),
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(manual_script),
                    '--ros-args',
                    *task_code_args,
                    *heartbeat_args,
                    *ring_args,
                    '-p', f'enable_qr_scan:={str(enable_qr_scan).lower()}',
                    '-p', f'nav_timeout_sec:={nav_timeout}',
                    '-p', f'skip_qr_wait:={str(skip_qr_wait).lower()}',
                    '-p', f'tested_scripts_dir:={source_dir / "test"}',
                ],
                **common,
            ),
        ])
    else:
        actions.extend([
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='serial_bridge_node',
                name='serial_bridge_node',
                parameters=[{
                    'serial_port': serial_port,
                    'baud_rate': baud_rate,
                    'auto_connect': True,
                    **heartbeat_params,
                }],
                output='screen',
            ),
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='camera_node',
                name='camera_node',
                parameters=[{
                    'main_camera_index': camera_index,
                    'qr_camera_index': qr_camera_index,
                    'use_qr_camera': use_qr_camera,
                    'frame_width': 640,
                    'frame_height': 480,
                }],
                output='screen',
            ),
            *([Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='qr_scan_node',
                name='qr_scan_node',
                output='screen',
            )] if use_qr_camera and enable_qr_scan else []),
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='task_manager_node_manual',
                name='task_manager_node_manual',
                parameters=[{
                    **({'task_code': task_code} if task_code else {}),
                    **ring_params,
                    **heartbeat_params,
                    'enable_qr_scan': enable_qr_scan,
                    'nav_timeout_sec': nav_timeout,
                    'skip_qr_wait': skip_qr_wait,
                }],
                output='screen',
            ),
        ])

    if not Path(serial_port).exists():
        actions.append(LogInfo(
            msg=f'[警告] 串口不存在: {serial_port}，'
                '串口桥会保持 disconnected，等待串口或配置 require_serial_bridge:=false'))
    else:
        actions.append(LogInfo(
            msg=f'[信息] 使用串口: {serial_port}, 波特率: {baud_rate}'))

    return actions


def generate_launch_description():
    default_source = str(Path(__file__).resolve().parents[1])

    return LaunchDescription([
        DeclareLaunchArgument(
            'python_executable', default_value='',
            description='节点 Python 解释器；留空自动选择 conda project 环境（OpenCV >= 5.0）'),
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
            'qr_camera_index', default_value='1',
            description='独立扫码摄像头索引（use_qr_camera:=true 时生效）'),
        DeclareLaunchArgument(
            'use_qr_camera', default_value='false',
            description='是否打开独立扫码摄像头（true=用副相机+qr_scan_node，false=用主相机直接扫码）'),
        DeclareLaunchArgument(
            'enable_qr_scan', default_value='true',
            description='是否在二维码区启用实时扫码（false 时沿用固定 task_code）'),
        DeclareLaunchArgument(
            'task_code', default_value='',
            description='备用/固定任务码；留空使用 task_manager_node_manual.py 中的默认值'),
        DeclareLaunchArgument(
            'nav_timeout_sec', default_value='0.0',
            description='导航等待到位超时（秒，默认 0.0 表示不超时，无限等待手动按键）'),
        DeclareLaunchArgument(
            'skip_qr_wait', default_value='false',
            description='是否直接跳过二维码区阶段直奔原料区'),
        DeclareLaunchArgument(
            'source_dir', default_value=default_source,
            description='agv_vision 源码根目录'),
        DeclareLaunchArgument('ring_digit_backend', default_value='cnn', description='环号识别cnn或ocr'),
        DeclareLaunchArgument('ring_digit_model_dir', default_value='', description='环号模型目录；空为所选后端默认模型'),
        DeclareLaunchArgument('ring_confirm_readings', default_value='3', description='首次编号确认所需独立识别次数'),
        DeclareLaunchArgument('ring_change_readings', default_value='5', description='已确认环号改号所需证据数'),
        DeclareLaunchArgument('ring_cache_sec', default_value='3.0', description='无同号有效证据后的身份缓存秒数'),
        DeclareLaunchArgument('ring_digit_interval_sec', default_value='0.1', description='后台环内ROI识别采样间隔秒数'),
        DeclareLaunchArgument('process_3_to_1_dy_mm', default_value='0.0', description='实测粗加工3到1场地Y位移，0未配置'),
        DeclareLaunchArgument('storage_3_to_1_dx_mm', default_value='0.0', description='实测暂存3到1场地X位移，0未配置'),
        DeclareLaunchArgument('shift_ratio', default_value='0.7', description='环间粗移比例，0到1，不含0'),
        DeclareLaunchArgument('shift_time_ds', default_value='0', description='3到1粗移期望时长，0使用固件默认速度'),
        DeclareLaunchArgument('shift_equal_spacing_confirmed', default_value='false', description='已实测等距，允许相邻工位半距粗移'),
        DeclareLaunchArgument('require_screen_start', default_value='true', description='等待屏幕启动回包45 FF FF 45后放行完整流程'),
        DeclareLaunchArgument('require_mcu_heartbeat', default_value='false', description='可选：额外以0x25限制任务；状态接收始终开启'),
        DeclareLaunchArgument('mcu_heartbeat_timeout_sec', default_value='2.0', description='MCU周期状态有效时限秒数'),
        DeclareLaunchArgument('mcu_ready_confirm_count', default_value='3', description='连续独立READY心跳确认次数'),
        OpaqueFunction(function=_launch_setup),
    ])
