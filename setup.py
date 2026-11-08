from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'agv_vision'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'tested_scripts'), [
            'test/' + name + '.py' for name in (
                'merge_turntable_loop_seq', 'test_ring_place_grab',
                'test_ring_place', 'test_stack_place', 'material_serial',
                'ring_serial_protocol', 'stack_serial_protocol',
                'ring_digit_check',
                'benchmark_ring_identity',
            )
        ]),
        (os.path.join('share', package_name), glob('best.onnx')),
        (os.path.join('share', package_name, 'ring_ocr'), glob('models/ring_ocr/*')),
        (os.path.join('share', package_name, 'ring_digit_cnn_v4'),
         glob('agv_vision/models/ring_digit_cnn_v4/*.onnx') +
         ['agv_vision/models/ring_digit_cnn_v4/manifest.json']),
    ],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='AGV智能搬运视觉系统',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = agv_vision.camera_node:main',
            'qr_scan_node = agv_vision.qr_scan_node:main',
            'ring_detect_node = agv_vision.ring_detect_node:main',
            'vision_display_node = agv_vision.vision_display_node:main',
            'serial_bridge_node = agv_vision.serial_bridge_node:main',
            'task_manager_node = agv_vision.task_manager_node:main',
            'task_manager_node_tested = agv_vision.task_manager_node_tested:main',
            'task_manager_node_manual = agv_vision.task_manager_node_manual:main',
            'ring_process_cached_test = agv_vision.ring_process_task:main',
            # 仿真节点 (无硬件2D仿真, ros2 launch agv_vision sim.launch.py)
            'sim_motion_controller = agv_vision.sim_motion_controller:main',
            'sim_chassis_2d = agv_vision.sim_chassis_2d:main',
            'mock_vision_node = agv_vision.mock_vision_node:main',
            # 底盘单独测试 (ros2 launch agv_vision chassis_test.launch.py)
            'chassis_patrol = agv_vision.chassis_patrol_node:main',
        ],
    },
)
