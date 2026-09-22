"""
AGV 2D仿真 Launch (无硬件, 验证状态机与对准流程)

用4个节点替代真实环境的 serial_bridge_node + camera_node + qr_scan_node
+ ring_detect_node, 让 task_manager_node 原封不动地跑完整闭环:

  1. sim_chassis_2d        - 底盘运动学积分 + pygame俯视图 (/cmd_vel -> /sim/odom)
  2. sim_motion_controller - STM32运动层模拟 (MOVE_ABS/MOVE_REL/ROTATE -> cmd_vel,
                             回发 car_reached / rotate_reached)
  3. mock_vision_node      - 合成相机画面 + 扫码 + 圆环偏移 + 塔吊/世界状态
                             (回发 crane_done)
  4. task_manager_node     - 既有状态机, 零改动

接口与真机完全一致: task_manager 只走 /serial_bridge/cmd +
car_reached/rotate_reached/crane_done; /cmd_vel + /sim/odom 是
Gazebo差速驱动插件的标准接口, 将来升级Gazebo时去掉两个pygame/仿真
节点即可, motion controller 可直接复用。

用法:
  ros2 launch agv_vision sim.launch.py
  ros2 launch agv_vision sim.launch.py task_code:=452+321+254+312
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 任务码 (格式: 批次1颜色+批次1位置+批次2颜色+批次2位置)
    arg_task_code = DeclareLaunchArgument(
        'task_code', default_value='452+321+254+312',
        description='仿真任务码 (与比赛二维码格式一致)'
    )

    # 底盘可视化 + 运动学积分 (pygame窗口, 缺pygame时自动降级无窗口)
    sim_chassis = Node(
        package='agv_vision',
        executable='sim_chassis_2d',
        name='sim_chassis_2d',
        output='screen',
    )

    # STM32运动层模拟 (导航/微调/旋转的执行与到位反馈)
    sim_motion = Node(
        package='agv_vision',
        executable='sim_motion_controller',
        name='sim_motion_controller',
        output='screen',
    )

    # 合成视觉 + 扫码 + 圆环偏移 + 塔吊世界状态
    mock_vision = Node(
        package='agv_vision',
        executable='mock_vision_node',
        name='mock_vision_node',
        parameters=[{
            'task_code': LaunchConfiguration('task_code'),
        }],
        output='screen',
    )

    # 任务管理节点 (生产代码零改动, 仅覆盖2个参数适配仿真)
    task_manager = Node(
        package='agv_vision',
        executable='task_manager_node',
        name='task_manager_node',
        parameters=[{
            # 物料检测ROI必须全画幅: 合成投影的目标可能出现在画面
            # 任意高度 (代码默认[0,240,640,240]下半幅会裁掉环区画面)
            'material_roi': [0, 0, 640, 480],
            # 微调超时(兜底安全网): approach死锁已修复, 正常情况视觉微调
            # 约1秒内收敛到环前, 此超时只兜底"环检测数据一直不到"等异常。
            # 仿真取2秒(真机默认30), 兜底场景不必干等
            'fine_tune_timeout_sec': 2.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        arg_task_code,
        sim_chassis,
        sim_motion,
        mock_vision,
        task_manager,
    ])
