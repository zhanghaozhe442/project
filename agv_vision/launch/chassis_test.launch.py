"""
底盘单独测试 Launch - 不带视觉/二维码/塔吊/任务管理, 只测底盘移动

3个节点:
  1. sim_chassis_2d        - 底盘运动学积分 + pygame俯视图 (/cmd_vel -> /sim/odom)
  2. sim_motion_controller - STM32运动层模拟 (MOVE_ABS -> cmd_vel, 回发car_reached)
  3. chassis_patrol        - 巡检驱动: 依次 MOVE_ABS 0->1->2->3->4, 统计耗时/误差

用法:
  ros2 launch agv_vision chassis_test.launch.py            # 巡1圈
  ros2 launch agv_vision chassis_test.launch.py loops:=3   # 巡3圈
  ros2 launch agv_vision chassis_test.launch.py loops:=0   # 无限循环
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 巡检圈数 (0=无限循环)
    arg_loops = DeclareLaunchArgument(
        'loops', default_value='1',
        description='巡检圈数, 0=无限循环'
    )

    # 底盘可视化 + 运动学积分 (pygame窗口, 缺pygame时自动降级无窗口)
    sim_chassis = Node(
        package='agv_vision',
        executable='sim_chassis_2d',
        name='sim_chassis_2d',
        output='screen',
    )

    # STM32运动层模拟 (导航执行与到位反馈)
    sim_motion = Node(
        package='agv_vision',
        executable='sim_motion_controller',
        name='sim_motion_controller',
        output='screen',
    )

    # 巡检驱动 (按区域0->1->2->3->4顺序导航并统计)
    patrol = Node(
        package='agv_vision',
        executable='chassis_patrol',
        name='chassis_patrol',
        parameters=[{
            'route': [0, 1, 2, 3, 4],
            'loops': LaunchConfiguration('loops'),
        }],
        output='screen',
    )

    return LaunchDescription([
        arg_loops,
        sim_chassis,
        sim_motion,
        patrol,
    ])
