#!/usr/bin/env python3
"""
串口通信桥接节点 - 连接视觉节点与STM32底盘

订阅视觉检测结果，转换为串口指令发送给STM32:
  - /serial_bridge/cmd → 通用指令接口 (含RAWDATA平面坐标和转盘索引)

同时提供STM32状态反馈到ROS话题。

CIRCLE_CENTRE由task_manager在微调阶段显式发送，本节点不自动发送。
"""

import sys
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image

from agv_vision.serial_protocol import STM32Protocol


class SerialBridgeNode(Node):
    """STM32串口桥接ROS2节点"""

    def __init__(self):
        super().__init__('serial_bridge_node')

        # 参数
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('auto_connect', True)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        auto_conn = self.get_parameter('auto_connect').value

        # 串口协议
        self.stm32 = STM32Protocol(port=port, baud=baud)

        # 设置回调
        self.stm32.on_car_reached = self._on_car_reached
        self.stm32.on_rotate_reached = self._on_rotate_reached
        self.stm32.on_crane_done = self._on_crane_done

        # 订阅
        self.sub_cmd = self.create_subscription(
            String, '/serial_bridge/cmd', self.cmd_callback, 10
        )

        # 发布
        self.pub_status = self.create_publisher(String, '/serial_bridge/status', 10)
        self.pub_car_reached = self.create_publisher(Bool, '/serial_bridge/car_reached', 10)
        self.pub_rotate_reached = self.create_publisher(Bool, '/serial_bridge/rotate_reached', 10)
        self.pub_crane_done = self.create_publisher(Bool, '/serial_bridge/crane_done', 10)

        # 状态发布定时器
        self.status_timer = self.create_timer(0.5, self.status_timer_callback)

        # 自动连接
        if auto_conn:
            self._connect()

        self.get_logger().info(
            f'串口桥接节点启动 (端口={port}, 波特率={baud})'
        )

    def _connect(self):
        """连接串口"""
        if self.stm32.connect():
            self.get_logger().info(f'串口已连接: {self.stm32.port}')
        else:
            self.get_logger().error(f'串口连接失败: {self.stm32.port}')

    def cmd_callback(self, msg):
        """
        通用指令接口 - 通过字符串发送各种指令

        格式:
          "MOVE_ABS zone_id" - 导航到区域0..4，载荷其余五字节补0
          "MOVE_REL x y time" - 相对移动
          "ROTATE angle speed" - 旋转
          "LED on/off" - LED
          "CLEAR_GYRO" - 清除陀螺仪
          "POS_CALI enable direction" - 位置校准
          "RAWDATA x y [target_index [yaw]]" - 平面坐标/转盘索引，未配置填0
          "CRANE_EXECUTE action [slot]" - 抓取/放置及可选车上槽号
          "CONNECT" / "DISCONNECT" - 串口连接
          "CIRCLE_CENTRE ox oy [ring_id [yaw]]" - 偏移mm、物理环号、偏航角度
        """
        parts = msg.data.strip().split()
        if not parts:
            return

        cmd = parts[0].upper()
        expected = {
            'MOVE_ABS': (2,), 'MOVE_REL': (4,), 'ROTATE': (3,),
            'SELECT_RING': (2,), 'LED': (1, 2), 'CLEAR_GYRO': (1,),
            'POS_CALI': (3,), 'CIRCLE_CENTRE': (3, 4, 5), 'RAWDATA': (3, 4, 5),
            'CRANE_EXECUTE': (2, 3), 'QRCODE': (2,), 'CONNECT': (1,), 'DISCONNECT': (1,),
        }
        if cmd not in expected:
            self.get_logger().warn(f'未知指令: {msg.data}')
            return
        if len(parts) not in expected[cmd]:
            self.get_logger().error(f'指令参数数量错误: {msg.data}')
            return

        try:
            if cmd == 'MOVE_ABS' and len(parts) >= 2:
                zone_id = int(parts[1])
                self.stm32.car_move_to_zone(zone_id)
                self.get_logger().info(f'导航到区域: {zone_id}')

            elif cmd == 'MOVE_REL' and len(parts) >= 4:
                x, y, t = int(parts[1]), int(parts[2]), int(parts[3])
                self.stm32.car_move_rel(x, y, t)
                self.get_logger().info(f'相对移动: ({x}, {y}) 时间={t}')

            elif cmd == 'ROTATE' and len(parts) >= 3:
                angle, speed = int(parts[1]), int(parts[2])
                self.stm32.car_rotate(angle, speed)
                self.get_logger().info(f'旋转: {angle}度 速度={speed}')

            # elif cmd == 'SERVO' and len(parts) >= 3:
            #     servo_id, angle = int(parts[1]), float(parts[2])
            #     self.stm32.servo_move(servo_id, angle)
            #     self.get_logger().info(f'舵机{servo_id}: {angle}度')

            elif cmd == 'SELECT_RING' and len(parts) >= 2:
                ring_pos = int(parts[1])
                self.stm32.select_ring(ring_pos)
                self.get_logger().info(f'选择环位: {ring_pos}')

            elif cmd == 'LED':
                if len(parts) > 1 and parts[1].lower() not in ('on', 'off'):
                    raise ValueError('LED expects on/off')
                state = parts[1].lower() == 'on' if len(parts) > 1 else True
                self.stm32.led_control(state)

            elif cmd == 'CLEAR_GYRO':
                self.stm32.clear_gyro_error()
                self.get_logger().info('清除陀螺仪误差')

            elif cmd == 'POS_CALI' and len(parts) >= 3:
                if parts[1].lower() not in ('true', 'false'):
                    raise ValueError('POS_CALI expects true/false')
                enable = parts[1].lower() == 'true'
                direction = int(parts[2])
                self.stm32.start_pos_cali(enable, direction)

            elif cmd == 'CIRCLE_CENTRE' and len(parts) >= 3:
                ox, oy = float(parts[1]), float(parts[2])
                ring_id = int(parts[3]) if len(parts) >= 4 else 0
                yaw = float(parts[4]) if len(parts) >= 5 else 0.0
                self.stm32.circle_centre_send(ox, oy, ring_id, yaw_angle=yaw)
                self.get_logger().info(
                    f'发送圆心偏移(mm): ({ox:.1f}, {oy:.1f}) '
                    f'环={ring_id} yaw={yaw}deg'
                )

            elif cmd == 'RAWDATA' and len(parts) >= 3:
                x, y = int(float(parts[1])), int(float(parts[2]))
                target_index = int(parts[3]) if len(parts) >= 4 else 0
                yaw = float(parts[4]) if len(parts) >= 5 else 0.0
                self.stm32.rawdata_send(x, y, target_index=target_index, yaw_angle=yaw)
                self.get_logger().info(f'发送RAWDATA XY(mm): ({x}, {y}) target_index={target_index} yaw={yaw}deg')

            elif cmd == 'CRANE_EXECUTE' and len(parts) >= 2:
                action = int(parts[1])
                slot = int(parts[2]) if len(parts) == 3 else 0
                self.stm32.crane_execute(action, slot=slot)
                self.get_logger().info(f'触发塔吊动作: {"放置" if action == 0 else "抓取"}')

            elif cmd == 'QRCODE' and len(parts) >= 2:
                qr_text = parts[1]
                self.stm32.send_qrcode(qr_text)
                self.get_logger().info(f'发送二维码任务码: {qr_text}')

            elif cmd == 'CONNECT':
                self._connect()

            elif cmd == 'DISCONNECT':
                self.stm32.disconnect()
                self.get_logger().info('串口已断开')

            else:
                self.get_logger().warn(f'未知指令: {msg.data}')

        except (ValueError, IndexError, OverflowError) as e:
            self.get_logger().error(f'指令解析错误: {e}, 原始: {msg.data}')

    def status_timer_callback(self):
        """定时发布串口状态"""
        status = String()
        status.data = 'connected' if self.stm32.is_connected else 'disconnected'
        self.pub_status.publish(status)

    def _on_car_reached(self):
        """车体移动到位回调"""
        self.get_logger().info('车体移动到位!')
        msg = Bool()
        msg.data = True
        self.pub_car_reached.publish(msg)

    def _on_rotate_reached(self):
        """车体旋转到位回调"""
        self.get_logger().info('车体旋转到位!')
        msg = Bool()
        msg.data = True
        self.pub_rotate_reached.publish(msg)

    def _on_crane_done(self):
        """塔吊抓取/放置完毕回调"""
        self.get_logger().info('塔吊动作完毕!')
        msg = Bool()
        msg.data = True
        self.pub_crane_done.publish(msg)

    def destroy_node(self):
        self.stm32.disconnect()
        self.get_logger().info('串口已断开')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
