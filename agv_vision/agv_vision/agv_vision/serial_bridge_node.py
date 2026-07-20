#!/usr/bin/env python3
"""
串口通信桥接节点 - 连接视觉节点与STM32底盘

订阅视觉检测结果，转换为串口指令发送给STM32:
  - /ring_detect/offset → Circle_Centre_Send (微调)
  - /ring_detect/pid_output → CarMove_Rel (PID控制)
  - /serial_bridge/cmd → 通用指令接口

同时提供STM32状态反馈到ROS话题。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray, Bool, Int32MultiArray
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
        self.declare_parameter('send_rate_hz', 50.0)
        self.declare_parameter('use_pid_output', True)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        auto_conn = self.get_parameter('auto_connect').value
        self.send_rate = self.get_parameter('send_rate_hz').value
        self.use_pid = self.get_parameter('use_pid_output').value

        # 串口协议
        self.stm32 = STM32Protocol(port=port, baud=baud)

        # 状态
        self._latest_offset = None
        self._latest_pid = None
        self._last_send_time = 0.0

        # 设置回调
        self.stm32.on_car_reached = self._on_car_reached
        self.stm32.on_rotate_reached = self._on_rotate_reached

        # 订阅
        self.sub_offset = self.create_subscription(
            Float64MultiArray, '/ring_detect/offset', self.offset_callback, 10
        )
        self.sub_pid = self.create_subscription(
            Float64MultiArray, '/ring_detect/pid_output', self.pid_callback, 10
        )
        self.sub_cmd = self.create_subscription(
            String, '/serial_bridge/cmd', self.cmd_callback, 10
        )

        # 发布
        self.pub_status = self.create_publisher(String, '/serial_bridge/status', 10)
        self.pub_car_reached = self.create_publisher(Bool, '/serial_bridge/car_reached', 10)
        self.pub_rotate_reached = self.create_publisher(Bool, '/serial_bridge/rotate_reached', 10)

        # 定时发送
        send_period = 1.0 / self.send_rate
        self.send_timer = self.create_timer(send_period, self.send_timer_callback)

        # 状态发布定时器
        self.status_timer = self.create_timer(0.5, self.status_timer_callback)

        # 自动连接
        if auto_conn:
            self._connect()

        self.get_logger().info(
            f'串口桥接节点启动 (端口={port}, 波特率={baud}, '
            f'发送频率={self.send_rate}Hz)'
        )

    def _connect(self):
        """连接串口"""
        if self.stm32.connect():
            self.get_logger().info(f'串口已连接: {self.stm32.port}')
        else:
            self.get_logger().error(f'串口连接失败: {self.stm32.port}')

    def offset_callback(self, msg):
        """接收圆环偏移数据"""
        if len(msg.data) >= 3:
            self._latest_offset = {
                'offset_x': msg.data[0],
                'offset_y': msg.data[1],
                'distance': msg.data[2],
            }

    def pid_callback(self, msg):
        """接收PID输出"""
        if len(msg.data) >= 3:
            self._latest_pid = {
                'output_x': msg.data[0],
                'output_y': msg.data[1],
                'arrived': msg.data[2] > 0.5,
            }

    def cmd_callback(self, msg):
        """
        通用指令接口 - 通过字符串发送各种指令

        格式:
          "MOVE_ABS x y time" - 绝对移动
          "MOVE_REL x y time" - 相对移动
          "ROTATE angle speed" - 旋转
          "SERVO id angle" - 舵机
          "LED on/off" - LED
          "CLEAR_GYRO" - 清除陀螺仪
          "POS_CALI enable direction" - 位置校准
          "CONNECT" / "DISCONNECT" - 串口连接
        """
        parts = msg.data.strip().split()
        if not parts:
            return

        cmd = parts[0].upper()

        try:
            if cmd == 'MOVE_ABS' and len(parts) >= 4:
                x, y, t = int(parts[1]), int(parts[2]), int(parts[3])
                self.stm32.car_move_abs(x, y, t)
                self.get_logger().info(f'绝对移动: ({x}, {y}) 时间={t}')

            elif cmd == 'MOVE_REL' and len(parts) >= 4:
                x, y, t = int(parts[1]), int(parts[2]), int(parts[3])
                self.stm32.car_move_rel(x, y, t)
                self.get_logger().info(f'相对移动: ({x}, {y}) 时间={t}')

            elif cmd == 'ROTATE' and len(parts) >= 3:
                angle, speed = int(parts[1]), int(parts[2])
                self.stm32.car_rotate(angle, speed)
                self.get_logger().info(f'旋转: {angle}度 速度={speed}')

            elif cmd == 'SERVO' and len(parts) >= 3:
                servo_id, angle = int(parts[1]), float(parts[2])
                self.stm32.servo_move(servo_id, angle)
                self.get_logger().info(f'舵机{servo_id}: {angle}度')

            elif cmd == 'LED':
                state = parts[1].lower() == 'on' if len(parts) > 1 else True
                self.stm32.led_control(state)

            elif cmd == 'CLEAR_GYRO':
                self.stm32.clear_gyro_error()
                self.get_logger().info('清除陀螺仪误差')

            elif cmd == 'POS_CALI' and len(parts) >= 3:
                enable = parts[1].lower() == 'true'
                direction = int(parts[2])
                self.stm32.start_pos_cali(enable, direction)

            elif cmd == 'CIRCLE_CENTRE' and len(parts) >= 3:
                ox, oy = float(parts[1]), float(parts[2])
                self.stm32.circle_centre_send(ox, oy)
                self.get_logger().info(f'发送圆心偏移: ({ox:.1f}, {oy:.1f})')

            elif cmd == 'CONNECT':
                self._connect()

            elif cmd == 'DISCONNECT':
                self.stm32.disconnect()
                self.get_logger().info('串口已断开')

            else:
                self.get_logger().warn(f'未知指令: {msg.data}')

        except (ValueError, IndexError) as e:
            self.get_logger().error(f'指令解析错误: {e}, 原始: {msg.data}')

    def send_timer_callback(self):
        """定时发送圆心偏移数据到STM32"""
        if not self.stm32.is_connected:
            return

        import time
        now = time.time()

        # 使用PID输出 (优先) 或 原始偏移
        if self.use_pid and self._latest_pid:
            if self._latest_pid['arrived']:
                # 已到位，停止发送
                return
            ox = self._latest_pid['output_x']
            oy = self._latest_pid['output_y']
            # PID输出已包含方向，直接缩放为偏移
            self.stm32.circle_centre_send(ox / 100.0, oy / 100.0)
        elif self._latest_offset:
            self.stm32.circle_centre_send(
                self._latest_offset['offset_x'],
                self._latest_offset['offset_y']
            )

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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
