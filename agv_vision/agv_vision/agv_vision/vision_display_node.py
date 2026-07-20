#!/usr/bin/env python3
"""
可视化节点 - OpenCV窗口实时显示视觉检测结果

订阅各处理节点的图像和状态，叠加显示:
  - 原始/处理后图像
  - 二维码识别状态
  - 圆环检测结果
  - PID状态
  - 系统状态信息
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64MultiArray, Bool
from cv_bridge import CvBridge
import cv2
import threading
import time


class VisionDisplayNode(Node):
    """可视化ROS2节点"""

    def __init__(self):
        super().__init__('vision_display_node')

        # 参数
        self.declare_parameter('window_name', 'AGV Vision')
        self.declare_parameter('show_raw', True)
        self.declare_parameter('show_ring', True)
        self.declare_parameter('show_qr', True)
        self.declare_parameter('fps_display', True)

        self.window_name = self.get_parameter('window_name').value
        self.show_raw = self.get_parameter('show_raw').value
        self.show_ring = self.get_parameter('show_ring').value
        self.show_qr = self.get_parameter('show_qr').value

        # CV Bridge
        self.bridge = CvBridge()

        # 图像缓存
        self._raw_frame = None
        self._ring_frame = None
        self._qr_frame = None

        # 状态缓存
        self._qr_status = 'idle'
        self._ring_status = 'idle'
        self._serial_status = 'disconnected'
        self._pid_output = None
        self._qr_data = ''

        # FPS
        self._frame_count = 0
        self._fps_time = time.time()
        self._fps = 0.0

        # GUI锁
        self._gui_lock = threading.Lock()

        # 订阅原始图像
        if self.show_raw:
            self.sub_raw = self.create_subscription(
                Image, '/camera/image_raw', self.raw_image_callback, 10
            )

        # 订阅圆环检测处理后图像
        if self.show_ring:
            self.sub_ring = self.create_subscription(
                Image, '/ring_detect/processed_image',
                self.ring_image_callback, 10
            )

        # 订阅二维码处理后图像
        if self.show_qr:
            self.sub_qr = self.create_subscription(
                Image, '/qr_scan/processed_image',
                self.qr_image_callback, 10
            )

        # 订阅状态
        self.sub_qr_status = self.create_subscription(
            String, '/qr_scan/status', self.qr_status_callback, 10
        )
        self.sub_ring_status = self.create_subscription(
            String, '/ring_detect/status', self.ring_status_callback, 10
        )
        self.sub_serial_status = self.create_subscription(
            String, '/serial_bridge/status', self.serial_status_callback, 10
        )
        self.sub_pid = self.create_subscription(
            Float64MultiArray, '/ring_detect/pid_output', self.pid_callback, 10
        )
        self.sub_qr_result = self.create_subscription(
            String, '/qr_scan/status', self.qr_result_callback, 10
        )

        # 显示定时器 (30fps)
        self.timer = self.create_timer(1.0 / 30.0, self.display_callback)

        self.get_logger().info(f'可视化节点启动 (窗口: {self.window_name})')

    def raw_image_callback(self, msg):
        try:
            self._raw_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def ring_image_callback(self, msg):
        try:
            self._ring_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def qr_image_callback(self, msg):
        try:
            self._qr_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def qr_status_callback(self, msg):
        self._qr_status = msg.data
        if msg.data.startswith('success:'):
            self._qr_data = msg.data[8:]

    def qr_result_callback(self, msg):
        if msg.data.startswith('success:'):
            self._qr_data = msg.data[8:]

    def ring_status_callback(self, msg):
        self._ring_status = msg.data

    def serial_status_callback(self, msg):
        self._serial_status = msg.data

    def pid_callback(self, msg):
        if len(msg.data) >= 3:
            self._pid_output = {
                'x': msg.data[0],
                'y': msg.data[1],
                'arrived': msg.data[2] > 0.5,
            }

    def display_callback(self):
        """定时刷新显示"""
        with self._gui_lock:
            # 选择要显示的图像
            display_frame = None

            if self._ring_frame is not None:
                display_frame = self._ring_frame.copy()
            elif self._raw_frame is not None:
                display_frame = self._raw_frame.copy()
            elif self._qr_frame is not None:
                display_frame = self._qr_frame.copy()

            if display_frame is None:
                return

            h, w = display_frame.shape[:2]

            # === 叠加状态信息 ===
            # 顶部状态栏背景
            cv2.rectangle(display_frame, (0, 0), (w, 80), (0, 0, 0), -1)

            # FPS
            self._frame_count += 1
            now = time.time()
            if now - self._fps_time >= 1.0:
                self._fps = self._frame_count / (now - self._fps_time)
                self._frame_count = 0
                self._fps_time = now
            cv2.putText(display_frame, f"FPS: {self._fps:.1f}",
                        (w - 120, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

            # 二维码状态
            qr_color = (0, 255, 0) if 'success' in self._qr_status else (255, 255, 255)
            cv2.putText(display_frame, f"QR: {self._qr_status}",
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, qr_color, 1)
            if self._qr_data:
                cv2.putText(display_frame, f"Data: {self._qr_data}",
                            (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, qr_color, 1)

            # 圆环状态
            ring_color = (0, 255, 0) if 'detected' in self._ring_status else (200, 200, 200)
            cv2.putText(display_frame, f"Ring: {self._ring_status}",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.4, ring_color, 1)

            # 串口状态
            serial_color = (0, 255, 0) if self._serial_status == 'connected' else (0, 0, 255)
            cv2.putText(display_frame, f"Serial: {self._serial_status}",
                        (w - 200, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.4, serial_color, 1)

            # PID状态
            if self._pid_output:
                pid_text = f"PID: ({self._pid_output['x']:.1f}, {self._pid_output['y']:.1f})"
                if self._pid_output['arrived']:
                    pid_text += " ARRIVED"
                cv2.putText(display_frame, pid_text,
                            (w - 200, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

            # 显示二维码图像 (如果有，显示在右下角小窗)
            if self._qr_frame is not None and self.show_qr:
                qr_small = cv2.resize(self._qr_frame, (160, 120))
                qr_y = h - 120
                qr_x = w - 160
                if qr_y > 80:
                    display_frame[qr_y:h, qr_x:w] = qr_small
                    cv2.rectangle(display_frame, (qr_x, qr_y), (w, h), (255, 255, 0), 1)
                    cv2.putText(display_frame, "QR Cam",
                                (qr_x + 5, qr_y + 15),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)

            # 显示
            cv2.imshow(self.window_name, display_frame)
            key = cv2.waitKey(1) & 0xFF

            # ESC退出
            if key == 27:
                self.get_logger().info('ESC按下，退出显示')
                raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = VisionDisplayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
