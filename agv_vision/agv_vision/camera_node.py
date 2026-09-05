#!/usr/bin/env python3
"""
USB摄像头节点 - 发布图像到ROS话题

支持双摄像头:
  - 主摄像头: /camera/image_raw (用于圆环检测)
  - 扫码摄像头: /camera/qr_image_raw (用于二维码扫描)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
import cv2
from cv_bridge import CvBridge
import threading
import time


class CameraNode(Node):
    """USB摄像头ROS2节点"""

    def __init__(self):
        super().__init__('camera_node')

        # 参数声明
        self.declare_parameter('main_camera_index', 0)
        self.declare_parameter('qr_camera_index', 1)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('use_qr_camera', True)

        # 读取参数
        self.main_idx = self.get_parameter('main_camera_index').value
        self.qr_idx = self.get_parameter('qr_camera_index').value
        self.width = self.get_parameter('frame_width').value
        self.height = self.get_parameter('frame_height').value
        self.fps = self.get_parameter('fps').value
        self.use_qr_cam = self.get_parameter('use_qr_camera').value

        # 发布者
        self.pub_main = self.create_publisher(Image, '/camera/image_raw', 10)
        self.pub_qr = self.create_publisher(Image, '/camera/qr_image_raw', 10)
        self.pub_status = self.create_publisher(Bool, '/camera/status', 10)

        # CV Bridge
        self.bridge = CvBridge()

        # 摄像头对象
        self.cap_main = None
        self.cap_qr = None

        # 定时器
        period = 1.0 / self.fps
        self.timer = self.create_timer(period, self.timer_callback)

        # 线程锁
        self.lock = threading.Lock()

        # 初始化摄像头
        self._init_cameras()

        self.get_logger().info(
            f'摄像头节点启动: 主={self.main_idx}, 扫码={self.qr_idx}, '
            f'分辨率={self.width}x{self.height}, FPS={self.fps}'
        )

    def _init_cameras(self):
        """初始化摄像头"""
        # 主摄像头
        self.cap_main = cv2.VideoCapture(self.main_idx)
        if self.cap_main.isOpened():
            self.cap_main.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap_main.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap_main.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(f'主摄像头已打开 (index={self.main_idx})')
        else:
            self.get_logger().error(f'无法打开主摄像头 (index={self.main_idx})')

        # 扫码摄像头
        if self.use_qr_cam:
            self.cap_qr = cv2.VideoCapture(self.qr_idx)
            if self.cap_qr.isOpened():
                self.cap_qr.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                self.cap_qr.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                self.cap_qr.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self.get_logger().info(f'扫码摄像头已打开 (index={self.qr_idx})')
            else:
                self.get_logger().warn(f'无法打开扫码摄像头 (index={self.qr_idx})')
                self.cap_qr = None

    def timer_callback(self):
        """定时读取并发布图像"""
        status_msg = Bool()
        status_msg.data = False

        with self.lock:
            # 主摄像头
            if self.cap_main and self.cap_main.isOpened():
                ret, frame = self.cap_main.read()
                if ret:
                    msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'camera_main'
                    self.pub_main.publish(msg)
                    status_msg.data = True
                else:
                    self.get_logger().warn('主摄像头读取失败，尝试重连...')
                    self._reconnect_main()

            # 扫码摄像头
            if self.cap_qr and self.cap_qr.isOpened():
                ret_qr, frame_qr = self.cap_qr.read()
                if ret_qr:
                    msg_qr = self.bridge.cv2_to_imgmsg(frame_qr, encoding='bgr8')
                    msg_qr.header.stamp = self.get_clock().now().to_msg()
                    msg_qr.header.frame_id = 'camera_qr'
                    self.pub_qr.publish(msg_qr)
                else:
                    self.get_logger().warn('扫码摄像头读取失败')

        self.pub_status.publish(status_msg)

    def _reconnect_main(self):
        """重连主摄像头"""
        if self.cap_main:
            self.cap_main.release()
        time.sleep(0.5)
        self.cap_main = cv2.VideoCapture(self.main_idx)
        if self.cap_main.isOpened():
            self.cap_main.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap_main.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.get_logger().info('主摄像头重连成功')
        else:
            self.get_logger().error('主摄像头重连失败')

    def destroy_node(self):
        """释放资源"""
        with self.lock:
            if self.cap_main:
                self.cap_main.release()
            if self.cap_qr:
                self.cap_qr.release()
        self.get_logger().info('摄像头已释放')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
