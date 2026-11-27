#!/usr/bin/env python3
"""
二维码扫描节点 - 订阅扫码摄像头图像，识别二维码

支持移动中扫码，通过话题触发扫码流程:
  /qr_scan/trigger (std_msgs/Bool) → 启动扫码
  /qr_scan/result (agv_interfaces/QRResult) → 发布识别结果
"""

import sys
import time
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
import cv2
from agv_vision.image_bridge import ImageBridge

from agv_interfaces.msg import QRResult
from agv_vision.qr_detector import QRDetector


class QRScanNode(Node):
    """二维码扫描ROS2节点"""

    def __init__(self):
        super().__init__('qr_scan_node')

        # 参数
        self.declare_parameter('timeout_sec', 6.0)
        self.declare_parameter('min_consecutive', 2)
        self.declare_parameter('auto_scan', False)

        timeout = self.get_parameter('timeout_sec').value
        min_conf = self.get_parameter('min_consecutive').value
        self.auto_scan = self.get_parameter('auto_scan').value

        # QR检测器
        self.detector = QRDetector(
            timeout_sec=timeout,
            min_consecutive=min_conf
        )

        # CV Bridge
        self.bridge = ImageBridge()

        # 订阅
        self.sub_image = self.create_subscription(
            Image, '/camera/qr_image_raw', self.image_callback, 10
        )
        self.sub_trigger = self.create_subscription(
            Bool, '/qr_scan/trigger', self.trigger_callback, 10
        )

        # 发布
        self.pub_result = self.create_publisher(QRResult, '/qr_scan/result', 10)
        self.pub_status = self.create_publisher(String, '/qr_scan/status', 10)
        self.pub_processed_image = self.create_publisher(
            Image, '/qr_scan/processed_image', 10
        )

        # 如果自动扫码模式，立即开始
        self._done = False
        self._pending_result = None
        self._pending_since = 0.0
        self._republish_timer = self.create_timer(0.3, self._republish_pending_result)
        if self.auto_scan:
            self.detector.start_scan()
            self.get_logger().info('自动扫码模式: 已开始扫码')

        self.get_logger().info(
            f'二维码扫描节点启动 (超时={timeout}s, 确认次数={min_conf})'
        )

    def _release(self, reason):
        if self._done:
            return
        self._done = True
        self._pending_result = None
        self.detector.stop_scan()
        self.get_logger().info(reason)

    def _republish_pending_result(self):
        if self._done or self._pending_result is None:
            return
        self._pending_result.header.stamp = self.get_clock().now().to_msg()
        self.pub_result.publish(self._pending_result)
        if time.monotonic() - self._pending_since >= 5.0:
            self._release('二维码结果已持续发送5s，释放扫码进程')

    def trigger_callback(self, msg):
        """接收扫码触发/释放信号"""
        if self._done:
            return
        if msg.data:
            if self._pending_result is not None:
                self._pending_result.header.stamp = self.get_clock().now().to_msg()
                self.pub_result.publish(self._pending_result)
                self.get_logger().info('收到重触发信号，补发已识别的二维码结果')
                return
            self.detector.start_scan()
            self.get_logger().info('收到扫码触发信号，开始识别...')
            status = String()
            status.data = 'scanning'
            self.pub_status.publish(status)
        else:
            self._release('收到扫码完成/释放信号，退出扫码进程')

    def image_callback(self, msg):
        """处理扫码摄像头图像"""
        if self._done or not self.detector.is_scanning:
            return

        # 转换图像
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'图像转换失败: {e}')
            return

        # 检测二维码
        success, data = self.detector.process_frame(frame)

        # 发布处理后的图像(可选，用于调试)
        try:
            proc_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            proc_msg.header = msg.header
            self.pub_processed_image.publish(proc_msg)
        except Exception:
            pass

        # 超时处理
        if self.detector.is_timeout:
            self.get_logger().warn('二维码扫描超时')
            status = String()
            status.data = 'timeout'
            self.pub_status.publish(status)
            return

        # 发布状态
        status = String()
        if self.detector.is_scanning:
            status.data = 'scanning'
        self.pub_status.publish(status)

        # 成功识别
        if success and data:
            self.get_logger().info(f'二维码识别成功: {data}')

            result = QRResult()
            result.header.stamp = self.get_clock().now().to_msg()
            result.header.frame_id = 'camera_qr'
            result.detected = True
            result.data = data

            # 解析任务码
            parsed = QRDetector.parse_qr_data(data)
            if parsed and parsed.get('parse_ok'):
                result.parse_ok = True
                result.batch1_colors = parsed['batch1_colors']
                result.batch1_positions = parsed['batch1_positions']
                result.batch2_colors = parsed['batch2_colors']
                result.batch2_positions = parsed['batch2_positions']
                self.get_logger().info(
                    f'任务码解析: 批次1颜色={parsed["batch1_colors"]} '
                    f'位置={parsed["batch1_positions"]}, '
                    f'批次2颜色={parsed["batch2_colors"]} '
                    f'位置={parsed["batch2_positions"]}'
                )
            else:
                result.parse_ok = False
                self.get_logger().warn(f'任务码解析失败: {data}')

            result.confidence = 1.0
            self.pub_result.publish(result)

            status = String()
            status.data = f'success:{data}' if result.parse_ok else f'invalid_task:{data}'
            self.pub_status.publish(status)

            if result.parse_ok:
                self._pending_result = result
                self._pending_since = time.monotonic()
                self.detector.stop_scan()
                self.get_logger().info('二维码结果已发布，等待任务节点确认释放')


def main(args=None):
    rclpy.init(args=args)
    node = QRScanNode()
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
