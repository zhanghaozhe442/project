#!/usr/bin/env python3
"""
同心圆环检测节点 - 订阅主摄像头图像，检测地面同心圆环

发布检测结果和圆心偏移量，供STM32进行微调定位。
支持连续检测和单次触发两种模式。
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float64MultiArray
from cv_bridge import CvBridge

from agv_interfaces.msg import RingDetection
from agv_vision.ring_detector import RingDetector
from agv_vision.pid_controller import PIDController


class RingDetectNode(Node):
    """同心圆环检测ROS2节点"""

    def __init__(self):
        super().__init__('ring_detect_node')

        # 参数声明
        self.declare_parameter('center_x', 320)
        self.declare_parameter('center_y', 240)
        self.declare_parameter('min_radius', 20)
        self.declare_parameter('max_radius', 180)
        self.declare_parameter('hough_param1', 100.0)
        self.declare_parameter('hough_param2', 0.85)
        self.declare_parameter('min_dist', 30)
        self.declare_parameter('stability_frames', 8)
        self.declare_parameter('stability_threshold', 5.0)
        self.declare_parameter('color_detect', True)
        self.declare_parameter('pid_enabled', True)
        self.declare_parameter('publish_rate', 30.0)

        # 创建圆环检测器
        ring_config = {
            'center_x': self.get_parameter('center_x').value,
            'center_y': self.get_parameter('center_y').value,
            'min_radius': self.get_parameter('min_radius').value,
            'max_radius': self.get_parameter('max_radius').value,
            'hough_param1': self.get_parameter('hough_param1').value,
            'hough_param2': self.get_parameter('hough_param2').value,
            'min_dist': self.get_parameter('min_dist').value,
            'stability_frames': self.get_parameter('stability_frames').value,
            'stability_threshold': self.get_parameter('stability_threshold').value,
            'color_detect': self.get_parameter('color_detect').value,
        }
        self.ring_detector = RingDetector(ring_config)

        # PID控制器
        self.pid_enabled = self.get_parameter('pid_enabled').value
        self.pid = PIDController()

        # CV Bridge
        self.bridge = CvBridge()

        # 当前帧
        self._current_frame = None

        # 检测使能
        self._detecting = False

        # 订阅
        self.sub_image = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.sub_trigger = self.create_subscription(
            Bool, '/ring_detect/trigger', self.trigger_callback, 10
        )

        # 发布
        self.pub_result = self.create_publisher(
            RingDetection, '/ring_detect/result', 10
        )
        self.pub_offset = self.create_publisher(
            Float64MultiArray, '/ring_detect/offset', 10
        )
        self.pub_pid_output = self.create_publisher(
            Float64MultiArray, '/ring_detect/pid_output', 10
        )
        self.pub_processed_image = self.create_publisher(
            Image, '/ring_detect/processed_image', 10
        )
        self.pub_status = self.create_publisher(
            String, '/ring_detect/status', 10
        )

        self.get_logger().info(
            f'圆环检测节点启动 (准心=({ring_config["center_x"]},{ring_config["center_y"]}), '
            f'半径={ring_config["min_radius"]}-{ring_config["max_radius"]})'
        )

    def trigger_callback(self, msg):
        """接收检测触发信号"""
        self._detecting = msg.data
        if msg.data:
            self.ring_detector.reset_stability()
            self.pid.reset()
            self.get_logger().info('圆环检测已启动')
        else:
            self.get_logger().info('圆环检测已停止')

    def image_callback(self, msg):
        """处理主摄像头图像"""
        if not self._detecting:
            return

        # 转换图像
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'图像转换失败: {e}')
            return

        # 更新准心 (根据实际图像尺寸)
        h, w = frame.shape[:2]
        self.ring_detector.set_center(w // 2, h // 2)

        # 检测圆环
        result = self.ring_detector.process_frame(frame)

        # 构造并发布检测结果消息
        detection = RingDetection()
        detection.header.stamp = self.get_clock().now().to_msg()
        detection.header.frame_id = 'camera_main'
        detection.detected = result['detected']
        detection.center_x = result['center_x']
        detection.center_y = result['center_y']
        detection.radius = result['radius']
        detection.offset_x = result['offset_x']
        detection.offset_y = result['offset_y']
        detection.distance = result['distance']
        detection.ring_count = result['ring_count']
        detection.color = result['color']
        detection.stable = result['stable']

        self.pub_result.publish(detection)

        # 发布偏移量 (供串口节点使用)
        offset_msg = Float64MultiArray()
        offset_msg.data = [result['offset_x'], result['offset_y'], result['distance']]
        self.pub_offset.publish(offset_msg)

        # PID计算
        if self.pid_enabled and result['detected']:
            out_x, out_y, arrived = self.pid.compute(
                result['offset_x'], result['offset_y']
            )
            pid_msg = Float64MultiArray()
            pid_msg.data = [out_x, out_y, 1.0 if arrived else 0.0]
            self.pub_pid_output.publish(pid_msg)

            if arrived:
                self.get_logger().info('圆环定位完成 - 已到位!')
                status = String()
                status.data = 'arrived'
                self.pub_status.publish(status)

        # 绘制叠加图并发布
        self.ring_detector.draw_overlay(frame, result)
        try:
            proc_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            proc_msg.header = msg.header
            self.pub_processed_image.publish(proc_msg)
        except Exception:
            pass

        # 状态
        status = String()
        if result['detected']:
            status.data = (
                f'detected:{result["ring_count"]}rings,'
                f'{result["color"]},d={result["distance"]:.1f},'
                f'stable={result["stable"]}'
            )
        else:
            status.data = 'no_detection'
        self.pub_status.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = RingDetectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
