#!/usr/bin/env python3
"""
同心圆环检测节点 - 订阅主摄像头图像，检测地面同心圆环

发布检测结果和圆心偏移量，供STM32进行微调定位。
启动后持续检测。
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float64MultiArray
import cv2
from cv_bridge import CvBridge

from agv_interfaces.msg import RingDetection
from agv_vision.ring_detector import RingDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.detection_filter import DetectionFilter
from agv_vision.material_detector import MaterialSlotTracker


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
        self.declare_parameter('publish_rate', 30.0)

        # 固定ID槽位跟踪参数 (环=物料槽位, 缺失槽填NaN)
        self.declare_parameter('slot_match_dist', 90.0)
        self.declare_parameter('slot_lost_frames', 8)
        self.declare_parameter('slot_ghost_frames', 30)

        # 相机内参参数 (用于像素→mm转换)
        self.declare_parameter('camera_fx', 746.69)
        self.declare_parameter('camera_fy', 748.16)
        self.declare_parameter('camera_cx', 329.57)
        self.declare_parameter('camera_cy', 249.59)
        self.declare_parameter('camera_k1', -0.103)
        self.declare_parameter('camera_k2', 0.165)
        self.declare_parameter('ring_diameter_mm', 50.0)
        self.declare_parameter('filter_alpha', 0.3)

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

        # 坐标转换器 (像素→mm)
        self.converter = CoordConverter(
            fx=self.get_parameter('camera_fx').value,
            fy=self.get_parameter('camera_fy').value,
            cx=self.get_parameter('camera_cx').value,
            cy=self.get_parameter('camera_cy').value,
            dist_coeffs=[
                self.get_parameter('camera_k1').value,
                self.get_parameter('camera_k2').value,
                0.0, 0.0, 0.0
            ],
            ring_diameter_mm=self.get_parameter('ring_diameter_mm').value,
        )

        # 检测滤波器 (平滑抖动)
        filter_alpha = self.get_parameter('filter_alpha').value
        self.det_filter = DetectionFilter(alpha=filter_alpha)

        # 固定ID槽位跟踪器: 给每个检测到的环分配物理环号(1/2/3)
        # 缺失环保留ID记忆, 重现恢复原编号; 3环全见时强制左到右=1,2,3
        self.slot_tracker = MaterialSlotTracker(
            max_id=3,
            match_dist=self.get_parameter('slot_match_dist').value,
            lost_frames=self.get_parameter('slot_lost_frames').value,
            ghost_frames=self.get_parameter('slot_ghost_frames').value,
        )

        # CV Bridge
        self.bridge = CvBridge()

        # 当前帧
        self._current_frame = None

        # 检测使能 (由task_manager按需触发)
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
        self.pub_processed_image = self.create_publisher(
            Image, '/ring_detect/processed_image', 10
        )
        self.pub_status = self.create_publisher(
            String, '/ring_detect/status', 10
        )

        self.get_logger().info(
            f'圆环检测节点启动 (准心=({ring_config["center_x"]},{ring_config["center_y"]}), '
            f'半径={ring_config["min_radius"]}-{ring_config["max_radius"]}, '
            f'输出=mm, fx={self.converter.fx:.1f}, fy={self.converter.fy:.1f})'
        )

    def trigger_callback(self, msg):
        """接收检测触发信号 (task_manager按需开关)"""
        self._detecting = msg.data
        if msg.data:
            self.ring_detector.reset_stability()
            self.det_filter.reset('ring')
            self.slot_tracker.reset()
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
        detection.yaw_angle = result.get('yaw_angle', 0.0)

        self.pub_result.publish(detection)

        # 发布偏移量 (供串口节点和task_manager使用)
        # 格式: [offset_x_mm, offset_y_mm, distance_mm, yaw_angle]
        # 像素偏移通过CoordConverter转为mm, 再经滤波器平滑
        if result['detected']:
            x_mm, y_mm, z_mm = self.converter.ring_offset_to_mm(
                result['offset_x'],
                result['offset_y'],
                result['min_radius'],
            )
            yaw = result.get('yaw_angle', 0.0)

            # 滤波平滑
            filtered = self.det_filter.update('ring', {
                'x': x_mm, 'y': y_mm, 'yaw': yaw
            })

            dist_mm = math.sqrt(filtered['x'] ** 2 + filtered['y'] ** 2)

            offset_data = [
                filtered['x'],
                filtered['y'],
                dist_mm,
                filtered['yaw'],
            ]

            # 槽位跟踪: 提取本帧所有检测到的环中心 → 固定ID跟踪 → 按物理环号填槽位
            # 格式: [..., ring1_x, ring1_y, ring2_x, ring2_y, ring3_x, ring3_y]
            # 槽位1/2/3 = 物理环号(左/中/右), 缺失槽填NaN
            # 例: 1号环被物块遮挡 → [NAN, 2, 3]; 3号环遮挡 → [1, 2, NAN]
            centers = []
            if len(result.get('centers_3', [])) == 3:
                centers = result['centers_3']
            elif len(result.get('centers_2', [])) == 2:
                centers = result['centers_2']
            elif result.get('detected'):
                centers = [(result['center_x'], result['center_y'])]

            dets = [{'cx': float(c[0]), 'cy': float(c[1])} for c in centers]
            tracked = self.slot_tracker.update(dets)
            slot_xy = {t['slot_id']: (t['cx'], t['cy']) for t in tracked}

            for rid in (1, 2, 3):
                if rid in slot_xy:
                    rx_mm, ry_mm, _ = self.converter.ring_offset_to_mm(
                        slot_xy[rid][0] - self.ring_detector.center_x,
                        slot_xy[rid][1] - self.ring_detector.center_y,
                        result['min_radius'],
                    )
                    offset_data.extend([rx_mm, ry_mm])
                else:
                    offset_data.extend([float('nan'), float('nan')])

            # stable: 1=当前可见环组位置稳定N帧(不要求3环), 0=未稳定
            # 追加到消息末尾, index 10 (消息长度恒为11)
            ring_stable = 1.0 if result['stable'] else 0.0
            offset_data.append(ring_stable)

            offset_msg = Float64MultiArray()
            offset_msg.data = offset_data
            self.pub_offset.publish(offset_msg)
        else:
            # 未检测到: 发布NaN表示无有效数据, 重置滤波器
            # 消息格式与detected分支对齐: 4个NaN + 6个环槽NaN + stable=0
            self.det_filter.reset('ring')
            offset_msg = Float64MultiArray()
            offset_msg.data = [
                float('nan'), float('nan'), float('nan'), float('nan'),
                float('nan'), float('nan'), float('nan'), float('nan'),
                float('nan'), float('nan'), 0.0,
            ]
            self.pub_offset.publish(offset_msg)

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
            if result.get('yaw_angle', 0.0) != 0.0:
                status.data += f',angle={result["yaw_angle"]:.2f}'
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
