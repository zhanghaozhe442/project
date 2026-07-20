#!/usr/bin/env python3
"""
任务管理节点 - 编排整个搬运流程

状态机:
  IDLE → 等待二维码结果
  QR_RECEIVED → 解析任务码，确定搬运计划
  WAIT_TURNTABLE → 等转盘停稳
  FIND_MATERIAL → 在停稳的转盘上找目标颜色物料
  APPROACH → 发送偏移给STM32微调对准物料
  GRAB → 发送抓取指令
  NEXT_MATERIAL → 下一个物料 (回到 WAIT_TURNTABLE)
  BATCH_DONE → 本批次完成，切换到第二批
  ALL_DONE → 全部完成

订阅:
  /camera/image_raw - 主摄像头
  /qr_scan/result - 二维码结果

发布:
  /task/status - 任务状态文本
  /task/target_material - 当前目标物料信息
  /serial_bridge/cmd - 串口指令 (发给STM32)
  /material_detect/processed_image - 物料检测叠加图
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64MultiArray
from cv_bridge import CvBridge

from agv_interfaces.msg import QRResult
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.qr_detector import QRDetector


# 任务状态枚举
STATE_IDLE = 'idle'
STATE_QR_RECEIVED = 'qr_received'
STATE_WAIT_TURNTABLE = 'wait_turntable'
STATE_FIND_MATERIAL = 'find_material'
STATE_APPROACH = 'approach'
STATE_GRAB = 'grab'
STATE_NEXT_MATERIAL = 'next_material'
STATE_BATCH_DONE = 'batch_done'
STATE_ALL_DONE = 'all_done'


class TaskManagerNode(Node):
    """搬运任务管理节点"""

    def __init__(self):
        super().__init__('task_manager_node')

        # 参数
        self.declare_parameter('approach_threshold', 8.0)
        self.declare_parameter('approach_confirm_frames', 5)
        self.declare_parameter('grab_delay_sec', 0.5)
        self.declare_parameter('material_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_stable_frames', 10)
        self.declare_parameter('turntable_settle_delay', 0.3)
        self.declare_parameter('min_material_area', 800)

        self.approach_threshold = self.get_parameter('approach_threshold').value
        self.approach_confirm_frames = self.get_parameter('approach_confirm_frames').value
        self.grab_delay = self.get_parameter('grab_delay_sec').value
        mat_roi = self.get_parameter('material_roi').value
        tt_roi = self.get_parameter('turntable_roi').value

        # 模块初始化
        self.material_detector = MaterialDetector({
            'center_x': 320,
            'center_y': 240,
            'roi': mat_roi if len(mat_roi) == 4 else None,
            'min_area': self.get_parameter('min_material_area').value,
        })

        self.turntable_monitor = TurntableMonitor({
            'stable_frames_required': self.get_parameter('turntable_stable_frames').value,
            'settle_delay': self.get_parameter('turntable_settle_delay').value,
            'roi': tt_roi if len(tt_roi) == 4 else None,
        })

        # CV Bridge
        self.bridge = CvBridge()

        # === 任务状态 ===
        self.state = STATE_IDLE
        self.qr_data = None           # 解析后的任务码
        self.task_plan = None         # 搬运计划
        self.current_batch = 1        # 当前批次 (1 或 2)
        self.current_material_idx = 0 # 当前要抓第几个物料 (0,1,2)
        self.target_color_id = 0      # 当前目标颜色编号
        self.approach_count = 0       # 对准确认计数
        self.grab_time = 0.0          # 抓取时间戳

        # 当前帧
        self._current_frame = None

        # === 订阅 ===
        self.sub_image = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.sub_qr = self.create_subscription(
            QRResult, '/qr_scan/result', self.qr_result_callback, 10
        )

        # === 发布 ===
        self.pub_status = self.create_publisher(String, '/task/status', 10)
        self.pub_target = self.create_publisher(
            Float64MultiArray, '/task/target_material', 10
        )
        self.pub_serial_cmd = self.create_publisher(
            String, '/serial_bridge/cmd', 10
        )
        self.pub_processed = self.create_publisher(
            Image, '/material_detect/processed_image', 10
        )

        # 状态机定时器 (30Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.state_machine_tick)

        self.get_logger().info('任务管理节点启动，等待二维码...')

    # ==================== 回调 ====================

    def qr_result_callback(self, msg):
        """接收二维码扫描结果"""
        if self.state != STATE_IDLE:
            return

        if not msg.detected:
            return

        self.get_logger().info(f'收到二维码结果: {msg.data}')

        # 用QRDetector的静态方法解析
        parsed = QRDetector.parse_qr_data(msg.data)
        if not parsed or not parsed.get('parse_ok'):
            self.get_logger().warn(f'任务码解析失败: {msg.data}')
            self._publish_status(f'qr_parse_failed:{msg.data}')
            return

        self.qr_data = parsed
        self.state = STATE_QR_RECEIVED
        self.get_logger().info(
            f'任务码解析成功: '
            f'批次1颜色={parsed["batch1_colors"]} 位置={parsed["batch1_positions"]}, '
            f'批次2颜色={parsed["batch2_colors"]} 位置={parsed["batch2_positions"]}'
        )

    def image_callback(self, msg):
        """接收摄像头图像"""
        try:
            self._current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    # ==================== 状态机 ====================

    def state_machine_tick(self):
        """状态机主循环 (30Hz)"""
        if self.state == STATE_IDLE:
            self._state_idle()
        elif self.state == STATE_QR_RECEIVED:
            self._state_qr_received()
        elif self.state == STATE_WAIT_TURNTABLE:
            self._state_wait_turntable()
        elif self.state == STATE_FIND_MATERIAL:
            self._state_find_material()
        elif self.state == STATE_APPROACH:
            self._state_approach()
        elif self.state == STATE_GRAB:
            self._state_grab()
        elif self.state == STATE_NEXT_MATERIAL:
            self._state_next_material()
        elif self.state == STATE_BATCH_DONE:
            self._state_batch_done()
        elif self.state == STATE_ALL_DONE:
            self._state_all_done()

    def _state_idle(self):
        """等待二维码"""
        self._publish_status('idle: waiting for QR code')

    def _state_qr_received(self):
        """解析任务码，生成搬运计划"""
        d = self.qr_data

        # 搬运计划:
        # batch[i] = [(颜色编号, 放置位置), ...] 按顺序
        batch1 = list(zip(d['batch1_colors'], d['batch1_positions']))
        batch2 = list(zip(d['batch2_colors'], d['batch2_positions']))

        self.task_plan = {
            'batch1': batch1,
            'batch2': batch2,
        }

        self.current_batch = 1
        self.current_material_idx = 0

        color_name = COLOR_NAMES.get(batch1[0][0], '?')
        self.get_logger().info(
            f'搬运计划 - 批次1: {batch1}, 批次2: {batch2}'
        )
        self.get_logger().info(
            f'开始批次1: 第{self.current_material_idx+1}个物料, '
            f'目标颜色={color_name}({batch1[0][0]})'
        )

        # 设置第一个目标
        self.target_color_id = batch1[0][0]

        # 重置转盘监控，开始等转盘停
        self.turntable_monitor.reset()
        self.state = STATE_WAIT_TURNTABLE

    def _state_wait_turntable(self):
        """等待转盘停稳"""
        if self._current_frame is None:
            return

        # 更新转盘监控
        settled = self.turntable_monitor.update(self._current_frame)

        # 发布调试图像
        display = self._current_frame.copy()
        self.turntable_monitor.draw_overlay(display)

        batch_key = f'batch{self.current_batch}'
        plan = self.task_plan[batch_key][self.current_material_idx]
        target_name = COLOR_NAMES.get(plan[0], '?')
        cv2.putText(display,
                     f"Target: {target_name}({plan[0]}) "
                     f"[Batch{self.current_batch} #{self.current_material_idx+1}]",
                     (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        self._publish_image(display)
        self._publish_status(
            f'wait_turntable: motion={self.turntable_monitor.motion_ratio:.3f}'
        )

        if settled:
            self.get_logger().info('转盘已停稳，开始查找物料')
            self.state = STATE_FIND_MATERIAL
            self.approach_count = 0

    def _state_find_material(self):
        """在停稳的转盘上查找目标颜色物料"""
        if self._current_frame is None:
            return

        frame = self._current_frame
        batch_key = f'batch{self.current_batch}'
        target_color = self.task_plan[batch_key][self.current_material_idx][0]
        self.target_color_id = target_color

        # 检测所有物料
        materials = self.material_detector.detect_all(frame)
        target = self.material_detector.find_target(frame, target_color)

        # 绘制
        display = frame.copy()
        self.material_detector.draw_overlay(display, materials, target_color)
        self.turntable_monitor.draw_overlay(display)

        if target:
            self.get_logger().info(
                f'找到目标物料: {target["color_name"]}({target["color_id"]}) '
                f'位置=({target["cx"]},{target["cy"]}) '
                f'偏移=({target["offset_x"]:.1f},{target["offset_y"]:.1f})'
            )
            self.state = STATE_APPROACH
            self.approach_count = 0
        else:
            target_name = COLOR_NAMES.get(target_color, '?')
            self._publish_status(
                f'find_material: looking for {target_name}({target_color}), not found'
            )
            cv2.putText(display, f"Looking for {target_name}...", (10, 75),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        self._publish_image(display)

    def _state_approach(self):
        """微调对准目标物料 - 发送偏移给STM32"""
        if self._current_frame is None:
            return

        frame = self._current_frame
        target = self.material_detector.find_target(frame, self.target_color_id)

        # 绘制
        materials = self.material_detector.detect_all(frame)
        display = frame.copy()
        self.material_detector.draw_overlay(display, materials, self.target_color_id)

        if target is None:
            # 目标丢失，重新查找
            self.get_logger().warn('目标物料丢失，重新查找')
            self.state = STATE_FIND_MATERIAL
            self._publish_image(display)
            return

        offset_x = target['offset_x']
        offset_y = target['offset_y']
        distance = target['distance']

        # 发送偏移给STM32
        cmd = String()
        cmd.data = f'CIRCLE_CENTRE {offset_x:.1f} {offset_y:.1f}'
        self.pub_serial_cmd.publish(cmd)

        # 发布目标信息
        target_msg = Float64MultiArray()
        target_msg.data = [
            float(target['cx']), float(target['cy']),
            offset_x, offset_y, distance,
            float(self.target_color_id),
        ]
        self.pub_target.publish(target_msg)

        # 判断是否对准
        if distance < self.approach_threshold:
            self.approach_count += 1
            cv2.putText(display, f"ALIGNED ({self.approach_count}/{self.approach_confirm_frames})",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            self.approach_count = 0
            cv2.putText(display, f"Approaching d={distance:.1f}",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        self._publish_image(display)
        self._publish_status(
            f'approach: d={distance:.1f}, count={self.approach_count}'
        )

        # 连续N帧都对准 → 抓取
        if self.approach_count >= self.approach_confirm_frames:
            self.get_logger().info('物料已对准，发送抓取指令')
            self.state = STATE_GRAB
            import time
            self.grab_time = time.time()

    def _state_grab(self):
        """发送抓取指令给STM32"""
        # 发抓取指令 (这里用 SERVO 指令关闭夹爪)
        # 具体舵机角度需要根据你的硬件调整
        cmd = String()
        cmd.data = 'SERVO 1 255.0'  # 夹爪微合 (参考值)
        self.pub_serial_cmd.publish(cmd)

        import time
        if time.time() - self.grab_time >= self.grab_delay:
            # 抓取完成，关闭夹爪
            cmd2 = String()
            cmd2.data = 'SERVO 1 263.0'  # 夹爪全合 (参考值)
            self.pub_serial_cmd.publish(cmd2)

            self.get_logger().info('抓取完成')
            self.state = STATE_NEXT_MATERIAL

        self._publish_status('grab: closing gripper')

    def _state_next_material(self):
        """切换到下一个物料"""
        self.current_material_idx += 1
        batch_key = f'batch{self.current_batch}'
        batch_plan = self.task_plan[batch_key]

        if self.current_material_idx >= len(batch_plan):
            # 本批次完成
            self.get_logger().info(f'批次{self.current_batch}全部完成')
            self.state = STATE_BATCH_DONE
        else:
            # 还有物料，继续下一轮
            target_color = batch_plan[self.current_material_idx][0]
            target_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'下一个物料: 第{self.current_material_idx+1}个, '
                f'颜色={target_name}({target_color})'
            )
            self.target_color_id = target_color
            self.turntable_monitor.reset()
            self.approach_count = 0
            self.state = STATE_WAIT_TURNTABLE

    def _state_batch_done(self):
        """批次完成"""
        if self.current_batch == 1:
            # 切换到第二批
            self.get_logger().info('切换到批次2')
            self.current_batch = 2
            self.current_material_idx = 0
            batch2 = self.task_plan['batch2']
            target_color = batch2[0][0]
            target_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'批次2开始: 第1个物料, 颜色={target_name}({target_color})'
            )
            self.target_color_id = target_color
            self.turntable_monitor.reset()
            self.approach_count = 0
            self.state = STATE_WAIT_TURNTABLE
        else:
            self.state = STATE_ALL_DONE

    def _state_all_done(self):
        """全部完成"""
        self._publish_status('ALL_DONE: all materials picked')
        # 不做任何事，等待下一轮

    # ==================== 工具函数 ====================

    def _publish_status(self, text):
        """发布状态文本"""
        msg = String()
        msg.data = text
        self.pub_status.publish(msg)

    def _publish_image(self, frame):
        """发布处理后图像"""
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            self.pub_processed.publish(msg)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
