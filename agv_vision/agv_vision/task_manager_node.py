#!/usr/bin/env python3
"""
任务管理节点 - 编排整个搬运比赛流程

完整比赛流程 (对应状态机):

  阶段1 - 扫码:
    IDLE → QR_RECEIVED

  阶段2 - 第一批次从转盘抓取 (3个物料):
    BATCH1_WAIT_TURNTABLE → BATCH1_SEARCH → BATCH1_APPROACH → BATCH1_GRAB
    → BATCH1_NEXT (循环, 直到3个全抓完)

  阶段3 - 前往粗加工区放置:
    GOTO_PROCESS_1 → PLACE_APPROACH_1 → PLACE_DO_1 → PLACE_NEXT_1 (循环3个位置)

  阶段4 - 回到圆环区取回物料:
    GOTO_PICK_RINGS → PICK_RINGS

  阶段5 - 前往暂存区:
    GOTO_REPOSITORY_1

  阶段6 - 第二批次从转盘抓取:
    BATCH2_WAIT_TURNTABLE → BATCH2_SEARCH → BATCH2_APPROACH → BATCH2_GRAB
    → BATCH2_NEXT (循环)

  阶段7 - 前往粗加工区放置:
    GOTO_PROCESS_2 → PLACE_APPROACH_2 → PLACE_DO_2 → PLACE_NEXT_2

  阶段8 - 前往暂存区:
    GOTO_REPOSITORY_2

  阶段9 - 码垛 (同色叠放):
    STACK

  阶段10 - 回到起点:
    GOTO_START → ALL_DONE

订阅:
  /camera/image_raw          - 主摄像头
  /qr_scan/result            - 二维码结果
  /serial_bridge/car_reached - STM32移动到位反馈

发布:
  /task/status                - 任务状态文本
  /task/target_material       - 当前目标物料信息
  /serial_bridge/cmd          - 串口指令 (发给STM32)
  /material_detect/processed_image - 物料检测叠加图
"""

import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64MultiArray, Bool
from cv_bridge import CvBridge

from agv_interfaces.msg import QRResult
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.qr_detector import QRDetector


# ==================== 状态常量 ====================

# --- 阶段1: 扫码 ---
STATE_IDLE = 'idle'
STATE_QR_RECEIVED = 'qr_received'

# --- 阶段2: 第一批次 - 从转盘抓取 ---
STATE_B1_WAIT_TT = 'b1_wait_turntable'      # 等转盘停稳
STATE_B1_SEARCH = 'b1_search'                # 查找目标颜色物料
STATE_B1_APPROACH = 'b1_approach'            # 微调对准
STATE_B1_GRAB = 'b1_grab'                    # 抓取
STATE_B1_NEXT = 'b1_next'                    # 切换到下一个物料

# --- 阶段3: 第一批次 - 前往粗加工区放置 ---
STATE_GOTO_PROC1 = 'goto_process_1'          # 导航到粗加工区
STATE_P1_APPROACH = 'place1_approach'        # 对准放置位置 (圆环微调)
STATE_P1_DO = 'place1_do'                    # 执行放置
STATE_P1_NEXT = 'place1_next'                # 切换到下一个位置

# --- 阶段4: 回到圆环区取回物料 ---
STATE_GOTO_PICK = 'goto_pick_rings'          # 导航到圆环区
STATE_PICK_RINGS = 'pick_rings'              # 取回三个物块

# --- 阶段5: 前往暂存区 ---
STATE_GOTO_REPO1 = 'goto_repository_1'

# --- 阶段6: 第二批次 - 从转盘抓取 ---
STATE_B2_WAIT_TT = 'b2_wait_turntable'
STATE_B2_SEARCH = 'b2_search'
STATE_B2_APPROACH = 'b2_approach'
STATE_B2_GRAB = 'b2_grab'
STATE_B2_NEXT = 'b2_next'

# --- 阶段7: 第二批次 - 前往粗加工区放置 ---
STATE_GOTO_PROC2 = 'goto_process_2'
STATE_P2_APPROACH = 'place2_approach'
STATE_P2_DO = 'place2_do'
STATE_P2_NEXT = 'place2_next'

# --- 阶段8: 前往暂存区 ---
STATE_GOTO_REPO2 = 'goto_repository_2'

# --- 阶段9: 码垛 ---
STATE_STACK = 'stack'

# --- 阶段10: 回到起点 & 完成 ---
STATE_GOTO_START = 'goto_start'
STATE_ALL_DONE = 'all_done'


class TaskManagerNode(Node):
    """搬运任务管理节点 - 编排完整比赛流程"""

    def __init__(self):
        super().__init__('task_manager_node')

        # ==================== 参数声明 ====================
        self.declare_parameter('approach_threshold', 8.0)
        self.declare_parameter('approach_confirm_frames', 5)
        self.declare_parameter('grab_delay_sec', 0.5)
        self.declare_parameter('place_delay_sec', 0.8)
        self.declare_parameter('material_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_stable_frames', 10)
        self.declare_parameter('turntable_settle_delay', 0.3)
        self.declare_parameter('min_material_area', 800)
        self.declare_parameter('nav_timeout_sec', 30.0)

        # 导航目标参数 (坐标格式由STM32决定, 通常为mm)
        self.declare_parameter('nav_process_area', [0, 0, 50])
        self.declare_parameter('nav_ring_area', [0, 0, 50])
        self.declare_parameter('nav_repository', [0, 0, 50])
        self.declare_parameter('nav_start_point', [0, 0, 50])

        # 读取参数
        self.approach_threshold = self.get_parameter('approach_threshold').value
        self.approach_confirm_frames = self.get_parameter('approach_confirm_frames').value
        self.grab_delay = self.get_parameter('grab_delay_sec').value
        self.place_delay = self.get_parameter('place_delay_sec').value
        self.nav_timeout = self.get_parameter('nav_timeout_sec').value

        mat_roi = self.get_parameter('material_roi').value
        tt_roi = self.get_parameter('turntable_roi').value

        # 导航目标
        self.nav_targets = {
            'process': self.get_parameter('nav_process_area').value,
            'ring': self.get_parameter('nav_ring_area').value,
            'repository': self.get_parameter('nav_repository').value,
            'start': self.get_parameter('nav_start_point').value,
        }

        # ==================== 模块初始化 ====================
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

        self.bridge = CvBridge()

        # ==================== 任务状态 ====================
        self.state = STATE_IDLE
        self.current_batch = 1              # 当前批次 (1 或 2)
        self.current_material_idx = 0       # 当前批次内物料索引 (0, 1, 2)
        self.target_color_id = 0            # 当前目标颜色编号
        self.approach_count = 0             # 对准确认计数
        self.action_time = 0.0              # 动作开始时间戳

        # 批次数据 (由QR码填充)
        self.batch1_colors = []
        self.batch1_positions = []
        self.batch2_colors = []
        self.batch2_positions = []

        # 当前帧
        self._current_frame = None

        # STM32到位标志 (由回调设置)
        self._car_reached = False
        self._nav_start_time = 0.0

        # 取回圆环物料标记
        self._picking_rings = False

        # ==================== 订阅 ====================
        self.sub_image = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.sub_qr = self.create_subscription(
            QRResult, '/qr_scan/result', self.qr_result_callback, 10
        )
        self.sub_car_reached = self.create_subscription(
            Bool, '/serial_bridge/car_reached', self.car_reached_callback, 10
        )

        # ==================== 发布 ====================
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

    # ================================================================
    #                        回调函数
    # ================================================================

    def qr_result_callback(self, msg):
        """接收二维码扫描结果"""
        if self.state != STATE_IDLE or not msg.detected:
            return

        self.get_logger().info(f'收到二维码结果: {msg.data}')

        parsed = QRDetector.parse_qr_data(msg.data)
        if not parsed or not parsed.get('parse_ok'):
            self.get_logger().warn(f'任务码解析失败: {msg.data}')
            self._publish_status(f'qr_parse_failed:{msg.data}')
            return

        # 填充批次数据
        self.batch1_colors = parsed['batch1_colors']
        self.batch1_positions = parsed['batch1_positions']
        self.batch2_colors = parsed['batch2_colors']
        self.batch2_positions = parsed['batch2_positions']

        self.state = STATE_QR_RECEIVED
        self.get_logger().info(
            f'任务码解析成功: '
            f'批次1颜色={self.batch1_colors} 位置={self.batch1_positions}, '
            f'批次2颜色={self.batch2_colors} 位置={self.batch2_positions}'
        )

    def image_callback(self, msg):
        """接收摄像头图像"""
        try:
            self._current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def car_reached_callback(self, msg):
        """STM32车体移动到位"""
        if msg.data:
            self._car_reached = True
            self.get_logger().info('收到车体到位信号')

    # ================================================================
    #                        导航辅助
    # ================================================================

    def _send_navigate(self, target_key):
        """
        发送导航指令到STM32, 开始移动并重置到位标志

        :param target_key: 'process' / 'ring' / 'repository' / 'start'
        """
        target = self.nav_targets.get(target_key, [0, 0, 50])
        cmd = String()
        cmd.data = f'MOVE_ABS {target[0]} {target[1]} {target[2]}'
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._nav_start_time = time.time()
        self.get_logger().info(f'导航 -> {target_key}: {target}')

    def _check_nav_arrived(self):
        """
        检查导航是否完成 (到位信号或超时)

        :return: bool
        """
        if self._car_reached:
            self.get_logger().info('导航到达目标')
            return True
        if time.time() - self._nav_start_time > self.nav_timeout:
            self.get_logger().warn('导航超时，继续下一步')
            return True
        return False

    def _get_batch_data(self):
        """获取当前批次的颜色和位置列表"""
        if self.current_batch == 1:
            return self.batch1_colors, self.batch1_positions
        else:
            return self.batch2_colors, self.batch2_positions

    # ================================================================
    #                      状态机主循环
    # ================================================================

    def state_machine_tick(self):
        """状态机分发器 (30Hz)"""

        # --- 阶段1: 扫码 ---
        if self.state == STATE_IDLE:
            self._state_idle()
        elif self.state == STATE_QR_RECEIVED:
            self._state_qr_received()

        # --- 阶段2: 第一批次抓取 ---
        elif self.state == STATE_B1_WAIT_TT:
            self._handle_wait_turntable()
        elif self.state == STATE_B1_SEARCH:
            self._handle_search_material()
        elif self.state == STATE_B1_APPROACH:
            self._handle_approach_material()
        elif self.state == STATE_B1_GRAB:
            self._handle_grab()
        elif self.state == STATE_B1_NEXT:
            self._handle_next_material()

        # --- 阶段3: 第一批次放置 ---
        elif self.state == STATE_GOTO_PROC1:
            self._handle_goto_process()
        elif self.state == STATE_P1_APPROACH:
            self._handle_place_approach()
        elif self.state == STATE_P1_DO:
            self._handle_place_do()
        elif self.state == STATE_P1_NEXT:
            self._handle_place_next()

        # --- 阶段4: 取回圆环上物料 ---
        elif self.state == STATE_GOTO_PICK:
            self._handle_goto_pick_rings()
        elif self.state == STATE_PICK_RINGS:
            self._handle_pick_rings()

        # --- 阶段5: 前往暂存区 ---
        elif self.state == STATE_GOTO_REPO1:
            self._handle_goto_repository()

        # --- 阶段6: 第二批次抓取 ---
        elif self.state == STATE_B2_WAIT_TT:
            self._handle_wait_turntable()
        elif self.state == STATE_B2_SEARCH:
            self._handle_search_material()
        elif self.state == STATE_B2_APPROACH:
            self._handle_approach_material()
        elif self.state == STATE_B2_GRAB:
            self._handle_grab()
        elif self.state == STATE_B2_NEXT:
            self._handle_next_material()

        # --- 阶段7: 第二批次放置 ---
        elif self.state == STATE_GOTO_PROC2:
            self._handle_goto_process()
        elif self.state == STATE_P2_APPROACH:
            self._handle_place_approach()
        elif self.state == STATE_P2_DO:
            self._handle_place_do()
        elif self.state == STATE_P2_NEXT:
            self._handle_place_next()

        # --- 阶段8: 前往暂存区 ---
        elif self.state == STATE_GOTO_REPO2:
            self._handle_goto_repository()

        # --- 阶段9: 码垛 ---
        elif self.state == STATE_STACK:
            self._handle_stack()

        # --- 阶段10: 回起点 ---
        elif self.state == STATE_GOTO_START:
            self._handle_goto_start()
        elif self.state == STATE_ALL_DONE:
            self._state_all_done()

    # ================================================================
    #              阶段1: 扫码
    # ================================================================

    def _state_idle(self):
        """等待二维码"""
        self._publish_status('idle: waiting for QR code')

    def _state_qr_received(self):
        """解析任务码, 启动第一批次"""
        self.current_batch = 1
        self.current_material_idx = 0
        self.target_color_id = self.batch1_colors[0]

        target_name = COLOR_NAMES.get(self.target_color_id, '?')
        self.get_logger().info(
            f'开始批次1: 抓取顺序 '
            f'{[COLOR_NAMES.get(c, "?") for c in self.batch1_colors]}, '
            f'第一个目标={target_name}({self.target_color_id})'
        )

        self.turntable_monitor.reset()
        self.approach_count = 0
        self._picking_rings = False
        self.state = STATE_B1_WAIT_TT

    # ================================================================
    #           阶段2/6: 从转盘抓取物料 (批次1和批次2共用)
    # ================================================================

    def _handle_wait_turntable(self):
        """等转盘停稳 (批次1/2共用)"""
        if self._current_frame is None:
            return

        settled = self.turntable_monitor.update(self._current_frame)

        # 绘制
        display = self._current_frame.copy()
        self.turntable_monitor.draw_overlay(display)

        colors, _ = self._get_batch_data()
        target_name = COLOR_NAMES.get(self.target_color_id, '?')
        cv2.putText(display,
                     f"B{self.current_batch} #{self.current_material_idx+1}: "
                     f"{target_name}({self.target_color_id})",
                     (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        self._publish_image(display)
        self._publish_status(
            f'b{self.current_batch}_wait_tt: motion='
            f'{self.turntable_monitor.motion_ratio:.3f}'
        )

        if settled:
            self.get_logger().info(
                f'转盘已停稳, 开始查找: '
                f'{target_name}({self.target_color_id})'
            )
            if self.current_batch == 1:
                self.state = STATE_B1_SEARCH
            else:
                self.state = STATE_B2_SEARCH
            self.approach_count = 0

    def _handle_search_material(self):
        """查找目标颜色物料 - 只检测目标颜色 (批次1/2共用)"""
        if self._current_frame is None:
            return

        frame = self._current_frame
        colors, _ = self._get_batch_data()
        target_color = colors[self.current_material_idx]
        self.target_color_id = target_color

        # 只检测目标颜色 (高效)
        target = self.material_detector.find_target(frame, target_color)

        # 绘制 (只画目标颜色的检测结果)
        display = frame.copy()
        targets = self.material_detector.detect_single_color(frame, target_color)
        self.material_detector.draw_overlay(display, targets, target_color)
        self.turntable_monitor.draw_overlay(display)

        if target:
            self.get_logger().info(
                f'找到目标: {target["color_name"]}({target["color_id"]}) '
                f'位置=({target["cx"]},{target["cy"]}) '
                f'偏移=({target["offset_x"]:.1f},{target["offset_y"]:.1f})'
            )
            self.approach_count = 0
            if self.current_batch == 1:
                self.state = STATE_B1_APPROACH
            else:
                self.state = STATE_B2_APPROACH
        else:
            target_name = COLOR_NAMES.get(target_color, '?')
            self._publish_status(
                f'b{self.current_batch}_search: looking for '
                f'{target_name}({target_color})'
            )
            cv2.putText(display, f"Looking for {target_name}...",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            self._publish_image(display)

    def _handle_approach_material(self):
        """微调对准目标物料 - 发送偏移给STM32 (批次1/2共用)"""
        if self._current_frame is None:
            return

        frame = self._current_frame
        target = self.material_detector.find_target(frame, self.target_color_id)

        # 绘制
        display = frame.copy()
        targets = self.material_detector.detect_single_color(
            frame, self.target_color_id
        )
        self.material_detector.draw_overlay(display, targets, self.target_color_id)

        if target is None:
            self.get_logger().warn('目标物料丢失，重新查找')
            if self.current_batch == 1:
                self.state = STATE_B1_SEARCH
            else:
                self.state = STATE_B2_SEARCH
            self._publish_image(display)
            return

        offset_x = target['offset_x']
        offset_y = target['offset_y']
        distance = target['distance']

        # 发送偏移给STM32 (下位机做PID)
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

        # 判断对准
        if distance < self.approach_threshold:
            self.approach_count += 1
        else:
            self.approach_count = 0

        # 绘制状态
        if self.approach_count > 0:
            cv2.putText(display,
                         f"ALIGNED ({self.approach_count}/"
                         f"{self.approach_confirm_frames})",
                         (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            cv2.putText(display, f"Approaching d={distance:.1f}",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        self._publish_image(display)
        self._publish_status(
            f'b{self.current_batch}_approach: d={distance:.1f} '
            f'cnt={self.approach_count}'
        )

        # 连续N帧对准 → 抓取
        if self.approach_count >= self.approach_confirm_frames:
            self.get_logger().info('物料已对准，发送抓取指令')
            self.action_time = time.time()
            if self.current_batch == 1:
                self.state = STATE_B1_GRAB
            else:
                self.state = STATE_B2_GRAB

    def _handle_grab(self):
        """执行抓取动作 (批次1/2 + 取回圆环共用)"""
        elapsed = time.time() - self.action_time

        if elapsed < self.grab_delay * 0.5:
            # 第一步: 夹爪微合
            cmd = String()
            cmd.data = 'SERVO 1 255.0'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.grab_delay:
            # 第二步: 夹爪全合
            cmd = String()
            cmd.data = 'SERVO 1 263.0'
            self.pub_serial_cmd.publish(cmd)
        else:
            # 抓取完成 → 根据上下文决定下一步
            if self._picking_rings:
                # 取回圆环模式: 回到 PICK_RINGS 继续下一个
                self.current_material_idx += 1
                self._picking_rings = False
                self.get_logger().info(
                    f'取回圆环 #{self.current_material_idx}/3 完成'
                )
                self.state = STATE_PICK_RINGS
            else:
                # 正常批次抓取
                self.get_logger().info(
                    f'批次{self.current_batch} '
                    f'第{self.current_material_idx+1}个物料抓取完成'
                )
                if self.current_batch == 1:
                    self.state = STATE_B1_NEXT
                else:
                    self.state = STATE_B2_NEXT

        self._publish_status(
            f'b{self.current_batch}_grab: '
            f'#{self.current_material_idx+1} closing gripper'
        )

    def _handle_next_material(self):
        """切换下一个物料或进入放置阶段 (批次1/2共用)"""
        self.current_material_idx += 1
        colors, positions = self._get_batch_data()

        if self.current_material_idx >= len(colors):
            # 当前批次全部抓完 → 前往粗加工区放置
            self.get_logger().info(
                f'批次{self.current_batch} 抓取完成, 前往粗加工区'
            )
            self.current_material_idx = 0  # 重置索引用于放置
            self._send_navigate('process')
            if self.current_batch == 1:
                self.state = STATE_GOTO_PROC1
            else:
                self.state = STATE_GOTO_PROC2
        else:
            # 继续抓下一个
            target_color = colors[self.current_material_idx]
            target_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'下一个: 批次{self.current_batch} '
                f'第{self.current_material_idx+1}个, '
                f'{target_name}({target_color})'
            )
            self.target_color_id = target_color
            self.turntable_monitor.reset()
            self.approach_count = 0
            if self.current_batch == 1:
                self.state = STATE_B1_WAIT_TT
            else:
                self.state = STATE_B2_WAIT_TT

    # ================================================================
    #         阶段3/7: 前往粗加工区放置 (批次1和批次2共用)
    # ================================================================

    def _handle_goto_process(self):
        """等待到达粗加工区"""
        arrived = self._check_nav_arrived()
        self._publish_status(
            f'goto_process_{self.current_batch}: navigating...'
        )

        if arrived:
            self.get_logger().info(
                f'到达粗加工区, 开始放置批次{self.current_batch}'
            )
            self.current_material_idx = 0
            self.approach_count = 0
            if self.current_batch == 1:
                self.state = STATE_P1_APPROACH
            else:
                self.state = STATE_P2_APPROACH

    def _handle_place_approach(self):
        """
        对准放置位置 - 使用圆环检测微调
        根据 batchN_positions[current_material_idx] 确定放置到哪个圆环
        """
        colors, positions = self._get_batch_data()
        target_pos = positions[self.current_material_idx]
        target_color = colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')

        # TODO: 结合圆环检测偏移做精确定位
        # 当前简化为直接放置 (STM32根据位置编号自行定位)
        self.get_logger().info(
            f'对准放置位: 位置{target_pos}, '
            f'颜色{color_name}({target_color})'
        )
        self.action_time = time.time()
        if self.current_batch == 1:
            self.state = STATE_P1_DO
        else:
            self.state = STATE_P2_DO

        self._publish_status(
            f'place{self.current_batch}_approach: '
            f'pos={target_pos} color={color_name}'
        )

    def _handle_place_do(self):
        """执行放置动作"""
        elapsed = time.time() - self.action_time
        colors, positions = self._get_batch_data()
        target_pos = positions[self.current_material_idx]

        if elapsed < self.place_delay * 0.3:
            # 移动到放置位置上方 (由STM32处理具体运动)
            cmd = String()
            cmd.data = f'MOVE_REL 0 0 30'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay * 0.6:
            # 松开夹爪
            cmd = String()
            cmd.data = 'SERVO 1 200.0'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay:
            # 抬起
            cmd = String()
            cmd.data = 'SERVO 1 180.0'
            self.pub_serial_cmd.publish(cmd)
        else:
            # 放置完成
            color_name = COLOR_NAMES.get(
                colors[self.current_material_idx], '?'
            )
            self.get_logger().info(
                f'放置完成: 位置{target_pos}, '
                f'{color_name}({colors[self.current_material_idx]})'
            )
            if self.current_batch == 1:
                self.state = STATE_P1_NEXT
            else:
                self.state = STATE_P2_NEXT

        self._publish_status(
            f'place{self.current_batch}_do: '
            f'pos={target_pos} elapsed={elapsed:.1f}s'
        )

    def _handle_place_next(self):
        """切换下一个放置位置或进入下一阶段"""
        self.current_material_idx += 1
        colors, positions = self._get_batch_data()

        if self.current_material_idx >= len(positions):
            # 当前批次全部放完
            self.get_logger().info(
                f'批次{self.current_batch} 放置全部完成'
            )
            if self.current_batch == 1:
                # → 回到圆环区取回物料
                self._send_navigate('ring')
                self.state = STATE_GOTO_PICK
            else:
                # → 前往暂存区
                self._send_navigate('repository')
                self.state = STATE_GOTO_REPO2
        else:
            # 继续下一个位置
            target_pos = positions[self.current_material_idx]
            target_color = colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'下一个放置: 位置{target_pos}, '
                f'{color_name}({target_color})'
            )
            self.approach_count = 0
            if self.current_batch == 1:
                self.state = STATE_P1_APPROACH
            else:
                self.state = STATE_P2_APPROACH

    # ================================================================
    #               阶段4: 回到圆环区取回物料
    # ================================================================

    def _handle_goto_pick_rings(self):
        """等待到达圆环区"""
        arrived = self._check_nav_arrived()
        self._publish_status('goto_pick_rings: navigating...')

        if arrived:
            self.get_logger().info('到达圆环区, 开始取回物料')
            self.current_material_idx = 0
            self.state = STATE_PICK_RINGS

    def _handle_pick_rings(self):
        """
        取回圆环上的三个物块

        流程: 对每个物块 → 标记取回模式 → 复用抓取逻辑
        抓取完成后 _handle_grab 检测到 _picking_rings 标志,
        会自动回到 PICK_RINGS 继续下一个
        """
        if self.current_material_idx >= 3:
            # 三个都取回完成
            self.get_logger().info('三个物块已取回, 前往暂存区')
            self._picking_rings = False
            self._send_navigate('repository')
            self.state = STATE_GOTO_REPO1
            return

        # 标记为取回圆环模式 (影响 _handle_grab 的转移逻辑)
        self._picking_rings = True

        # TODO: 结合ring_detector偏移做精细对准
        # 当前简化: 直接开始抓取流程
        self.action_time = time.time()
        self.state = STATE_B1_GRAB  # 复用抓取逻辑

        self._publish_status(
            f'pick_rings: #{self.current_material_idx+1}/3'
        )

    # ================================================================
    #               阶段5/8: 前往暂存区
    # ================================================================

    def _handle_goto_repository(self):
        """等待到达暂存区"""
        arrived = self._check_nav_arrived()
        self._publish_status(
            f'goto_repository_{self.current_batch}: navigating...'
        )

        if arrived:
            self.get_logger().info('到达暂存区')
            if self.current_batch == 1:
                # → 开始第二批次
                self.get_logger().info('开始第二批次')
                self.current_batch = 2
                self.current_material_idx = 0
                self.target_color_id = self.batch2_colors[0]
                target_name = COLOR_NAMES.get(self.target_color_id, '?')
                self.get_logger().info(
                    f'批次2: 抓取顺序 '
                    f'{[COLOR_NAMES.get(c, "?") for c in self.batch2_colors]}, '
                    f'第一个={target_name}({self.target_color_id})'
                )
                self.turntable_monitor.reset()
                self.approach_count = 0
                self.state = STATE_B2_WAIT_TT
            else:
                # → 码垛
                self.state = STATE_STACK

    # ================================================================
    #               阶段9: 码垛 (同色叠放)
    # ================================================================

    def _handle_stack(self):
        """
        码垛操作:
        根据第一次扫码数据, 把相同颜色的物块叠放在一起

        逻辑: 对batch2中的每个位置i, 找到batch1中相同颜色的位置j,
              从process区位置i取起, 放到repository区位置j上方

        映射示例 (QR=452+321+254+312):
          batch1_colors=[4,5,2], batch1_positions=[3,2,1]
          batch2_colors=[2,5,4], batch2_positions=[1,2,3]
          → 颜色4: batch2_pos3 → batch1_pos3
          → 颜色5: batch2_pos2 → batch1_pos2
          → 颜色2: batch2_pos1 → batch1_pos1
        """
        self._publish_status('stack: computing color match plan')

        # 计算叠放映射
        stack_plan = []
        for i in range(len(self.batch2_positions)):
            b2_color = self.batch2_colors[i]
            b2_pos = self.batch2_positions[i]
            for j in range(len(self.batch1_colors)):
                if self.batch1_colors[j] == b2_color:
                    b1_pos = self.batch1_positions[j]
                    stack_plan.append({
                        'color_id': b2_color,
                        'color_name': COLOR_NAMES.get(b2_color, '?'),
                        'from_pos': b2_pos,
                        'to_pos': b1_pos,
                    })
                    break

        self.get_logger().info(f'码垛计划: {stack_plan}')

        # TODO: 依次执行 取→放 操作
        # 实际实现需要:
        #   for step in stack_plan:
        #     1. 导航到 from_pos (process区)
        #     2. 对准 + 抓取
        #     3. 导航到 to_pos (repository区)
        #     4. 对准 + 放置 (叠在已有物料上方)

        self.state = STATE_GOTO_START

    # ================================================================
    #               阶段10: 回到起点 & 完成
    # ================================================================

    def _handle_goto_start(self):
        """导航回起点"""
        if not hasattr(self, '_start_nav_sent'):
            self._send_navigate('start')
            self._start_nav_sent = True

        arrived = self._check_nav_arrived()
        self._publish_status('goto_start: navigating back...')

        if arrived:
            self.get_logger().info('回到起点, 任务完成!')
            self._start_nav_sent = False
            self.state = STATE_ALL_DONE

    def _state_all_done(self):
        """全部完成"""
        self._publish_status('ALL_DONE: competition task complete')

    # ================================================================
    #                       工具函数
    # ================================================================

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
