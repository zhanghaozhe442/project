#!/usr/bin/env python3
"""
任务管理节点 - 编排整个搬运比赛流程

完整比赛流程 (对应状态机):

  阶段0 - 导航到二维码板:
    IDLE → QR_RECEIVED → GOTO_QR (导航到二维码板位置, 到达后开始扫码)

  阶段1 - 扫码:
    GOTO_QR → B1_WAIT_TT (二维码已在GOTO_QR阶段获取)

  阶段2 - 第一批次从转盘抓取 (3个物料):
    BATCH1_WAIT_TURNTABLE → BATCH1_SEARCH → BATCH1_APPROACH → BATCH1_GRAB
    → BATCH1_NEXT (循环, 直到3个全抓完)

  阶段3 - 前往粗加工区放置:
    GOTO_PROCESS_1 → PLACE_APPROACH_1 → PLACE_DO_1 → PLACE_NEXT_1 (循环3个位置)

  阶段4 - 取回粗加工区物料:
    GOTO_PICK_RINGS → PICK_RINGS (取回3个, 装上小车)

  阶段5 - 前往暂存区 + 放置:
    GOTO_REPOSITORY_1 → REPO1_APPROACH → REPO1_DO → REPO1_NEXT (循环3个位置)
    放置完毕后直接回转盘拿第二批 (不取回)

  阶段6 - 第二批次从转盘抓取:
    BATCH2_WAIT_TURNTABLE → BATCH2_SEARCH → BATCH2_APPROACH → BATCH2_GRAB
    → BATCH2_NEXT (循环)

  阶段7 - 前往粗加工区放置:
    GOTO_PROCESS_2 → PLACE_APPROACH_2 → PLACE_DO_2 → PLACE_NEXT_2

  阶段7.5 - 取回粗加工区物料:
    GOTO_PICK_RINGS_2 → PICK_RINGS_2 (取回3个)

  阶段8 - 前往暂存区 + 码垛放置:
    GOTO_REPOSITORY_2 → REPO2_APPROACH → REPO2_DO → REPO2_NEXT
    (batch2同色物料叠放在batch1上方, 使用color_to_ring映射)

  阶段9 - 回到起点:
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
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64MultiArray, Bool
from cv_bridge import CvBridge

from agv_interfaces.msg import QRResult
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.qr_detector import QRDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.detection_filter import DetectionFilter


# ==================== 状态常量 ====================

# --- 阶段0: 导航到二维码板 ---
STATE_GOTO_QR = 'goto_qr'                    # 导航到二维码板位置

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

# --- 阶段5: 前往暂存区 + 放置 ---
STATE_GOTO_REPO1 = 'goto_repository_1'
STATE_R1_APPROACH = 'repo1_approach'        # 暂存区对准 (圆环微调)
STATE_R1_DO = 'repo1_do'                    # 暂存区放置
STATE_R1_NEXT = 'repo1_next'                # 切换下一个暂存位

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

# --- 阶段7.5: 第二批次 - 取回粗加工区物料 ---
STATE_GOTO_PICK2 = 'goto_pick_rings_2'       # 导航到粗加工区取回
STATE_PICK_RINGS2 = 'pick_rings_2'           # 取回batch2三个物块

# --- 阶段8: 前往暂存区 + 码垛放置 ---
STATE_GOTO_REPO2 = 'goto_repository_2'
STATE_R2_APPROACH = 'repo2_approach'        # 暂存区码垛对准 (同色叠放)
STATE_R2_DO = 'repo2_do'                    # 暂存区码垛放置
STATE_R2_NEXT = 'repo2_next'                # 切换下一个码垛位

# --- 阶段9: 完成 ---
STATE_GOTO_START = 'goto_start'
STATE_ALL_DONE = 'all_done'


class TaskManagerNode(Node):
    """搬运任务管理节点 - 编排完整比赛流程"""

    def __init__(self):
        super().__init__('task_manager_node')

        # ==================== 参数声明 ====================
        self.declare_parameter('approach_threshold', 5.0)  # mm (物料对准判定距离)
        self.declare_parameter('approach_confirm_frames', 5)
        self.declare_parameter('grab_delay_sec', 0.5)
        self.declare_parameter('place_delay_sec', 0.8)
        self.declare_parameter('material_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_stable_frames', 10)
        self.declare_parameter('turntable_settle_delay', 0.3)
        self.declare_parameter('min_material_area', 800)
        self.declare_parameter('nav_timeout_sec', 30.0)

        # 相机内参 (用于物料检测像素→mm)
        self.declare_parameter('camera_fx', 746.69)
        self.declare_parameter('camera_fy', 748.16)
        self.declare_parameter('camera_cx', 329.57)
        self.declare_parameter('camera_cy', 249.59)
        self.declare_parameter('camera_k1', -0.103)
        self.declare_parameter('camera_k2', 0.165)
        self.declare_parameter('material_diameter_mm', 50.0)
        self.declare_parameter('material_filter_alpha', 0.5)

        # 导航目标参数 (坐标格式由STM32决定, 通常为mm)
        self.declare_parameter('nav_process_area', [0, 0, 50])
        self.declare_parameter('nav_ring_area', [0, 0, 50])
        self.declare_parameter('nav_repository', [0, 0, 50])
        self.declare_parameter('nav_start_point', [0, 0, 50])
        self.declare_parameter('nav_qr_board', [0, 0, 50])
        self.declare_parameter('nav_return_point', [0, 0, 50])

        # 读取参数
        self.approach_threshold = self.get_parameter('approach_threshold').value
        self.approach_confirm_frames = self.get_parameter('approach_confirm_frames').value
        self.grab_delay = self.get_parameter('grab_delay_sec').value
        self.place_delay = self.get_parameter('place_delay_sec').value
        self.nav_timeout = self.get_parameter('nav_timeout_sec').value

        mat_roi = self.get_parameter('material_roi').value
        tt_roi = self.get_parameter('turntable_roi').value

        # 环间距参数
        self.declare_parameter('ring_spacing_mm', 150.0)
        self.ring_spacing = self.get_parameter('ring_spacing_mm').value

        # 角度修正阈值 (超过此角度则发ROTATE校正)
        self.declare_parameter('angle_threshold_deg', 2.0)
        self.angle_threshold = self.get_parameter('angle_threshold_deg').value

        # 导航目标
        self.nav_targets = {
            'process': self.get_parameter('nav_process_area').value,
            'ring': self.get_parameter('nav_ring_area').value,
            'repository': self.get_parameter('nav_repository').value,
            'start': self.get_parameter('nav_start_point').value,
            'qr': self.get_parameter('nav_qr_board').value,
            'return': self.get_parameter('nav_return_point').value,
        }

        # ==================== 模块初始化 ====================
        self.material_detector = MaterialDetector({
            'center_x': 320,
            'center_y': 240,
            'roi': mat_roi if len(mat_roi) == 4 else None,
            'min_area': self.get_parameter('min_material_area').value,
        })

        # 坐标转换器 (物料检测 像素→mm)
        self.coord_converter = CoordConverter(
            fx=self.get_parameter('camera_fx').value,
            fy=self.get_parameter('camera_fy').value,
            cx=self.get_parameter('camera_cx').value,
            cy=self.get_parameter('camera_cy').value,
            dist_coeffs=[
                self.get_parameter('camera_k1').value,
                self.get_parameter('camera_k2').value,
                0.0, 0.0, 0.0
            ],
            material_diameter_mm=self.get_parameter('material_diameter_mm').value,
        )

        # 物料检测滤波器
        self.mat_filter = DetectionFilter(
            alpha=self.get_parameter('material_filter_alpha').value
        )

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

        # 颜色→暂存区圆环位置映射 (batch1放置时建立, batch2码垛时使用)
        self.color_to_ring = {}

        # 当前帧
        self._current_frame = None

        # STM32到位标志 (由回调设置)
        self._car_reached = False
        self._nav_start_time = 0.0

        # 取回圆环物料标记
        self._picking_rings = False
        self._picking_batch2 = False  # 标记当前是batch2的取回操作
        self._ring_move_sent = False   # 环间移动指令已发送
        self._goto_qr_nav_sent = False # 导航到二维码板指令已发送

        # 视觉微调状态
        self._ring_offset = None       # 最新圆环偏移 {offset_x, offset_y, distance}
        self._ring_aligned = False     # 圆环对准标志 (偏移 < 阈值)
        self._ring_detect_enabled = False  # 圆环检测trigger当前状态
        self._yaw_angle = 0.0          # 最新偏航角 (度)
        self._rotate_reached = False   # STM32旋转到位标志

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
        self.sub_rotate_reached = self.create_subscription(
            Bool, '/serial_bridge/rotate_reached',
            self.rotate_reached_callback, 10
        )
        self.sub_ring_offset = self.create_subscription(
            Float64MultiArray, '/ring_detect/offset',
            self.ring_offset_callback, 10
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
        self.pub_ring_trigger = self.create_publisher(
            Bool, '/ring_detect/trigger', 10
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

        # 建立 颜色→暂存区圆环 映射 (batch1的放置位置就是暂存区位置)
        # batch2码垛时, 同色物料必须放在batch1同一圆环上方
        self.color_to_ring = {}
        for color, pos in zip(self.batch1_colors, self.batch1_positions):
            self.color_to_ring[color] = pos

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

    def rotate_reached_callback(self, msg):
        """STM32旋转到位"""
        if msg.data:
            self._rotate_reached = True
            self.get_logger().info('收到旋转到位信号')

    def ring_offset_callback(self, msg):
        """接收圆环检测偏移 (用于视觉微调对准)"""
        if len(msg.data) >= 3:
            self._ring_offset = {
                'offset_x': msg.data[0],
                'offset_y': msg.data[1],
                'distance': msg.data[2],
            }
            self._ring_aligned = (
                msg.data[2] < self.approach_threshold
            )
        if len(msg.data) >= 4:
            self._yaw_angle = msg.data[3]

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

    def _set_ring_detect(self, enabled):
        """
        开关圆环检测 (按需触发, 避免无用时发布噪声偏移)

        :param enabled: True=开始检测, False=停止检测
        """
        if enabled == self._ring_detect_enabled:
            return
        msg = Bool()
        msg.data = enabled
        self.pub_ring_trigger.publish(msg)
        self._ring_detect_enabled = enabled
        self._ring_offset = None
        self._ring_aligned = False
        if not enabled:
            self._yaw_angle = 0.0
        self.get_logger().info(
            f'圆环检测 {"开启" if enabled else "关闭"}'
        )

    def _send_ring_move(self, ring_position):
        """
        发送环间移动指令 (MOVE_REL)

        3个圆环在粗加工区/暂存区一字排开, 间距 ring_spacing (默认150mm)
        ring_position: 1/2/3 → 相对基准位的Y轴偏移

        以环2为基准: 环1偏移 -spacing, 环2偏移 0, 环3偏移 +spacing
        """
        offset_y = (ring_position - 2) * self.ring_spacing
        cmd = String()
        cmd.data = f'MOVE_REL 0 {offset_y:.0f} 0'
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._nav_start_time = time.time()
        self.get_logger().info(
            f'环间移动: 环{ring_position}, '
            f'Y偏移={offset_y:.0f}mm'
        )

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
        elif self.state == STATE_GOTO_QR:
            self._handle_goto_qr()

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

        # --- 阶段5: 前往暂存区 + 放置 ---
        elif self.state == STATE_GOTO_REPO1:
            self._handle_goto_repo1()
        elif self.state == STATE_R1_APPROACH:
            self._handle_repo1_approach()
        elif self.state == STATE_R1_DO:
            self._handle_repo1_do()
        elif self.state == STATE_R1_NEXT:
            self._handle_repo1_next()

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

        # --- 阶段7.5: 第二批次取回粗加工区物料 ---
        elif self.state == STATE_GOTO_PICK2:
            self._handle_goto_pick2()
        elif self.state == STATE_PICK_RINGS2:
            self._handle_pick_rings2()

        # --- 阶段8: 前往暂存区 + 码垛 ---
        elif self.state == STATE_GOTO_REPO2:
            self._handle_goto_repo2()
        elif self.state == STATE_R2_APPROACH:
            self._handle_repo2_approach()
        elif self.state == STATE_R2_DO:
            self._handle_repo2_do()
        elif self.state == STATE_R2_NEXT:
            self._handle_repo2_next()

        # --- 阶段9: 回起点 ---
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
        """解析任务码, 导航到二维码板扫码"""
        self.current_batch = 1
        self.current_material_idx = 0
        self.target_color_id = self.batch1_colors[0]

        target_name = COLOR_NAMES.get(self.target_color_id, '?')
        self.get_logger().info(
            f'任务解析完成: 批次1颜色='
            f'{[COLOR_NAMES.get(c, "?") for c in self.batch1_colors]}, '
            f'第一个目标={target_name}({self.target_color_id})'
        )

        # 导航到二维码板位置
        self._goto_qr_nav_sent = False
        self.state = STATE_GOTO_QR

    def _handle_goto_qr(self):
        """导航到二维码板位置, 到达后开始扫码流程"""
        if not self._goto_qr_nav_sent:
            self._send_navigate('qr')
            self._goto_qr_nav_sent = True

        arrived = self._check_nav_arrived()
        self._publish_status('goto_qr: navigating to QR board...')

        if arrived:
            self.get_logger().info('到达二维码板位置, 开始扫码')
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
            self.mat_filter.reset('material')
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
        """微调对准目标物料 - 像素→mm转换后发送RAWDATA给STM32 (批次1/2共用)"""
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
            self.mat_filter.reset('material')
            if self.current_batch == 1:
                self.state = STATE_B1_SEARCH
            else:
                self.state = STATE_B2_SEARCH
            self._publish_image(display)
            return

        # 像素→mm转换 (利用物料已知直径50mm估算深度)
        mm_result = self.coord_converter.material_contour_to_mm(
            target['contour'],
            self.material_detector.center_x,
            self.material_detector.center_y,
        )

        if mm_result is None:
            self.get_logger().warn('物料mm坐标转换失败')
            self._publish_image(display)
            return

        x_mm_raw, y_mm_raw, z_mm_raw = mm_result

        # 滤波平滑
        filtered = self.mat_filter.update('material', {
            'x': x_mm_raw, 'y': y_mm_raw, 'z': z_mm_raw
        })
        x_mm = filtered['x']
        y_mm = filtered['y']
        z_mm = filtered['z']

        # mm平面距离
        distance_mm = math.sqrt(x_mm ** 2 + y_mm ** 2)

        # 发送RAWDATA给STM32 (x, y, z 三维坐标mm)
        cmd = String()
        cmd.data = f'RAWDATA {x_mm:.0f} {y_mm:.0f} {z_mm:.0f}'
        self.pub_serial_cmd.publish(cmd)

        # 同时发送CIRCLE_CENTRE (2D偏移mm, 供下位机PID微调)
        cmd_cc = String()
        cmd_cc.data = f'CIRCLE_CENTRE {x_mm:.1f} {y_mm:.1f}'
        self.pub_serial_cmd.publish(cmd_cc)

        # 发布目标信息 (mm坐标)
        target_msg = Float64MultiArray()
        target_msg.data = [
            x_mm, y_mm, z_mm, distance_mm,
            float(self.target_color_id),
        ]
        self.pub_target.publish(target_msg)

        # 判断对准 (mm距离 < 阈值)
        if distance_mm < self.approach_threshold:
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
            cv2.putText(display,
                        f"Approach d={distance_mm:.1f}mm "
                        f"z={z_mm:.0f}mm",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        self._publish_image(display)
        self._publish_status(
            f'b{self.current_batch}_approach: '
            f'd={distance_mm:.1f}mm z={z_mm:.0f}mm '
            f'cnt={self.approach_count}'
        )

        # 连续N帧对准 → 等car_reached → 抓取
        if self.approach_count >= self.approach_confirm_frames:
            if self._car_reached:
                self.get_logger().info(
                    f'物料对准且车体到位, 开始抓取 '
                    f'(x={x_mm:.1f}, y={y_mm:.1f}, z={z_mm:.0f}mm)'
                )
                self.action_time = time.time()
                if self.current_batch == 1:
                    self.state = STATE_B1_GRAB
                else:
                    self.state = STATE_B2_GRAB
            else:
                # 对准完成, 发送最终坐标等STM32确认到位
                cmd2 = String()
                cmd2.data = f'RAWDATA {x_mm:.0f} {y_mm:.0f} {z_mm:.0f}'
                self.pub_serial_cmd.publish(cmd2)
                self._publish_status(
                    f'b{self.current_batch}_approach: '
                    f'aligned, waiting car_reached'
                )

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
                # 取回圆环模式: 回到对应的 PICK_RINGS 继续下一个
                self.current_material_idx += 1
                self._picking_rings = False
                batch_label = 2 if getattr(self, '_picking_batch2', False) else 1
                self.get_logger().info(
                    f'取回圆环 #{self.current_material_idx}/3 完成 '
                    f'(批次{batch_label})'
                )
                if getattr(self, '_picking_batch2', False):
                    self.state = STATE_PICK_RINGS2
                else:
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
            self._ring_move_sent = False
            if self.current_batch == 1:
                self.state = STATE_P1_APPROACH
            else:
                self.state = STATE_P2_APPROACH

    def _handle_place_approach(self):
        """
        对准放置位置 - 环间移动 + 圆环检测微调
        根据 batchN_positions[current_material_idx] 确定放置到哪个圆环
        """
        colors, positions = self._get_batch_data()
        target_pos = positions[self.current_material_idx]
        target_color = colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')

        # 环间移动: 先移到对应圆环位置
        if not self._ring_move_sent:
            self._send_ring_move(target_pos)
            self._ring_move_sent = True
            self._set_ring_detect(True)
            self._publish_status(
                f'place{self.current_batch}_approach: '
                f'moving to ring {target_pos}'
            )
            return

        # 等待环间移动完成
        if not self._check_nav_arrived():
            return

        self.get_logger().info(f'环{target_pos}到位, 等待视觉微调')

        # 视觉微调: 等圆环检测稳定 → 发送偏移 → 等car_reached
        if self._ring_offset is None:
            self._publish_status(
                f'place{self.current_batch}_approach: '
                f'waiting for ring detect...'
            )
            return

        if not self._ring_aligned:
            # serial_bridge已在50Hz自动发送offset, 等偏移收敛
            self._publish_status(
                f'place{self.current_batch}_approach: '
                f'aligning d={self._ring_offset["distance"]:.1f}'
            )
            return

        # 圆环已对准, 发送最终偏移并等STM32确认到位
        if self._car_reached:
            self.get_logger().info(
                f'视觉微调完成, ring d={self._ring_offset["distance"]:.1f}'
            )
            # 角度修正: 偏航角超过阈值则原地旋转校正
            if abs(self._yaw_angle) >= self.angle_threshold:
                if not self._rotate_reached:
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    self._car_reached = False
                    self._rotate_reached = False
                    self._publish_status(
                        f'place{self.current_batch}_approach: '
                        f'correcting angle {self._yaw_angle:.1f}°'
                    )
                    return
                # 旋转完成, 等一帧让偏移更新后关闭检测
                self.get_logger().info(
                    f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
                )
            self._set_ring_detect(False)
            self.action_time = time.time()
            if self.current_batch == 1:
                self.state = STATE_P1_DO
            else:
                self.state = STATE_P2_DO
            return

        # 发送最终偏移给STM32做PID微调, 等待car_reached
        cmd = String()
        cmd.data = (
            f'CIRCLE_CENTRE '
            f'{self._ring_offset["offset_x"]:.1f} '
            f'{self._ring_offset["offset_y"]:.1f}'
        )
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._publish_status(
            f'place{self.current_batch}_approach: '
            f'fine-tuning ring {target_pos}'
        )

    def _handle_place_do(self):
        #TODO 需要改逻辑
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
            # 当前批次全部放完 → 回到粗加工区圆环取回物料
            self.get_logger().info(
                f'批次{self.current_batch} 粗加工区放置完成, 取回物料'
            )
            self.current_material_idx = 0
            self._ring_move_sent = False
            self._send_navigate('ring')
            if self.current_batch == 1:
                self.state = STATE_GOTO_PICK
            else:
                self.state = STATE_GOTO_PICK2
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
            self._ring_move_sent = False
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
            self._ring_move_sent = False
            self.state = STATE_PICK_RINGS

    def _handle_pick_rings(self):
        """
        取回圆环上的三个物块

        流程: 对每个物块 → 环间移动 → 微调对准 → 抓取
        抓取完成后 _handle_grab 检测到 _picking_rings 标志,
        会自动回到 PICK_RINGS 继续下一个
        """
        if self.current_material_idx >= 3:
            # 三个都取回完成
            self.get_logger().info('三个物块已取回, 前往暂存区')
            self._picking_rings = False
            self._ring_move_sent = False
            self._set_ring_detect(False)
            self._send_navigate('repository')
            self.state = STATE_GOTO_REPO1
            return

        _, positions = self._get_batch_data()
        target_pos = positions[self.current_material_idx]

        # 环间移动: 移到对应圆环位置
        if not self._ring_move_sent:
            self._send_ring_move(target_pos)
            self._ring_move_sent = True
            self._set_ring_detect(True)
            self._publish_status(
                f'pick_rings: moving to ring {target_pos}'
            )
            return

        # 等待环间移动完成
        if not self._check_nav_arrived():
            return

        # 标记为取回圆环模式 (影响 _handle_grab 的转移逻辑)
        self._picking_rings = True
        self._ring_move_sent = False

        # 视觉微调: 等圆环偏移收敛 → 发送最终偏移 → 等car_reached → 抓取
        if self._ring_offset is None:
            self._publish_status(
                f'pick_rings: waiting for ring detect...'
            )
            return
        if not self._ring_aligned:
            self._publish_status(
                f'pick_rings: aligning '
                f'd={self._ring_offset["distance"]:.1f}'
            )
            return
        if self._car_reached:
            self.get_logger().info(
                f'取回圆环视觉微调完成, '
                f'ring d={self._ring_offset["distance"]:.1f}'
            )
            # 角度修正
            if abs(self._yaw_angle) >= self.angle_threshold:
                if not self._rotate_reached:
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    self._car_reached = False
                    self._rotate_reached = False
                    self._publish_status(
                        f'pick_rings: correcting angle '
                        f'{self._yaw_angle:.1f}°'
                    )
                    return
                self.get_logger().info(
                    f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
                )
            self._set_ring_detect(False)
            self.action_time = time.time()
            self.state = STATE_B1_GRAB
            return

        cmd = String()
        cmd.data = (
            f'CIRCLE_CENTRE '
            f'{self._ring_offset["offset_x"]:.1f} '
            f'{self._ring_offset["offset_y"]:.1f}'
        )
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._publish_status(
            f'pick_rings: fine-tuning #{self.current_material_idx+1}/3'
        )

    # ================================================================
    #          阶段5: 前往暂存区 + 放置批次1物料
    # ================================================================

    def _handle_goto_repo1(self):
        """等待到达暂存区 (批次1)"""
        arrived = self._check_nav_arrived()
        self._publish_status('goto_repo1: navigating...')

        if arrived:
            self.get_logger().info('到达暂存区, 开始放置批次1物料')
            self.current_material_idx = 0
            self.approach_count = 0
            self._ring_move_sent = False
            self.state = STATE_R1_APPROACH

    def _handle_repo1_approach(self):
        """暂存区对准 - 批次1, 环间移动 + 圆环微调"""
        target_pos = self.batch1_positions[self.current_material_idx]
        target_color = self.batch1_colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')

        # 环间移动
        if not self._ring_move_sent:
            self._send_ring_move(target_pos)
            self._ring_move_sent = True
            self._set_ring_detect(True)
            self._publish_status(
                f'repo1_approach: moving to ring {target_pos}'
            )
            return

        if not self._check_nav_arrived():
            return

        self.get_logger().info(
            f'暂存区环{target_pos}到位, 等待视觉微调 '
            f'颜色{color_name}({target_color})'
        )
        self._ring_move_sent = False

        # 视觉微调: 等圆环偏移收敛 → 发送最终偏移 → 等car_reached
        if self._ring_offset is None:
            self._publish_status('repo1_approach: waiting for ring detect...')
            return
        if not self._ring_aligned:
            self._publish_status(
                f'repo1_approach: aligning '
                f'd={self._ring_offset["distance"]:.1f}'
            )
            return
        if self._car_reached:
            # 角度修正
            if abs(self._yaw_angle) >= self.angle_threshold:
                if not self._rotate_reached:
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    self._car_reached = False
                    self._rotate_reached = False
                    self._publish_status(
                        f'repo1_approach: correcting angle '
                        f'{self._yaw_angle:.1f}°'
                    )
                    return
                self.get_logger().info(
                    f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
                )
            self._set_ring_detect(False)
            self.get_logger().info(
                f'暂存区视觉微调完成, '
                f'ring d={self._ring_offset["distance"]:.1f}'
            )
            self.action_time = time.time()
            self.state = STATE_R1_DO
            return

        cmd = String()
        cmd.data = (
            f'CIRCLE_CENTRE '
            f'{self._ring_offset["offset_x"]:.1f} '
            f'{self._ring_offset["offset_y"]:.1f}'
        )
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._publish_status('repo1_approach: fine-tuning...')

    def _handle_repo1_do(self):
        """暂存区放置 - 批次1"""
        elapsed = time.time() - self.action_time
        target_pos = self.batch1_positions[self.current_material_idx]

        if elapsed < self.place_delay * 0.3:
            cmd = String()
            cmd.data = f'MOVE_REL 0 0 30'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay * 0.6:
            cmd = String()
            cmd.data = 'SERVO 1 200.0'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay:
            cmd = String()
            cmd.data = 'SERVO 1 180.0'
            self.pub_serial_cmd.publish(cmd)
        else:
            color_name = COLOR_NAMES.get(
                self.batch1_colors[self.current_material_idx], '?'
            )
            self.get_logger().info(
                f'暂存区放置完成: 位置{target_pos}, '
                f'{color_name}({self.batch1_colors[self.current_material_idx]})'
            )
            self._ring_move_sent = False
            self.state = STATE_R1_NEXT

        self._publish_status(
            f'repo1_do: pos={target_pos} elapsed={elapsed:.1f}s'
        )

    def _handle_repo1_next(self):
        """切换暂存区下一个位置, 或全部完成后回转盘拿批次2"""
        self.current_material_idx += 1

        if self.current_material_idx >= len(self.batch1_positions):
            # 暂存区全部放完 → 回转盘拿第二批 (不抓取, 直接回)
            self.get_logger().info(
                '暂存区批次1放置完成, 回原料区拿第二批'
            )
            self.current_batch = 2
            self.current_material_idx = 0
            self._ring_move_sent = False
            self.target_color_id = self.batch2_colors[0]
            target_name = COLOR_NAMES.get(self.target_color_id, '?')
            self.get_logger().info(
                f'开始批次2: 第一个目标={target_name}'
                f'({self.target_color_id})'
            )
            self.turntable_monitor.reset()
            self.approach_count = 0
            self.state = STATE_B2_WAIT_TT
        else:
            target_pos = self.batch1_positions[self.current_material_idx]
            target_color = self.batch1_colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'暂存区下一个: 位置{target_pos}, '
                f'{color_name}({target_color})'
            )
            self.approach_count = 0
            self._ring_move_sent = False
            self.state = STATE_R1_APPROACH

    # ================================================================
    #       阶段7.5: 第二批次 - 取回粗加工区物料
    # ================================================================

    def _handle_goto_pick2(self):
        """等待到达粗加工区圆环 (批次2取回)"""
        arrived = self._check_nav_arrived()
        self._publish_status('goto_pick2: navigating...')

        if arrived:
            self.get_logger().info('到达粗加工区, 开始取回批次2物料')
            self.current_material_idx = 0
            self._ring_move_sent = False
            self.state = STATE_PICK_RINGS2

    def _handle_pick_rings2(self):
        #TODO 还可以优化成1 2 3 -> 3 2 1 
        """取回批次2粗加工区的三个物块 (用于搬运到暂存区码垛)"""
        if self.current_material_idx >= 3:
            # 三个都取回完成 → 前往暂存区码垛
            self.get_logger().info('批次2三个物块已取回, 前往暂存区码垛')
            self._picking_rings = False
            self._ring_move_sent = False
            self._set_ring_detect(False)
            self._send_navigate('repository')
            self.state = STATE_GOTO_REPO2
            return

        _, positions = self._get_batch_data()
        target_pos = positions[self.current_material_idx]

        # 环间移动
        if not self._ring_move_sent:
            self._send_ring_move(target_pos)
            self._ring_move_sent = True
            self._set_ring_detect(True)
            self._publish_status(
                f'pick_rings2: moving to ring {target_pos}'
            )
            return

        if not self._check_nav_arrived():
            return

        self._picking_rings = True
        self._picking_batch2 = True  # 标记为batch2取回
        self._ring_move_sent = False

        # 视觉微调: 等圆环偏移收敛 → 发送最终偏移 → 等car_reached → 抓取
        if self._ring_offset is None:
            self._publish_status('pick_rings2: waiting for ring detect...')
            return
        if not self._ring_aligned:
            self._publish_status(
                f'pick_rings2: aligning '
                f'd={self._ring_offset["distance"]:.1f}'
            )
            return
        if self._car_reached:
            # 角度修正
            if abs(self._yaw_angle) >= self.angle_threshold:
                if not self._rotate_reached:
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    self._car_reached = False
                    self._rotate_reached = False
                    self._publish_status(
                        f'pick_rings2: correcting angle '
                        f'{self._yaw_angle:.1f}°'
                    )
                    return
                self.get_logger().info(
                    f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
                )
            self._set_ring_detect(False)
            self.get_logger().info(
                f'取回圆环(batch2)视觉微调完成, '
                f'ring d={self._ring_offset["distance"]:.1f}'
            )
            self.action_time = time.time()
            self.state = STATE_B2_GRAB
            return

        cmd = String()
        cmd.data = (
            f'CIRCLE_CENTRE '
            f'{self._ring_offset["offset_x"]:.1f} '
            f'{self._ring_offset["offset_y"]:.1f}'
        )
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._publish_status(
            f'pick_rings2: fine-tuning #{self.current_material_idx+1}/3'
        )

    # ================================================================
    #       阶段8: 前往暂存区 + 码垛放置批次2
    # ================================================================

    def _handle_goto_repo2(self):
        """等待到达暂存区 (批次2码垛)"""
        arrived = self._check_nav_arrived()
        self._publish_status('goto_repo2: navigating...')

        if arrived:
            self.get_logger().info('到达暂存区, 开始批次2码垛放置')
            self.current_material_idx = 0
            self.approach_count = 0
            self._ring_move_sent = False
            self.state = STATE_R2_APPROACH

    def _handle_repo2_approach(self):
        """
        暂存区码垛对准 - 批次2
        根据color_to_ring映射, 把batch2同色物料对准batch1的圆环位置
        例: batch2_colors=[2,5,4], color_to_ring={4:3, 5:2, 2:1}
          → 颜色2→环1, 颜色5→环2, 颜色4→环3
        """
        target_color = self.batch2_colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')
        target_ring = self.color_to_ring.get(target_color, 0)

        # 环间移动: 移到batch1同色物料所在环
        if not self._ring_move_sent:
            self._send_ring_move(target_ring)
            self._ring_move_sent = True
            self._set_ring_detect(True)
            self._publish_status(
                f'repo2_approach: moving to ring {target_ring}'
            )
            return

        if not self._check_nav_arrived():
            return

        self.get_logger().info(
            f'码垛环{target_ring}到位, 等待视觉微调 '
            f'颜色{color_name}({target_color})'
        )
        self._ring_move_sent = False

        # 视觉微调: 等圆环偏移收敛 → 发送最终偏移 → 等car_reached → 码垛
        if self._ring_offset is None:
            self._publish_status('repo2_approach: waiting for ring detect...')
            return
        if not self._ring_aligned:
            self._publish_status(
                f'repo2_approach: aligning '
                f'd={self._ring_offset["distance"]:.1f}'
            )
            return
        if self._car_reached:
            # 角度修正
            if abs(self._yaw_angle) >= self.angle_threshold:
                if not self._rotate_reached:
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    self._car_reached = False
                    self._rotate_reached = False
                    self._publish_status(
                        f'repo2_approach: correcting angle '
                        f'{self._yaw_angle:.1f}°'
                    )
                    return
                self.get_logger().info(
                    f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
                )
            self._set_ring_detect(False)
            self.get_logger().info(
                f'码垛视觉微调完成, '
                f'ring d={self._ring_offset["distance"]:.1f}'
            )
            self.action_time = time.time()
            self.state = STATE_R2_DO
            return

        cmd = String()
        cmd.data = (
            f'CIRCLE_CENTRE '
            f'{self._ring_offset["offset_x"]:.1f} '
            f'{self._ring_offset["offset_y"]:.1f}'
        )
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._publish_status('repo2_approach: fine-tuning...')

    def _handle_repo2_do(self):
        """暂存区码垛放置 - 批次2叠在批次1上方"""
        elapsed = time.time() - self.action_time
        target_color = self.batch2_colors[self.current_material_idx]

        if elapsed < self.place_delay * 0.3:
            cmd = String()
            cmd.data = f'MOVE_REL 0 0 30'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay * 0.6:
            cmd = String()
            cmd.data = 'SERVO 1 200.0'
            self.pub_serial_cmd.publish(cmd)
        elif elapsed < self.place_delay:
            cmd = String()
            cmd.data = 'SERVO 1 180.0'
            self.pub_serial_cmd.publish(cmd)
        else:
            color_name = COLOR_NAMES.get(target_color, '?')
            target_ring = self.color_to_ring.get(target_color, 0)
            self.get_logger().info(
                f'码垛完成: {color_name}({target_color}) '
                f'叠放在环{target_ring}上方'
            )
            self._ring_move_sent = False
            self.state = STATE_R2_NEXT

        self._publish_status(
            f'repo2_do: elapsed={elapsed:.1f}s'
        )

    def _handle_repo2_next(self):
        """切换下一个码垛位, 或全部完成后回起点"""
        self.current_material_idx += 1

        if self.current_material_idx >= len(self.batch2_colors):
            # 码垛全部完成 → 回起点
            self.get_logger().info('码垛全部完成, 回起点')
            self._ring_move_sent = False
            self._send_navigate('return')
            self.state = STATE_GOTO_START
        else:
            target_color = self.batch2_colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            target_ring = self.color_to_ring.get(target_color, 0)
            self.get_logger().info(
                f'下一个码垛: {color_name}({target_color}) '
                f'→ 环{target_ring}'
            )
            self.approach_count = 0
            self._ring_move_sent = False
            self.state = STATE_R2_APPROACH

    # ================================================================
    #               阶段10: 回到起点 & 完成
    # ================================================================

    def _handle_goto_start(self):
        """导航回起点 (使用return导航点)"""
        if not self._car_reached and self._nav_start_time == 0.0:
            # 首次进入: 发送导航指令
            self._send_navigate('return')

        arrived = self._check_nav_arrived()
        self._publish_status('goto_start: navigating back...')

        if arrived:
            self.get_logger().info('回到起点, 任务完成!')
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
