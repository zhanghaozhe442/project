#!/usr/bin/env python3
"""
任务管理节点 - 编排整个搬运比赛流程

完整比赛流程 (对应状态机):

  阶段0 - 导航到二维码板:
    IDLE -> GOTO_QR (导航到二维码板位置)

  阶段0.5 - 导航到原料区:
    GOTO_QR (到达后触发扫码, 回调收到结果) -> GOTO_MATERIAL (导航到原料区转盘)

  阶段2 - 第一批次从转盘抓取 (3个物料):
    GOTO_MATERIAL -> B1_WAIT_TT -> B1_SEARCH -> B1_APPROACH -> B1_GRAB
    -> B1_NEXT (循环, 直到3个全抓完)

  阶段3 - 前往粗加工区放置:
    GOTO_PROC1 -> P1_APPROACH -> P1_DO -> P1_NEXT (循环3个位置)

  阶段4 - 粗加工区原地取回物料 (车已在粗加工区, 无需导航):
    PICK_RINGS (取回3个, 装上小车)

  阶段5 - 前往暂存区 + 放置:
    GOTO_REPO1 -> R1_APPROACH -> R1_DO -> R1_NEXT (循环3个位置)
    放置完毕后导航回原料区拿第二批

  阶段6 - 第二批次从转盘抓取:
    GOTO_MATERIAL -> B2_WAIT_TT -> B2_SEARCH -> B2_APPROACH -> B2_GRAB
    -> B2_NEXT (循环)

  阶段7 - 前往粗加工区放置:
    GOTO_PROC2 -> P2_APPROACH -> P2_DO -> P2_NEXT

  阶段7.5 - 粗加工区原地取回物料 (车已在粗加工区, 无需导航):
    PICK_RINGS2 (取回3个)

  阶段8 - 前往暂存区 + 码垛放置:
    GOTO_REPO2 -> R2_APPROACH -> R2_DO -> R2_NEXT
    (batch2同色物料叠放在batch1上方, 使用color_to_ring映射)

  阶段9 - 回到起点:
    GOTO_START -> ALL_DONE

导航路线: 起点→二维码板→原料区→粗加工区→(原地取回)→暂存区→原料区→粗加工区→(原地取回)→暂存区→起点

圆环操作核心逻辑:
  车到达区域后, 先用视觉将2号环(中间)居中(MOVE_REL步进补偿),
  然后发送 SELECT_RING {ring_pos} 告诉下位机塔吊操作第几个圆环,
  直接执行放置/取回动作。偏移数据持续发送给STM32但不阻塞状态切换。
  车上转盘自动旋转(1->2->3), 无需串口指令。

订阅:
  /camera/image_raw          - 主摄像头
  /qr_scan/result            - 二维码结果
  /serial_bridge/car_reached - STM32移动到位反馈
  /serial_bridge/crane_done  - STM32塔吊动作完毕反馈

发布:
  /task/status                - 任务状态文本
  /task/target_material       - 当前目标物料信息
  /serial_bridge/cmd          - 串口指令 (发给STM32)
  /material_detect/processed_image - 物料检测叠加图
  /material_detect/slots      - 物块槽位位置 (缺失槽用NaN, 6元素)
"""

import time
import math
import cv2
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

# --- 阶段0.5: 导航到原料区(转盘) ---
STATE_GOTO_MATERIAL = 'goto_material'        # 导航到原料区转盘

# --- 阶段1: 扫码 ---
STATE_IDLE = 'idle'

# --- 阶段2: 第一批次 - 从转盘抓取 ---
STATE_B1_WAIT_TT = 'b1_wait_turntable'      # 等转盘停稳
STATE_B1_SEARCH = 'b1_search'                # 查找目标颜色物料
STATE_B1_APPROACH = 'b1_approach'            # 微调对准
STATE_B1_GRAB = 'b1_grab'                    # 抓取
STATE_B1_NEXT = 'b1_next'                    # 切换到下一个物料

# --- 阶段3: 第一批次 - 前往粗加工区放置 ---
STATE_GOTO_PROC1 = 'goto_process_1'          # 导航到粗加工区
STATE_P1_APPROACH = 'place1_approach'        # 塔吊放置到圆环
STATE_P1_DO = 'place1_do'                    # 放置后等待稳定
STATE_P1_NEXT = 'place1_next'                # 切换到下一个位置

# --- 阶段4: 粗加工区原地取回物料 ---
STATE_PICK_RINGS = 'pick_rings'              # 塔吊取回三个物块

# --- 阶段5: 前往暂存区 + 放置 ---
STATE_GOTO_REPO1 = 'goto_repository_1'
STATE_R1_APPROACH = 'repo1_approach'        # 塔吊放置到暂存区圆环
STATE_R1_DO = 'repo1_do'                    # 放置后等待稳定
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

# --- 阶段7.5: 第二批次 - 粗加工区原地取回 ---
STATE_PICK_RINGS2 = 'pick_rings_2'           # 塔吊取回batch2三个物块

# --- 阶段8: 前往暂存区 + 码垛放置 ---
STATE_GOTO_REPO2 = 'goto_repository_2'
STATE_R2_APPROACH = 'repo2_approach'        # 塔吊码垛到同色圆环上方
STATE_R2_DO = 'repo2_do'                    # 码垛后等待稳定
STATE_R2_NEXT = 'repo2_next'                # 切换下一个码垛位

# --- 阶段9: 完成 ---
STATE_GOTO_START = 'goto_start'
STATE_ALL_DONE = 'all_done'

# 物块槽位记忆生效的状态 (原料区/转盘相关)
MATERIAL_SLOT_STATES = {
    STATE_GOTO_MATERIAL,
    STATE_B1_WAIT_TT, STATE_B1_SEARCH, STATE_B1_APPROACH,
    STATE_B1_GRAB, STATE_B1_NEXT,
    STATE_B2_WAIT_TT, STATE_B2_SEARCH, STATE_B2_APPROACH,
    STATE_B2_GRAB, STATE_B2_NEXT,
}

# 微调等待 car_reached 的防死锁超时 (秒)
FINE_TUNE_DEADLOCK_TIMEOUT = 20.0


class TaskManagerNode(Node):
    """搬运任务管理节点 - 编排完整比赛流程"""

    def __init__(self):
        super().__init__('task_manager_node')

        # ==================== 参数声明 ====================
        self.declare_parameter('approach_threshold', 5.0)  # mm (物料对准判定距离)
        self.declare_parameter('approach_confirm_frames', 5)
        self.declare_parameter('grab_delay_sec', 0.5)
        self.declare_parameter('place_delay_sec', 0.8)
        self.declare_parameter('material_roi', [0, 240, 640, 240])
        self.declare_parameter('turntable_roi', [0, 0, 640, 480])
        self.declare_parameter('turntable_stable_frames', 10)
        self.declare_parameter('turntable_settle_delay', 0.3)
        self.declare_parameter('min_material_area', 800)
        self.declare_parameter('nav_timeout_sec', 30.0)
        self.declare_parameter('fine_tune_timeout_sec', 30.0)
        self.declare_parameter('angle_threshold_deg', 2.0)
        self.declare_parameter('qr_search_step_mm', 50)   # 扫码搜索每次前进距离
        self.declare_parameter('qr_search_max', 10)       # 扫码搜索最大次数
        self.declare_parameter('vision_step_mm', 20)      # 视觉补偿MOVE_REL步长
        self.declare_parameter('vision_center_threshold_mm', 10.0)  # 居中判定阈值
        self.declare_parameter('rawdata_stream_window_sec', 2.0)  # RAWDATA数据流窗口(秒)

        # 相机内参 (用于物料检测像素->mm)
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
        self.declare_parameter('nav_material_area', [0, 0, 50])

        # 读取参数
        self.approach_threshold = self.get_parameter('approach_threshold').value
        self.approach_confirm_frames = self.get_parameter('approach_confirm_frames').value
        self.grab_delay = self.get_parameter('grab_delay_sec').value
        self.place_delay = self.get_parameter('place_delay_sec').value
        self.nav_timeout = self.get_parameter('nav_timeout_sec').value
        self.fine_tune_timeout = self.get_parameter('fine_tune_timeout_sec').value
        self.angle_threshold = self.get_parameter('angle_threshold_deg').value
        self.qr_search_step = self.get_parameter('qr_search_step_mm').value
        self.qr_search_max = self.get_parameter('qr_search_max').value
        self.vision_step = self.get_parameter('vision_step_mm').value
        self.vision_center_threshold = self.get_parameter(
            'vision_center_threshold_mm'
        ).value
        self.rawdata_stream_window = self.get_parameter(
            'rawdata_stream_window_sec'
        ).value

        mat_roi = self.get_parameter('material_roi').value
        tt_roi = self.get_parameter('turntable_roi').value

        # 导航目标 (区域编号: 0=起点, 1=二维码区, 2=原料区, 3=粗加工区, 4=暂存区)
        self.nav_targets = {
            0: self.get_parameter('nav_start_point').value,
            1: self.get_parameter('nav_qr_board').value,
            2: self.get_parameter('nav_material_area').value,
            3: self.get_parameter('nav_process_area').value,
            4: self.get_parameter('nav_repository').value,
        }

        # ==================== 模块初始化 ====================
        self.material_detector = MaterialDetector({
            'center_x': 320,
            'center_y': 240,
            'roi': mat_roi if len(mat_roi) == 4 else None,
            'min_area': self.get_parameter('min_material_area').value,
        })

        # 坐标转换器 (物料检测 像素->mm)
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

        # 颜色->暂存区圆环位置映射 (batch1放置时建立, batch2码垛时使用)
        self.color_to_ring = {}

        # 当前帧
        self._current_frame = None

        # STM32到位标志 (由回调设置)
        self._car_reached = False
        self._nav_start_time = 0.0

        # 塔吊指令状态
        self._goto_qr_nav_sent = False      # 导航到二维码板指令已发送
        self._qr_trigger_sent = False        # 扫码触发已发送
        self._qr_scan_trigger_time = 0.0     # 最近一次触发扫码的时间
        self._qr_search_count = 0            # 扫码搜索前进次数
        self._qr_search_moving = False       # 搜索前进中(等car_reached)
        self._crane_cmd_sent = False        # 塔吊指令已发送 (圆环操作)

        self._picking_rings = False          # 取回圆环模式标记
        self._picking_batch2 = False         # batch2取回标记
        self._fine_tune_start_time = 0.0     # 微调超时计时

        # 视觉微调状态 (ring检测)
        self._ring_offset = None             # 最新圆环偏移 {offset_x, offset_y, distance}
        self._ring_aligned = False           # 圆环对准标志
        self._ring_stable = False            # 环组稳定标志 (来自offset index10)
        self._ring_detect_enabled = False    # 圆环检测trigger状态
        self._vision_moving = False          # 视觉补偿MOVE_REL进行中
        self._target_ring_pos = 0            # 当前目标环号(1/2/3), 0=未指定
        self._material_search_count = 0      # 原料区搜索前进次数
        self._yaw_angle = 0.0               # 偏航角 (度)
        self._rotate_reached = False         # STM32旋转到位标志
        self._crane_done = False             # STM32塔吊动作完毕标志
        self._stream_circle_centre = False   # CIRCLE_CENTRE数据流开关
        self._stream_rawdata = False         # RAWDATA数据流开关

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
        self.sub_crane_done = self.create_subscription(
            Bool, '/serial_bridge/crane_done',
            self.crane_done_callback, 10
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
        self.pub_material_slots = self.create_publisher(
            Float64MultiArray, '/material_detect/slots', 10
        )
        self.pub_ring_trigger = self.create_publisher(
            Bool, '/ring_detect/trigger', 10
        )
        self.pub_qr_trigger = self.create_publisher(
            Bool, '/qr_scan/trigger', 10
        )

        # 状态机定时器 (30Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.state_machine_tick)

        # RAWDATA数据流定时器 (30Hz, 开关控制)
        self._stream_target_color = 0          # 数据流目标颜色
        self.rawdata_timer = self.create_timer(
            1.0 / 30.0, self._rawdata_stream_tick
        )

        # 物块槽位记忆定时器 (10Hz, 缺失槽用NaN)
        self.slots_timer = self.create_timer(0.1, self._material_slots_tick)

        self.get_logger().info('任务管理节点启动，等待二维码...')

    # ================================================================
    #                        回调函数
    # ================================================================

    def qr_result_callback(self, msg):
        """接收二维码扫描结果 (到达二维码板后触发)"""
        if self.state != STATE_GOTO_QR or not msg.detected:
            return

        self.get_logger().info(f'收到二维码结果: {msg.data}')

        # 重置搜索状态
        self._qr_search_moving = False
        self._qr_search_count = 0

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

        if not self.batch1_colors or not self.batch2_colors:
            self.get_logger().warn('任务码解析结果批次数组为空')
            self._publish_status('qr_empty_batch')
            return

        # 建立 颜色->暂存区圆环 映射 (batch1的放置位置就是暂存区位置)
        # batch2码垛时, 同色物料必须放在batch1同一圆环上方
        self.color_to_ring = {}
        for color, pos in zip(self.batch1_colors, self.batch1_positions):
            self.color_to_ring[color] = pos

        self.current_batch = 1
        self.current_material_idx = 0
        self.target_color_id = self.batch1_colors[0]
        self._picking_rings = False
        self._picking_batch2 = False

        target_name = COLOR_NAMES.get(self.target_color_id, '?')
        self.get_logger().info(
            f'任务码解析成功: '
            f'批次1颜色={self.batch1_colors} 位置={self.batch1_positions}, '
            f'批次2颜色={self.batch2_colors} 位置={self.batch2_positions}, '
            f'第一个目标={target_name}({self.target_color_id})'
        )

        # 发送任务码到STM32屏幕显示 (连发10帧防丢包)
        for i in range(10):
            cmd = String()
            cmd.data = f'QRCODE {msg.data}'
            self.pub_serial_cmd.publish(cmd)
            
        self.get_logger().info(f'已发送任务码到下位机: {msg.data}')

        # 导航到原料区(转盘), 到达后开始检测
        self._send_navigate(2)
        self.state = STATE_GOTO_MATERIAL

    def image_callback(self, msg):
        """接收摄像头图像"""
        try:
            self._current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def car_reached_callback(self, msg):
        """STM32车体/塔吊移动到位"""
        if msg.data:
            self._car_reached = True
            self.get_logger().info('收到车体到位信号')

    def rotate_reached_callback(self, msg):
        """STM32旋转到位"""
        if msg.data:
            self._rotate_reached = True
            self.get_logger().info('收到旋转到位信号')

    def crane_done_callback(self, msg):
        """STM32塔吊动作完毕 (抓取/放置完成)"""
        if msg.data:
            self._crane_done = True
            self.get_logger().info('收到塔吊动作完毕信号')

    def ring_offset_callback(self, msg):
        """接收圆环检测偏移 (用于视觉微调对准)

        消息格式:
          [0-3]: 质心 x, y, dist, yaw
          [4-9]: ring1_x, ring1_y, ring2_x, ring2_y, ring3_x, ring3_y
                 槽位 = 物理环号(左/中/右), 由ring_detect_node固定ID跟踪,
                 缺失环(被物块遮挡)对应槽位填NaN, 例: [NAN,2,3] / [1,2,NAN]

        根据视野中可见物理环的数量自动选择偏移和yaw:
          - 1环: 用该环单独质心 + ring_detect提供的yaw
          - 2环: 目标环缺失回退2号环 + 两环连线自行计算yaw
          - 3环: 用_target_ring_pos选的目标环 + ring_detect提供的yaw
        """
        if not self._ring_detect_enabled:
            return
        if len(msg.data) >= 3:
            if math.isnan(msg.data[0]) or math.isnan(msg.data[2]):
                self._ring_offset = None
                self._ring_aligned = False
                self._ring_stable = False
                return

            # 默认用质心 (msg.data[0:2])
            ox, oy = msg.data[0], msg.data[1]

            # 统计有几个环可见
            valid_rings = []
            for i in range(3):
                idx = 4 + i * 2
                if len(msg.data) >= idx + 2 and not math.isnan(msg.data[idx]):
                    valid_rings.append(i + 1)

            if len(valid_rings) == 2:
                # == 两环模式 ==
                # 槽位=物理环号(由ring_detect_node固定ID跟踪保证),
                # 目标环缺失回退2号环; 2号环也缺失 → 本帧不更新
                if self._target_ring_pos in (1, 2, 3):
                    rx, ry = self._get_target_ring_xy(msg)
                    if rx is not None:
                        ox, oy = rx, ry
                    else:
                        return
                else:
                    # 未指定目标 → 用总体质心
                    ox, oy = msg.data[0], msg.data[1]

                # yaw: 用两环连线自行计算 (覆盖ring_detect的yaw)
                centers = []
                for i in range(3):
                    idx = 4 + i * 2
                    if len(msg.data) >= idx + 2 and not math.isnan(msg.data[idx]):
                        centers.append((msg.data[idx], msg.data[idx + 1]))
                if len(centers) >= 2:
                    dx = centers[1][0] - centers[0][0]
                    dy = centers[1][1] - centers[0][1]
                    self._yaw_angle = math.degrees(math.atan2(dy, dx))

            elif len(valid_rings) >= 3:
                # == 三环模式 + 指定了目标环 → 选对应环的偏移 ==
                # 目标环缺失退回2号环; 2号环也缺失 → 本帧不更新
                if self._target_ring_pos in (1, 2, 3):
                    rx, ry = self._get_target_ring_xy(msg)
                    if rx is not None:
                        ox, oy = rx, ry
                    else:
                        return
                # yaw: 用 ring_detect 提供的
                if len(msg.data) >= 4 and not math.isnan(msg.data[3]):
                    self._yaw_angle = msg.data[3]
            else:
                # == 单环模式; 目标环缺失退回2号环, 2号环也缺失 → 本帧不更新 ==
                if self._target_ring_pos in (1, 2, 3):
                    rx, ry = self._get_target_ring_xy(msg)
                    if rx is not None:
                        ox, oy = rx, ry
                    else:
                        return
                if len(msg.data) >= 4 and not math.isnan(msg.data[3]):
                    self._yaw_angle = msg.data[3]

            dist = math.sqrt(ox ** 2 + oy ** 2)
            self._ring_offset = {
                'offset_x': ox,
                'offset_y': oy,
                'distance': dist,
            }
            self._ring_aligned = dist < self.approach_threshold

            # 三环整体稳定标志 (来自offset末尾 index10), 状态机据此决定放行
            self._ring_stable = False
            if len(msg.data) >= 11 and not math.isnan(msg.data[10]):
                self._ring_stable = msg.data[10] > 0

            # 数据流模式: 开关打开时自动发送CIRCLE_CENTRE (跟摄像头帧率)
            # 三环各发一帧, 供下位机收集三个环的坐标+id:
            #   CIRCLE_CENTRE ox oy ring_id stable (ring_id=1/2/3)
            # stable = 三环整体稳定标志(来自offset末尾 index10), 三帧带同一值
            if self._stream_circle_centre:
                stable = 0
                if len(msg.data) >= 11 and not math.isnan(msg.data[10]):
                    stable = 1 if msg.data[10] > 0 else 0
                # 对每个可见环各发一帧, 补满下位机 ring_scan_cam[0..2]
                for rid in valid_rings:
                    idx = 4 + (rid - 1) * 2
                    if len(msg.data) >= idx + 2 and not math.isnan(msg.data[idx]):
                        rx, ry = msg.data[idx], msg.data[idx + 1]
                        cmd = String()
                        cmd.data = (
                            f'CIRCLE_CENTRE {rx:.1f} {ry:.1f} '
                            f'{rid} {stable}'
                        )
                        self.pub_serial_cmd.publish(cmd)

                # 目标环缺失: 退回2号环坐标发送, 2号环也缺失则跳过本次发送
                if (self._target_ring_pos in (1, 2, 3)
                        and self._target_ring_pos not in valid_rings):
                    rx, ry = self._get_target_ring_xy(msg)
                    if rx is not None:
                        cmd = String()
                        cmd.data = (
                            f'CIRCLE_CENTRE {rx:.1f} {ry:.1f} '
                            f'{self._target_ring_pos} {stable}'
                        )
                        self.pub_serial_cmd.publish(cmd)

    def _get_target_ring_xy(self, msg):
        """取目标环坐标, 目标环缺失时退回2号环; 都缺失返回 (None, None)"""
        for rid in (self._target_ring_pos, 2):
            if rid in (1, 2, 3):
                idx = 4 + (rid - 1) * 2
                if len(msg.data) >= idx + 2 and not math.isnan(msg.data[idx]):
                    return msg.data[idx], msg.data[idx + 1]
        return None, None

    # ================================================================
    #                        导航辅助
    # ================================================================

    def _send_navigate(self, zone_id):
        """
        发送导航指令到STM32, 开始移动并重置到位标志

        :param zone_id: 区域编号 0=起点 1=二维码区 2=原料区 3=粗加工区 4=暂存区
        STM32 根据区域编号自行映射实际地图坐标, MOVE_ABS 只发索引。
        连发10帧防丢包 (间隔50ms)
        """
        for i in range(10):
            cmd = String()
            cmd.data = f'MOVE_ABS {zone_id}'
            self.pub_serial_cmd.publish(cmd)
            
        self._car_reached = False
        self._nav_start_time = time.time()
        zone_names = {0: '起点', 1: '二维码区', 2: '原料区', 3: '粗加工区', 4: '暂存区'}
        target = self.nav_targets.get(zone_id, [0, 0, 50])
        self.get_logger().info(
            f'导航 -> {zone_names.get(zone_id, zone_id)}: {target}'
        )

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

    def _set_ring_detect(self, enabled, target_ring=0):
        """开关圆环检测 (按需触发), target_ring指定目标环号(1/2/3)"""
        if enabled == self._ring_detect_enabled:
            # 已处于目标使能状态, 但仍更新目标环号
            # (goto 居中设 ring2 → approach 真实环号的衔接)
            if enabled and target_ring:
                self._target_ring_pos = target_ring
            return
        msg = Bool()
        msg.data = enabled
        self.pub_ring_trigger.publish(msg)
        self._ring_detect_enabled = enabled
        self._ring_offset = None
        self._ring_aligned = False
        self._ring_stable = False
        if enabled:
            self._rotate_reached = False
            self._target_ring_pos = target_ring
        if not enabled:
            self._yaw_angle = 0.0
            self._target_ring_pos = 0
        self.get_logger().info(
            f'圆环检测 {"开启" if enabled else "关闭"}'
            + (f', 目标环={target_ring}' if enabled and target_ring else '')
        )

    def _reset_crane(self):
        """重置塔吊完成标志 (进入抓取/放置动作前调用)"""
        self._crane_done = False

    def _approach_by_material(self, target_color):
        """
        基于物料颜色检测的视觉微调 (替代ring_detect)
        用于粗加工区取回和暂存区码垛时检测物块而非圆环。

        RAWDATA 数据流模式:
          首次进入打开 _stream_rawdata 开关, 发送完全交给
          _rawdata_stream_tick 定时器(30Hz, 带滤波平滑);
          放行条件: 收到下位机 car_reach
          (原 rawdata_stream_window 时间窗已注释, 放行条件统一为 car_reached)
          防死锁: 20s 超时强制放行。

        :param target_color: 目标颜色编号 (1-6)
        :return: True=收到car_reach(或超时强制), False=仍在发送中
        """
        # 首次进入: 打开RAWDATA数据流 + 计时
        if self._fine_tune_start_time == 0.0:
            self._fine_tune_start_time = time.time()
            self._stream_target_color = target_color
            self._stream_rawdata = True
            self._car_reached = False
            self.mat_filter.reset('material')
            self.get_logger().info(
                f'material_approach: 开启RAWDATA数据流 color={target_color}'
            )
            return False

        # 防死锁: 20s超时强制放行
        if time.time() - self._fine_tune_start_time > FINE_TUNE_DEADLOCK_TIMEOUT:
            self.get_logger().warn(
                f'material_approach 等待car_reach超时'
                f'({FINE_TUNE_DEADLOCK_TIMEOUT}s), 强制放行'
            )
            self._stream_rawdata = False
            self._stream_target_color = 0
            self._fine_tune_start_time = 0.0
            return True  # 超时强制完成

        # 放行条件: 收到car_reach (RAWDATA数据流持续发送供下位机微调)
        if not self._car_reached:
            self._publish_status(
                f'material_approach: RAWDATA流 color={target_color} '
                f'waiting car_reached...'
            )
            return False  # 数据流仍在发送, 等car_reach

        # 收到car_reach, 关闭数据流, 放行抓取/放置
        self._car_reached = False
        self._stream_rawdata = False
        self._stream_target_color = 0
        self._fine_tune_start_time = 0.0
        self.get_logger().info(
            f'material_approach: 收到car_reach, RAWDATA数据流完成 '
            f'color={target_color}'
        )
        return True

    def _rawdata_stream_tick(self):
        """RAWDATA数据流定时器 (30Hz) - 开关打开时每帧发送物料坐标"""
        if not self._stream_rawdata:
            return
        if self._current_frame is None:
            return
        if self._stream_target_color == 0:
            return

        target = self.material_detector.find_target(
            self._current_frame, self._stream_target_color
        )
        if target is None:
            return

        mm_result = self.coord_converter.material_contour_to_mm(
            target['contour'],
            self.material_detector.center_x,
            self.material_detector.center_y,
        )
        if mm_result is None:
            return

        x_mm_raw, y_mm_raw, z_mm_raw = mm_result

        # 滤波平滑 (指数加权移动平均, 抑制抖动)
        filtered = self.mat_filter.update('material', {
            'x': x_mm_raw, 'y': y_mm_raw, 'z': z_mm_raw
        })
        x_mm = filtered['x']
        y_mm = filtered['y']
        z_mm = filtered['z']

        cmd = String()
        cmd.data = f'RAWDATA {x_mm:.0f} {y_mm:.0f} {z_mm:.0f}'
        self.pub_serial_cmd.publish(cmd)

    def _material_slots_tick(self):
        """物块槽位位置定时发布 - 缺失槽用NaN (供状态机/下位机记忆)

        消息格式 (Float64MultiArray, 6元素, 按下标对应槽位):
          [slot1_x, slot1_y, slot2_x, slot2_y, slot3_x, slot3_y]
        某个槽位无物块(已抓走)时, 对应两元素填 NaN。
        固定ID跟踪保证: 1号消失后, 剩余物块仍上报槽2/槽3, 不重排。
        """
        msg = Float64MultiArray()
        msg.data = [float('nan')] * 6

        if (self.state in MATERIAL_SLOT_STATES
                and self._current_frame is not None):
            try:
                tracked, _ = self.material_detector.detect_slots(
                    self._current_frame
                )
            except Exception as e:
                self.get_logger().warn(f'物块槽位检测异常: {e}')
                tracked = []

            for m in tracked:
                sid = m.get('slot_id')
                if sid not in (1, 2, 3):
                    continue
                mm = self.coord_converter.material_contour_to_mm(
                    m['contour'],
                    self.material_detector.center_x,
                    self.material_detector.center_y,
                )
                if mm is None:
                    continue
                idx = (sid - 1) * 2
                msg.data[idx] = float(mm[0])
                msg.data[idx + 1] = float(mm[1])

        self.pub_material_slots.publish(msg)

    def _send_crane_execute(self, action):
        """发送CRANE_EXECUTE指令触发STM32执行塔吊动作, 连发10帧防丢包 (间隔50ms)

        [已停用] 抓取/放置改由下位机自行执行, 上位机只等 crane_done。
        所有调用点已注释, 函数保留备用。

        :param action: 0=放置, 1=抓取
        """
        for i in range(10):
            cmd = String()
            cmd.data = f'CRANE_EXECUTE {action}'
            self.pub_serial_cmd.publish(cmd)
            

    def _send_select_ring(self, ring_pos):
        """发送SELECT_RING指令 (告知下位机目标环位), 连发10帧防丢包"""
        for i in range(3):
            cmd = String()
            cmd.data = f'SELECT_RING {ring_pos}'
            self.pub_serial_cmd.publish(cmd)
            

    def _send_move_rel_offset(self, ox, oy):
        """根据偏移发送MOVE_REL补偿 (比例控制, 限幅到最大步长)

        按实际偏移量移动(限幅到vision_step), 避免固定步长在
        偏移落入[居中阈值, 步长)区间时不动的死锁。
        """
        max_step = self.vision_step
        dx = max(-max_step, min(max_step, ox))
        dy = max(-max_step, min(max_step, oy))
        # 极小死区防抖 (远小于居中阈值)
        if abs(dx) < 1.0:
            dx = 0
        if abs(dy) < 1.0:
            dy = 0
        if dx == 0 and dy == 0:
            return
        cmd = String()
        cmd.data = f'MOVE_REL {dx:.0f} {dy:.0f} 30'
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._vision_moving = True

    def _vision_center_ring2(self):
        """
        视觉补偿: 将2号环(中间)移到画面中心

        每次调用推进一步, 返回True=已居中, False=仍在补偿中。
        使用MOVE_REL步进, 等car_reached后再检测下一步。
        """
        # 等待上一步移动完成
        if self._vision_moving:
            if self._car_reached:
                self._vision_moving = False
                self._car_reached = False
            else:
                return False

        # 无检测数据 → 等待
        if self._ring_offset is None:
            return False

        ox = self._ring_offset['offset_x']
        oy = self._ring_offset['offset_y']
        dist = self._ring_offset['distance']

        if dist < self.vision_center_threshold:   ##可能加一个三环的判定
            return True

        # 发送补偿
        self._send_move_rel_offset(ox, oy)
        self._publish_status(
            f'vision_center: ring2 offset=({ox:.1f},{oy:.1f}) d={dist:.1f}'
        )
        return False

    def _vision_center_material(self):
        """
        视觉补偿: 将面积最大的可见物料移到画面中心

        每次调用推进一步, 返回True=已居中, False=未居中/未检测到。
        使用MOVE_REL步进, 等car_reached后再检测下一步。
        下半屏ROI下理想情况只有一个物料; 检到多个时选面积最大的
        (最突出/离相机最近), 只需检到1个即可工作, 少检到也不受影响。
        完全无物料可见时返回False等待, 不移动。
        """
        # 等待上一步移动完成
        #if self._vision_moving:
         #   if self._car_reached:
           #     self._vision_moving = False
            #    self._car_reached = False
            #else:
            #    return False

        if self._current_frame is None:
            return False

        # 检测所有可见物料 (不限定颜色, 内部已按面积阈值过滤)
        all_targets = self.material_detector.detect_all(self._current_frame)
        if not all_targets:
            return False  # 无任何物料可见, 等待

        # 选面积最大的物料作为居中目标 (鲁棒: 不依赖检到全部物料)
        target = max(all_targets, key=lambda m: m['area'])

        # 像素->mm (利用物料已知直径估算深度)
        mm_result = self.coord_converter.material_contour_to_mm(
            target['contour'],
            self.material_detector.center_x,
            self.material_detector.center_y,
        )
        if mm_result is None:
            return False

        x_mm, y_mm, _ = mm_result
        dist = math.sqrt(x_mm ** 2 + y_mm ** 2)

        if dist < self.vision_center_threshold:
            return True

        # 发送补偿
        self._send_move_rel_offset(x_mm, y_mm)
        self._publish_status(
            f'vision_center_mat: {target["color_name"]}({target["color_id"]}) '
            f'area={target["area"]} offset=({x_mm:.1f},{y_mm:.1f}) d={dist:.1f}'
        )
        return False

    # ================================================================
    #                      状态机主循环
    # ================================================================

    def state_machine_tick(self):
        """状态机分发器 (30Hz)"""

        # --- 阶段0/1: 导航到二维码板 + 扫码 ---
        if self.state == STATE_IDLE:
            self._state_idle()
        elif self.state == STATE_GOTO_QR:
            self._handle_goto_qr()
        elif self.state == STATE_GOTO_MATERIAL:
            self._handle_goto_material()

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

        # --- 阶段4: 粗加工区原地取回物料 ---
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

        # --- 阶段7.5: 第二批次粗加工区原地取回 ---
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
        """初始状态, 直接导航到二维码板"""
        self._publish_status('idle: starting, navigating to QR board')
        self._goto_qr_nav_sent = False
        self._qr_trigger_sent = False
        self._qr_scan_trigger_time = 0.0
        self._qr_search_count = 0
        self._qr_search_moving = False
        self.state = STATE_GOTO_QR

    def _trigger_qr_scan(self):
        """触发一次扫码并记录时间"""
        msg = Bool()
        msg.data = True
        self.pub_qr_trigger.publish(msg)
        self._qr_scan_trigger_time = time.time()

    def _handle_goto_qr(self):
        """导航到二维码板, 到达后触发扫码; 扫不到则向前爬步搜索"""
        if not self._goto_qr_nav_sent:
            self._send_navigate(1)
            self._goto_qr_nav_sent = True

        arrived = self._check_nav_arrived()

        if not arrived:
            self._publish_status('goto_qr: navigating to QR board...')
            return

        # 首次到达 → 触发扫码
        if not self._qr_trigger_sent:
            self._qr_trigger_sent = True
            self._trigger_qr_scan()
            self.get_logger().info('到达二维码板位置, 已触发扫码, 等待结果...')
            self._publish_status('goto_qr: arrived, scanning QR code...')
            return

        # 搜索前进中 → 等车停稳后重新触发扫码
        if self._qr_search_moving:
            if self._car_reached:
                self._qr_search_moving = False
                self._car_reached = False
                self._trigger_qr_scan()
                self.get_logger().info(
                    f'搜索前进到位, 重新扫码 '
                    f'({self._qr_search_count}/{self.qr_search_max})'
                )
                self._publish_status(
                    f'goto_qr: re-scan after search '
                    f'{self._qr_search_count}/{self.qr_search_max}'
                )
            return

        # 等待扫码结果, 超时则向前爬一步
        elapsed = time.time() - self._qr_scan_trigger_time
        if elapsed > 6.0:
            if self._qr_search_count >= self.qr_search_max:
                self.get_logger().error(
                    f'二维码搜索{self.qr_search_max}次仍未扫到, 放弃'
                )
                self._publish_status('goto_qr: QR search exhausted!')
                return

            self._qr_search_count += 1
            cmd = String()
            cmd.data = f'MOVE_REL {self.qr_search_step} 0 30'
            self.pub_serial_cmd.publish(cmd)
            self._car_reached = False
            self._qr_search_moving = True
            self.get_logger().info(
                f'扫码超时, 向前搜索 {self.qr_search_step}mm '
                f'({self._qr_search_count}/{self.qr_search_max})'
            )
            self._publish_status(
                f'goto_qr: searching forward '
                f'{self._qr_search_count}/{self.qr_search_max}'
            )

    def _handle_goto_material(self):
        """导航到原料区 + 视觉搜索(物料可见才继续)"""
        arrived = self._check_nav_arrived()
        if not arrived:
            self._publish_status('goto_material: navigating to turntable...')
            return

        # 搜索前进中 → 等车停稳后重新检测
        if self._vision_moving:
            if self._car_reached:
                self._vision_moving = False
                self._car_reached = False
            else:
                return

        # 检查是否有任意物料可见 (detect_all, 不限定颜色)
        if self._current_frame is not None:
            all_targets = self.material_detector.detect_all(
                self._current_frame
            )
            if all_targets:
                self.get_logger().info(
                    f'到达原料区, 检测到{len(all_targets)}个物料, '
                    f'开始批次{self.current_batch}'
                )
                self._material_search_count = 0
                self.turntable_monitor.reset()
                self.approach_count = 0
                self.material_detector.slot_tracker.reset()
                if self.current_batch == 1:
                    self.state = STATE_B1_WAIT_TT
                else:
                    self.state = STATE_B2_WAIT_TT
                return

        # 物料不可见, 向前搜索
        if self._material_search_count >= self.qr_search_max:
            self.get_logger().warn('原料区搜索超限, 强制继续')
            self._material_search_count = 0
            self.turntable_monitor.reset()
            self.approach_count = 0
            self.material_detector.slot_tracker.reset()
            if self.current_batch == 1:
                self.state = STATE_B1_WAIT_TT
            else:
                self.state = STATE_B2_WAIT_TT
            return

        self._material_search_count += 1
        cmd = String()
        cmd.data = f'MOVE_REL {self.qr_search_step} 0 30'
        self.pub_serial_cmd.publish(cmd)
        self._car_reached = False
        self._vision_moving = True
        self.get_logger().info(
            f'原料区未检测到物料, 向前搜索 '
            f'({self._material_search_count}/{self.qr_search_max})'
        )

    # ================================================================
    #           阶段2/6: 从转盘抓取物料 (批次1和批次2共用)
    # ================================================================

    def _handle_wait_turntable(self):
        """等转盘停稳 + 视觉居中物料 (批次1/2共用)

        转盘还在转时车不动(只观察), 避免车自身移动污染帧差停稳检测;
        转盘停稳(settled)后车才追物料居中; settled且centered同时满足才
        跳SEARCH, 跳出去不再回来 = 到位锁死。
        """
        if self._current_frame is None:
            return

        settled = self.turntable_monitor.update(self._current_frame)

        # 转盘停稳后车才追物料居中; 还在转时车不动, 保证settled检测干净
        centered = False
        if settled:
            centered = self._vision_center_material()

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
            f'{self.turntable_monitor.motion_ratio:.3f} '
            f'settled={settled} centered={centered}'
        )

        if settled and centered:
            self.get_logger().info(
                f'转盘停稳且物料居中, 到位锁死, 开始查找: '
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
            self._car_reached = False
            self._fine_tune_start_time = 0.0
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
        """微调对准目标物料 - 像素->mm转换后发送RAWDATA给STM32 (批次1/2共用)"""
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

        # 像素->mm转换 (利用物料已知直径50mm估算深度)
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

        # 发送RAWDATA给STM32 (x, y, z 三维坐标mm, 物块抓取用RAWDATA)
        cmd = String()
        cmd.data = f'RAWDATA {x_mm:.0f} {y_mm:.0f} {z_mm:.0f}'
        self.pub_serial_cmd.publish(cmd)

        # 发布目标信息 (mm坐标)
        target_msg = Float64MultiArray()
        target_msg.data = [
            x_mm, y_mm, z_mm, distance_mm,
            float(self.target_color_id),
        ]
        self.pub_target.publish(target_msg)

        # 绘制状态
        cv2.putText(display,
                    f"d={distance_mm:.1f}mm z={z_mm:.0f}mm",
                    (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        self._publish_image(display)
        self._publish_status(
            f'b{self.current_batch}_approach: '
            f'd={distance_mm:.1f}mm z={z_mm:.0f}mm'
        )

        # 微调超时计时 (首次进入)
        if self._fine_tune_start_time == 0.0:
            self._fine_tune_start_time = time.time()

        # 放行条件: 收到下位机 car_reach (RAWDATA数据流持续发送供微调)
        # 防死锁: 20s超时强制放行
        if not self._car_reached:
            if time.time() - self._fine_tune_start_time > FINE_TUNE_DEADLOCK_TIMEOUT:
                self.get_logger().warn(
                    f'b{self.current_batch}_approach 等待car_reach超时'
                    f'({FINE_TUNE_DEADLOCK_TIMEOUT}s), 强制抓取'
                )
            else:
                self._publish_status(
                    f'b{self.current_batch}_approach: '
                    f'streaming RAWDATA, waiting car_reached...'
                )
                return  # RAWDATA数据流保持发送

        # 收到car_reach (或超时强制), 放行抓取
        self._car_reached = False
        self._fine_tune_start_time = 0.0
        self.get_logger().info(
            f'物料对准, 开始抓取 '
            f'(x={x_mm:.1f}, y={y_mm:.1f}, z={z_mm:.0f}mm)'
        )
        self.action_time = time.time()
        # 抓取由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(1))
        self._reset_crane()
        if self.current_batch == 1:
            self.state = STATE_B1_GRAB
        else:
            self.state = STATE_B2_GRAB

    def _handle_grab(self):
        """执行抓取动作 (批次1/2共用, 场地转盘->车上)
        夹爪由下位机自己控制, 上位机只等crane_done信号确认
        """
        if not self._crane_done:
            self._publish_status(
                f'b{self.current_batch}_grab: '
                f'#{self.current_material_idx+1} waiting crane_done...'
            )
            return
        
        if self._picking_rings:
            self.current_material_idx += 1
            self._picking_rings = False
            batch_label = 2 if self._picking_batch2 else 1
            self.get_logger().info(
                f'取回圆环 #{self.current_material_idx}/3 完成 '
                f'(批次{batch_label})'
            )
            if self._picking_batch2:
                self.state = STATE_PICK_RINGS2
            else:
                self.state = STATE_PICK_RINGS
        else:
            self.get_logger().info(
                f'批次{self.current_batch} '
                f'第{self.current_material_idx+1}个物料抓取完成'
            )
            if self.current_batch == 1:
                self.state = STATE_B1_NEXT
            else:
                self.state = STATE_B2_NEXT

    def _handle_next_material(self):
        """切换下一个物料或进入放置阶段 (批次1/2共用)"""
        self.current_material_idx += 1
        colors, positions = self._get_batch_data()

        if self.current_material_idx >= len(colors):
            self.get_logger().info(
                f'批次{self.current_batch} 抓取完成, 前往粗加工区'
            )
            self.current_material_idx = 0
            self._crane_cmd_sent = False
            self._send_navigate(3)
            if self.current_batch == 1:
                self.state = STATE_GOTO_PROC1
            else:
                self.state = STATE_GOTO_PROC2
        else:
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
        """导航到粗加工区 + 视觉ring2居中"""
        arrived = self._check_nav_arrived()
        if not arrived:
            self._publish_status(
                f'goto_process_{self.current_batch}: navigating...'
            )
            return

        # 到达后开启ring检测, 目标ring2(中间环)
        if not self._ring_detect_enabled:
            self._set_ring_detect(True, target_ring=2)
            self.get_logger().info(
                f'到达粗加工区, 开始ring2视觉居中 '
                f'(批次{self.current_batch})'
            )

        centered = self._vision_center_ring2()
        if not centered:
            self._publish_status(
                f'goto_process_{self.current_batch}: centering ring2...'
            )
            return

        self.get_logger().info(
            f'粗加工区ring2居中完成, 开始放置批次{self.current_batch}'
        )
        self.current_material_idx = 0
        self._crane_cmd_sent = False
        if self.current_batch == 1:
            self.state = STATE_P1_APPROACH
        else:
            self.state = STATE_P2_APPROACH
        
    def _handle_place_approach(self):   #数据流发送在这个状态
        """
        放置到圆环 - SELECT_RING选环 + CIRCLE_CENTRE数据流 + 角度修正
        数据流: ring_offset_callback每帧自动发送CIRCLE_CENTRE (开关控制)
        """
        colors, positions = self._get_batch_data()
        ring_pos = positions[self.current_material_idx]
        color_name = COLOR_NAMES.get(
            colors[self.current_material_idx], '?'
        )

        # --- 第一tick: 选环 + 开启检测 + 清旧数据 ---
        if not self._crane_cmd_sent:
            self._send_select_ring(ring_pos)
            self._crane_cmd_sent = True
            self._set_ring_detect(True, target_ring=ring_pos)
            self._ring_offset = None              # 强制清旧数据, 等首帧新鲜数据
            self._stream_circle_centre = False     # 首帧到达后才开
            self._fine_tune_start_time = 0.0
            self._car_reached = False              # 清旧标志, 等新鲜car_reach
            self.get_logger().info(
                f'place{self.current_batch}: 塔吊放置到环{ring_pos}, '
                f'{color_name}'
            )
            self._publish_status(
                f'place{self.current_batch}_approach: '
                f'crane placing to ring {ring_pos}'
            )
            return

        # --- 等首帧新鲜ring_offset ---
        if self._ring_offset is None:
            self._publish_status(
                f'place{self.current_batch}_approach: '
                f'waiting for fresh ring detect...'
            )
            return

        # --- 首帧到达, 开启CIRCLE_CENTRE数据流 ---
        self._stream_circle_centre = True
        
        # 偏航角>5°时发送ROTATE修正
        if abs(self._yaw_angle) > 5.0:
            if not self._rotate_reached:
                for j in range(3):
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    
                self._rotate_reached = False
                self._publish_status(
                    f'place{self.current_batch}_approach: '
                    f'correcting angle {self._yaw_angle:.1f}°'
                )
                return  # 数据流继续, 等ROTATE完成
            self.get_logger().info(
                f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
            )

        # --- 放行条件: 收到下位机car_reach (CIRCLE_CENTRE数据流持续发送供微调) ---
        # 原三环稳定门控 _ring_stable 已注释, 放行条件统一为 car_reached
        # 防死锁: 20s超时强制放行
        if not self._car_reached:
            if self._fine_tune_start_time == 0.0:
                self._fine_tune_start_time = time.time()
            elif time.time() - self._fine_tune_start_time > FINE_TUNE_DEADLOCK_TIMEOUT:
                self.get_logger().warn(
                    f'place{self.current_batch}_approach 等待car_reach超时'
                    f'({FINE_TUNE_DEADLOCK_TIMEOUT}s), 强制放行'
                )
            else:
                self._publish_status(
                    f'place{self.current_batch}_approach: '
                    f'streaming, waiting car_reached...'
                )
                return  # 数据流保持打开, 下一tick继续等

        # --- 收到car_reach (或超时强制), 关闭数据流 ---
        # 放置由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(0))
        self._car_reached = False
        self._stream_circle_centre = False
        self._set_ring_detect(False)
        self._crane_cmd_sent = False
        self._fine_tune_start_time = 0.0
        self.action_time = time.time()
        self._reset_crane()
        if self.current_batch == 1:
            self.state = STATE_P1_DO
        else:
            self.state = STATE_P2_DO

    def _handle_place_do(self):
        """放置后等待稳定 + 塔吊完毕信号, 然后切换下一个"""
        elapsed = time.time() - self.action_time
        if elapsed < self.place_delay:
            self._publish_status(
                f'place{self.current_batch}_do: '
                f'settling {elapsed:.1f}s'
            )
            return

        if not self._crane_done:
            self._publish_status(
                f'place{self.current_batch}_do: '
                f'waiting crane_done...'
            )
            return

        if self.current_batch == 1:
            self.state = STATE_P1_NEXT
        else:
            self.state = STATE_P2_NEXT

    def _handle_place_next(self):
        """切换下一个放置位置或进入下一阶段"""
        self.current_material_idx += 1
        colors, positions = self._get_batch_data()

        if self.current_material_idx >= len(positions):
            self.get_logger().info(
                f'批次{self.current_batch} 粗加工区放置完成, 原地取回物料'
            )
            self.current_material_idx = 0
            self._crane_cmd_sent = False
            if self.current_batch == 1:
                self.state = STATE_PICK_RINGS
            else:
                self.state = STATE_PICK_RINGS2
        else:
            target_pos = positions[self.current_material_idx]
            target_color = colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'下一个放置: 位置{target_pos}, '
                f'{color_name}({target_color})'
            )
            self.approach_count = 0
            self._crane_cmd_sent = False
            if self.current_batch == 1:
                self.state = STATE_P1_APPROACH
            else:
                self.state = STATE_P2_APPROACH

    # ================================================================
    #               阶段4: 粗加工区原地取回物料
    # ================================================================

    def _handle_pick_rings(self):
        """
        取回粗加工区圆环上的物块 (批次1)
        改用物料颜色检测(不依赖圆环), 放置后圆环特征被物块遮挡。
        按任务码颜色顺序取回3个物块, 颜色筛选增强鲁棒性。
        """
        if self.current_material_idx >= 3:
            self.get_logger().info('三个物块已取回, 前往暂存区')
            self._picking_rings = False
            self._crane_cmd_sent = False
            self._send_navigate(4)
            self.state = STATE_GOTO_REPO1
            return

        colors, positions = self._get_batch_data()
        ring_pos = positions[self.current_material_idx]
        target_color = colors[self.current_material_idx]

        if not self._crane_cmd_sent:
            self._send_select_ring(ring_pos)
            self._crane_cmd_sent = True
            self._fine_tune_start_time = 0.0
            self.get_logger().info(
                f'pick_rings: 从环{ring_pos}取回 '
                f'#{self.current_material_idx+1}/3 '
                f'颜色={COLOR_NAMES.get(target_color, "?")}({target_color})'
            )
            self._publish_status(
                f'pick_rings: crane picking from ring {ring_pos} '
                f'color={target_color}'
            )
            return

        # 基于物料颜色检测进行微调 (替代ring_detect)
        aligned = self._approach_by_material(target_color)
        if not aligned:
            return

        # 微调完成; 抓取由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(1))
        self._picking_rings = True
        self._crane_cmd_sent = False
        self._fine_tune_start_time = 0.0
        self.action_time = time.time()
        self._reset_crane()
        self.state = STATE_B1_GRAB

    # ================================================================
    #          阶段5: 前往暂存区 + 放置批次1物料
    # ================================================================

    def _handle_goto_repo1(self):
        """导航到暂存区 + 视觉ring2居中 (批次1)"""
        arrived = self._check_nav_arrived()
        if not arrived:
            self._publish_status('goto_repo1: navigating...')
            return

        # 到达后开启ring检测, 目标ring2(中间环)
        if not self._ring_detect_enabled:
            self._set_ring_detect(True, target_ring=2)
            self.get_logger().info('到达暂存区, 开始ring2视觉居中')

        centered = self._vision_center_ring2()
        if not centered:
            self._publish_status('goto_repo1: centering ring2...')
            return

        self.get_logger().info('暂存区ring2居中完成, 开始放置批次1物料')
        self.current_material_idx = 0
        self._crane_cmd_sent = False
        self.state = STATE_R1_APPROACH

    def _handle_repo1_approach(self):
        """暂存区放置 - 批次1, SELECT_RING选环 + CIRCLE_CENTRE数据流 + 角度修正"""
        ring_pos = self.batch1_positions[self.current_material_idx]
        color_name = COLOR_NAMES.get(
            self.batch1_colors[self.current_material_idx], '?'
        )

        # --- 第一tick: 选环 + 开启检测 + 清旧数据 ---
        if not self._crane_cmd_sent:
            self._send_select_ring(ring_pos)
            self._crane_cmd_sent = True
            self._set_ring_detect(True, target_ring=ring_pos)
            self._ring_offset = None              # 强制清旧数据, 等首帧新鲜数据
            self._stream_circle_centre = False     # 首帧到达后才开
            self._fine_tune_start_time = 0.0
            self._car_reached = False              # 清旧标志, 等新鲜car_reach
            self.get_logger().info(
                f'repo1: 塔吊放置到环{ring_pos}, {color_name}'
            )
            self._publish_status(
                f'repo1_approach: crane placing to ring {ring_pos}'
            )
            return

        # --- 等首帧新鲜ring_offset ---
        if self._ring_offset is None:
            self._publish_status('repo1_approach: waiting for fresh ring detect...')
            return

        # --- 首帧到达, 开启CIRCLE_CENTRE数据流 ---
        self._stream_circle_centre = True

        # 偏航角>5°时发送ROTATE修正
        if abs(self._yaw_angle) > 5.0:
            if not self._rotate_reached:
                for j in range(3):
                    cmd2 = String()
                    cmd2.data = f'ROTATE {-self._yaw_angle:.0f} 30'
                    self.pub_serial_cmd.publish(cmd2)
                    
                self._rotate_reached = False
                self._publish_status(
                    f'repo1_approach: correcting angle '
                    f'{self._yaw_angle:.1f}°'
                )
                return  # 数据流继续, 等ROTATE完成
            self.get_logger().info(
                f'角度修正完成, 原偏航={self._yaw_angle:.1f}°'
            )

        # --- 放行条件: 收到下位机car_reach (CIRCLE_CENTRE数据流持续发送供微调) ---
        # 原三环稳定门控 _ring_stable 已注释, 放行条件统一为 car_reached
        # 防死锁: 20s超时强制放行
        if not self._car_reached:
            if self._fine_tune_start_time == 0.0:
                self._fine_tune_start_time = time.time()
            elif time.time() - self._fine_tune_start_time > FINE_TUNE_DEADLOCK_TIMEOUT:
                self.get_logger().warn(
                    f'repo1_approach 等待car_reach超时'
                    f'({FINE_TUNE_DEADLOCK_TIMEOUT}s), 强制放行'
                )
            else:
                self._publish_status(
                    f'repo1_approach: streaming, waiting car_reached...'
                )
                return  # 数据流保持打开, 下一tick继续等

        # --- 收到car_reach (或超时强制), 关闭数据流 ---
        # 放置由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(0))
        self._car_reached = False
        self._stream_circle_centre = False
        self._set_ring_detect(False)
        self._crane_cmd_sent = False
        self._fine_tune_start_time = 0.0
        self.action_time = time.time()
        self._reset_crane()
        self.state = STATE_R1_DO

    def _handle_repo1_do(self):
        """暂存区放置后等待稳定 + 塔吊完毕信号 - 批次1"""
        elapsed = time.time() - self.action_time
        if elapsed < self.place_delay:
            self._publish_status(
                f'repo1_do: settling {elapsed:.1f}s'
            )
            return

        if not self._crane_done:
            self._publish_status(
                'repo1_do: waiting crane_done...'
            )
            return

        color_name = COLOR_NAMES.get(
            self.batch1_colors[self.current_material_idx], '?'
        )
        ring_pos = self.batch1_positions[self.current_material_idx]
        self.get_logger().info(
            f'暂存区放置完成: 环{ring_pos}, {color_name}'
        )
        self._crane_cmd_sent = False
        self.state = STATE_R1_NEXT

    def _handle_repo1_next(self):
        """切换暂存区下一个位置, 或全部完成后回转盘拿批次2"""
        self.current_material_idx += 1

        if self.current_material_idx >= len(self.batch1_positions):
            self.get_logger().info(
                '暂存区批次1放置完成, 导航回原料区拿第二批'
            )
            self._set_ring_detect(False)
            self.current_batch = 2
            self.current_material_idx = 0
            self._crane_cmd_sent = False
            self.target_color_id = self.batch2_colors[0]
            target_name = COLOR_NAMES.get(self.target_color_id, '?')
            self.get_logger().info(
                f'开始批次2: 第一个目标={target_name}'
                f'({self.target_color_id})'
            )
            self._send_navigate(2)
            self.state = STATE_GOTO_MATERIAL
        else:
            target_pos = self.batch1_positions[self.current_material_idx]
            target_color = self.batch1_colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            self.get_logger().info(
                f'暂存区下一个: 位置{target_pos}, '
                f'{color_name}({target_color})'
            )
            self.approach_count = 0
            self._crane_cmd_sent = False
            self.state = STATE_R1_APPROACH

    # ================================================================
    #       阶段7.5: 第二批次 - 粗加工区原地取回
    # ================================================================

    def _handle_pick_rings2(self):
        """
        取回粗加工区圆环上的物块 (批次2)
        改用物料颜色检测(不依赖圆环), 放置后圆环特征被物块遮挡。
        按任务码颜色顺序取回3个物块。
        """
        if self.current_material_idx >= 3:
            self.get_logger().info('批次2三个物块已取回, 前往暂存区码垛')
            self._picking_rings = False
            self._crane_cmd_sent = False
            self._send_navigate(4)
            self.state = STATE_GOTO_REPO2
            return

        colors, positions = self._get_batch_data()
        ring_pos = positions[self.current_material_idx]
        target_color = colors[self.current_material_idx]

        if not self._crane_cmd_sent:
            self._send_select_ring(ring_pos)
            self._crane_cmd_sent = True
            self._fine_tune_start_time = 0.0
            self.get_logger().info(
                f'pick_rings2: 从环{ring_pos}取回 '
                f'#{self.current_material_idx+1}/3 '
                f'颜色={COLOR_NAMES.get(target_color, "?")}({target_color})'
            )
            self._publish_status(
                f'pick_rings2: crane picking from ring {ring_pos} '
                f'color={target_color}'
            )
            return

        # 基于物料颜色检测进行微调 (替代ring_detect)
        aligned = self._approach_by_material(target_color)
        if not aligned:
            return

        # 微调完成; 抓取由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(1))
        self._picking_rings = True
        self._picking_batch2 = True
        self._crane_cmd_sent = False
        self._fine_tune_start_time = 0.0
        self.action_time = time.time()
        self._reset_crane()
        self.state = STATE_B2_GRAB

    # ================================================================
    #       阶段8: 前往暂存区 + 码垛放置批次2
    # ================================================================

    def _handle_goto_repo2(self):
        """导航到暂存区 + 视觉ring2居中 (批次2码垛)"""
        arrived = self._check_nav_arrived()
        if not arrived:
            self._publish_status('goto_repo2: navigating...')
            return

        # 到达后开启ring检测, 目标ring2(中间环)
        if not self._ring_detect_enabled:
            self._set_ring_detect(True, target_ring=2)
            self.get_logger().info('到达暂存区, 开始ring2视觉居中(码垛)')

        centered = self._vision_center_ring2()
        if not centered:
            self._publish_status('goto_repo2: centering ring2...')
            return

        self.get_logger().info('暂存区ring2居中完成, 开始批次2码垛放置')
        self.current_material_idx = 0
        self._crane_cmd_sent = False
        self.state = STATE_R2_APPROACH

    def _handle_repo2_approach(self):
        """
        暂存区码垛 - 批次2
        SELECT_RING选环 + 物料颜色检测视觉微调(替代ring_detect)
        根据color_to_ring映射, 同色物料叠放在batch1的圆环位置
        """
        target_color = self.batch2_colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')
        target_ring = self.color_to_ring.get(target_color, 0)

        if not self._crane_cmd_sent:
            self._send_select_ring(target_ring)
            self._crane_cmd_sent = True
            self._fine_tune_start_time = 0.0
            self.get_logger().info(
                f'repo2: 塔吊码垛到环{target_ring}, {color_name}'
            )
            self._publish_status(
                f'repo2_approach: crane stacking to ring {target_ring} '
                f'color={target_color}'
            )
            return

        # 基于物料颜色检测进行微调 (替代ring_detect)
        aligned = self._approach_by_material(target_color)
        if not aligned:
            return

        # 微调完成; 放置由下位机自行执行, 上位机不再发 CRANE_EXECUTE
        # (原: self._send_crane_execute(0))
        self._crane_cmd_sent = False
        self._fine_tune_start_time = 0.0
        self.action_time = time.time()
        self._reset_crane()
        self.state = STATE_R2_DO

    def _handle_repo2_do(self):
        """码垛后等待稳定 + 塔吊完毕信号 - 批次2"""
        elapsed = time.time() - self.action_time
        if elapsed < self.place_delay:
            self._publish_status(
                f'repo2_do: settling {elapsed:.1f}s'
            )
            return

        if not self._crane_done:
            self._publish_status(
                'repo2_do: waiting crane_done...'
            )
            return

        target_color = self.batch2_colors[self.current_material_idx]
        color_name = COLOR_NAMES.get(target_color, '?')
        target_ring = self.color_to_ring.get(target_color, 0)
        self.get_logger().info(
            f'码垛完成: {color_name}({target_color}) '
            f'叠放在环{target_ring}上方'
        )
        self._crane_cmd_sent = False
        self.state = STATE_R2_NEXT

    def _handle_repo2_next(self):
        """切换下一个码垛位, 或全部完成后回起点"""
        self.current_material_idx += 1

        if self.current_material_idx >= len(self.batch2_colors):
            self.get_logger().info('码垛全部完成, 回起点')
            self._set_ring_detect(False)
            self._crane_cmd_sent = False
            self._send_navigate(0)
            self.state = STATE_GOTO_START
        else:
            target_color = self.batch2_colors[self.current_material_idx]
            color_name = COLOR_NAMES.get(target_color, '?')
            target_ring = self.color_to_ring.get(target_color, 0)
            self.get_logger().info(
                f'下一个码垛: {color_name}({target_color}) '
                f'-> 环{target_ring}'
            )
            self.approach_count = 0
            self._crane_cmd_sent = False
            self.state = STATE_R2_APPROACH

    # ================================================================
    #               阶段9: 回到起点 & 完成
    # ================================================================

    def _handle_goto_start(self):
        """导航回起点 (导航已由 _handle_repo2_next 发出)"""
        arrived = self._check_nav_arrived()
        if not arrived:
            self._publish_status('goto_start: navigating back...')
            return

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
