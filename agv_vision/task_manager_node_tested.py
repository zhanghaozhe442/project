#!/usr/bin/env python3
"""完整任务状态机；可从当前目录直接 python3 task_manager_node_tested.py 运行。

原料区: merge_turntable_loop_seq.MergeTurntableLoop
粗加工: test_ring_place_grab.RingPlaceGrabTest (按指令码颜色/位置顺序放置，按任务颜色顺序抓回)
暂存区第一轮: test_ring_place.RingPlaceTest (二维码颜色/环位映射)
暂存区第二轮: test_stack_place.StackPlaceTask

仅复用步骤函数，不调用脚本的 run() 或打开硬件；相机和串口由 ROS 节点提供。
"""

import importlib
import os
from pathlib import Path
import sys
import time

# 直接从 agv_vision/ 目录运行时，优先加载外层完整包，避免命中内层旧副本。
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2
import rclpy
from std_msgs.msg import String

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
# from agv_interfaces.msg import QRResult  # 二维码识别暂时停用
from agv_vision.ring_shift_protocol import RingShiftBridgeMixin
from agv_vision.ring_shift_controller import SHIFT_DEFAULTS, gate_visual
from agv_vision.mcu_heartbeat import HeartbeatTaskMixin, HEARTBEAT_DEFAULTS
from agv_vision.screen_start import SCREEN_START_DEFAULTS, screen_start_qos
from agv_vision.qr_detector import QRDetector

STATE_IDLE = 'idle'
STATE_GOTO_QR = 'goto_qr'
STATE_GOTO_MATERIAL = 'goto_material'
STATE_GOTO_PROC1 = 'goto_process_1'
STATE_GOTO_PROC2 = 'goto_process_2'
STATE_GOTO_REPO1 = 'goto_repository_1'
STATE_GOTO_REPO2 = 'goto_repository_2'
STATE_GOTO_START = 'goto_start'
STATE_ALL_DONE = 'all_done'


def load_tested_modules(directory=''):
    """支持源码目录和 colcon 安装目录，也允许参数指定脚本目录。"""
    candidates = [Path(directory)] if directory else [
        Path(__file__).resolve().parents[1] / 'test',
    ]
    if not directory:
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(Path(get_package_share_directory('agv_vision')) / 'tested_scripts')
        except (ImportError, LookupError):
            pass
    names = ('merge_turntable_loop_seq', 'test_ring_place_grab',
             'test_ring_place', 'test_stack_place')
    for folder in candidates:
        if all((folder / (name + '.py')).is_file() for name in names):
            sys.path.insert(0, str(folder))
            return tuple(importlib.import_module(name) for name in names)
    raise RuntimeError('找不到已测脚本，请设置 tested_scripts_dir: ' + str(candidates))


class BridgeProtocol(RingShiftBridgeMixin):
    """让测试步骤通过已有串口桥发命令，不直接占用串口。"""

    def __init__(self, node):
        self.node = node
        self.init_ring_shift()
        self.is_crane_done = False
        self.on_rx_data = None

    @property
    def is_connected(self):
        return self.node._bridge_connected

    @property
    def is_car_reached(self):
        return bool(getattr(self.node, '_car_reached', False))

    @is_car_reached.setter
    def is_car_reached(self, value):
        self.node._car_reached = bool(value)

    def _send(self, command):
        screen_gate = getattr(self.node, 'screen_start_gate', None)
        if screen_gate is not None and not screen_gate.can_run():
            return False
        gate = getattr(self.node, 'startup_gate', None)
        if gate is not None and command.split()[0] not in ('CONNECT', 'DISCONNECT', 'RING_SHIFT_RECOVER') and not gate.can_run():
            return False
        if command.split()[0] in ('RAWDATA', 'CIRCLE_CENTRE') and self.ring_shift_channel.block_visual:
            return False
        if not self.is_connected:
            return False
        self.node.pub_serial_cmd.publish(String(data=command))
        return True

    def car_move_rel(self, x_mm, y_mm, time_ds=30):
        self.node._car_reached = False
        return self._send(f'MOVE_REL {int(x_mm)} {int(y_mm)} {int(time_ds)}')

    def rawdata_send(self, x, y, target_index=0, yaw_angle=0.0):
        return self._send(f'RAWDATA {x} {y} {target_index} {yaw_angle}')

    def circle_centre_send(self, x, y, ring_id=0, yaw_angle=0.0):
        return self._send(f'CIRCLE_CENTRE {x} {y} {ring_id} {yaw_angle}')

    def select_ring(self, ring_pos):
        return self._send(f'SELECT_RING {ring_pos}')

    def crane_execute(self, action, slot=0):
        suffix = f' {slot}' if slot else ''
        return self._send(f'CRANE_EXECUTE {action}{suffix}')

    def connect(self):
        self.node.pub_serial_cmd.publish(String(data='CONNECT'))
        return self.is_connected

    def disconnect(self):
        # 串口生命周期属于 serial_bridge_node。
        pass


class FlowLog:
    def __init__(self, publisher):
        self.publisher = publisher

    def publish(self, text):
        self.publisher.publish(String(data=text))


class TaskManagerNode(HeartbeatTaskMixin, Node):
    """完整任务编排；四个区域的具体动作由对应任务文件负责。"""

    def __init__(self):
        super().__init__('task_manager_node')
        defaults = {
            'tested_scripts_dir': '', 'tested_action_timeout_sec': 0.0,
            'tested_stack_roi': [0, 0, 640, 480], 'nav_timeout_sec': 30.0,
            'qr_search_step_mm': 50, 'qr_search_max': 10,
            # 二维码识别暂时停用；无二维码时直接使用该固定任务码。
            'task_code': '452+321+254+312',
            **SHIFT_DEFAULTS,
        }
        defaults.update(HEARTBEAT_DEFAULTS)
        defaults.update(SCREEN_START_DEFAULTS)
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.ring_vision_config = {name: self.get_parameter(name).value for name in SHIFT_DEFAULTS}
        self._init_mcu_heartbeat()
        self.modules = load_tested_modules(self.get_parameter('tested_scripts_dir').value)
        self.declare_parameter('tested_model_path', os.environ.get('AGV_YOLO_MODEL') or
                               str(Path(self.modules[0].PROJECT_DIR) / 'best.onnx'))
        self.nav_timeout = self.get_parameter('nav_timeout_sec').value
        self.qr_search_step = self.get_parameter('qr_search_step_mm').value
        self.qr_search_max = self.get_parameter('qr_search_max').value
        self.task_code = self.get_parameter('task_code').value
        self.nav_targets = {}
        for zone, name in enumerate(('start_point', 'qr_board', 'material_area', 'process_area', 'repository')):
            self.declare_parameter('nav_' + name, [0, 0, 50])
            self.nav_targets[zone] = self.get_parameter('nav_' + name).value
        self.bridge = CvBridge()
        self.state, self.current_batch = (self._startup_wait_state()), 1
        self.batch1_colors, self.batch1_positions = [], []
        self.batch2_colors, self.batch2_positions = [], []
        self.color_to_ring = {}
        self._car_reached, self._nav_start_time = False, 0.0
        self._bridge_connected, self._disconnected_at = False, None
        self._last_connect_request = 0.0
        self._current_frame = None
        self._frame_number = self._consumed_frame = 0
        self._first_round_colors, self._slot_colors = [], []
        self.flow, self.stage = None, None
        self._goto_qr_nav_sent = self._qr_trigger_sent = False
        self._qr_search_moving = False
        self._qr_scan_trigger_time, self._qr_search_count = 0.0, 0
        self.pub_status = self.create_publisher(String, '/task/status', 10)
        self.pub_serial_cmd = self.create_publisher(String, '/serial_bridge/cmd', 10)
        self.pub_processed = self.create_publisher(Image, '/material_detect/processed_image', 10)
        # 二维码识别暂时停用；恢复时取消注释。
        # self.pub_qr_trigger = self.create_publisher(Bool, '/qr_scan/trigger', 10)
        self.flow_log = FlowLog(self.create_publisher(String, '/task/serial_log', 10))
        self.protocol = BridgeProtocol(self)
        self.sub_image = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        # self.sub_qr = self.create_subscription(QRResult, '/qr_scan/result', self.qr_result_callback, 10)
        self.sub_car_reached = self.create_subscription(Bool, '/serial_bridge/car_reached', self.car_reached_callback, 10)
        self.sub_crane_done = self.create_subscription(Bool, '/serial_bridge/crane_done', self.crane_done_callback, 10)
        self.sub_bridge_status = self.create_subscription(String, '/serial_bridge/status', self._bridge_status_callback, 10)
        self.sub_shift_recover = self.create_subscription(String, '/task/cmd', self._shift_recover_callback, 10)
        self.sub_ring_shift_status = self.create_subscription(String, '/serial_bridge/ring_shift_status', self.protocol.ring_shift_status_callback, 20)
        self.sub_mcu_heartbeat = self.create_subscription(String, '/serial_bridge/mcu_heartbeat', self._mcu_heartbeat_callback, 10)
        self.sub_screen_start = self.create_subscription(
            String, '/serial_bridge/screen_start', self._screen_start_callback, screen_start_qos())
        self.sub_start_status = self.create_subscription(
            String, '/serial_bridge/start_status', self._start_status_callback, screen_start_qos())
        self.timer = self.create_timer(1.0 / 30.0, self.state_machine_tick)
        self.get_logger().info('完整任务状态机启动；二维码识别已停用，使用固定任务码执行两轮任务')

    def _shift_recover_callback(self, msg):
        if msg.data.strip() == 'ring_shift_recover':
            controller = getattr(self.flow, 'view_search', None)
            if controller is not None and controller.manual_recovery(self.protocol):
                self._consumed_frame = self._frame_number
                self.protocol.ring_shift_channel.done_stamp_ns = self.get_clock().now().nanoseconds

    def _bridge_status_callback(self, msg):
        connected = msg.data.strip() == 'connected'
        if self._bridge_connected and not connected:
            gate = getattr(self, 'startup_gate', None)
            if gate is not None:
                gate.disconnect()
            screen_gate = getattr(self, 'screen_start_gate', None)
            if screen_gate is not None:
                screen_gate.disconnect()
            monitor = getattr(self, 'mcu_status_monitor', None)
            if monitor is not None:
                monitor.disconnect()
        if connected != self._bridge_connected:
            self.protocol.ring_shift_channel.link_changed()
        if self._bridge_connected and not connected:
            self._disconnected_at = time.monotonic()
        elif connected and self._disconnected_at is not None:
            paused = time.monotonic() - self._disconnected_at
            if self.flow is not None:
                for field in ('_send_t0', 'sent_at'):
                    started = getattr(self.flow, field, None)
                    if started is not None:
                        setattr(self.flow, field, started + paused)
            self._disconnected_at = None
        self._bridge_connected = connected

    def image_callback(self, msg):
        try:
            self._current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self._current_frame_stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            self._frame_number += 1
        except Exception as error:
            self.get_logger().warn(f'相机图像转换失败: {error}')

    def crane_done_callback(self, msg):
        if not msg.data or self.flow is None or not self.protocol.is_connected:
            return
        self.protocol.is_crane_done = True
        if self.protocol.on_rx_data is not None:
            self.protocol.on_rx_data('crane_done', bytes.fromhex('43 ff ff 43'))

    def _apply_task_code(self, data):
        """解析并应用任务码（当前无二维码，使用 task_code 参数作为固定任务码）。"""
        parsed = QRDetector.parse_qr_data(data)
        if parsed is None:
            self._publish_status('task_parse_failed: need exactly 4 groups of 3 ASCII digits: ' + str(data))
            return False
        if not parsed['parse_ok']:
            self._publish_status('task_rejected: ' + parsed['error'])
            return False
        for name in ('batch1_colors', 'batch1_positions',
                     'batch2_colors', 'batch2_positions'):
            setattr(self, name, list(parsed[name]))
        self.current_batch = 1
        self.color_to_ring = dict(zip(self.batch1_colors,
                                      self.batch1_positions))
        self._first_round_colors, self._slot_colors = [], []
        return True

    # 二维码识别暂时停用（目前没有二维码）；恢复时取消下面整个方法、
    # __init__ 中的 sub_qr/pub_qr_trigger，以及 _handle_goto_qr 中的扫码逻辑。
    # def qr_result_callback(self, msg):
    #     if self.state != STATE_GOTO_QR or not msg.detected:
    #         return
    #     if not self._apply_task_code(msg.data):
    #         return
    #     self._qr_search_moving, self._qr_search_count = False, 0
    #     for _ in range(10):
    #         self.pub_serial_cmd.publish(String(data='QRCODE ' + msg.data))
    #     self.get_logger().info(f'任务码: {msg.data}; 开始第一批')
    #     self._send_navigate(2)
    #     self.state = STATE_GOTO_MATERIAL

    def _request_connection(self):
        now = time.monotonic()
        if now - self._last_connect_request >= 2.0:
            self._last_connect_request = now
            self.protocol.connect()

    def _start_stage(self, stage):
        tt, proc, repo, stack = self.modules
        timeout = self.get_parameter('tested_action_timeout_sec').value
        model = self.get_parameter('tested_model_path').value
        self.protocol.is_crane_done, self.protocol.on_rx_data = False, None
        colors, positions = self._get_batch_data()
        if stage == 'turntable':
            args = tt.parse_args([])
            args.order = list(colors)
            # 按任务颜色顺序装入车槽1/2/3，粗加工按同一顺序逐项放置。
            args.task_map = {color: slot for slot, color in enumerate(colors, 1)}
            args.model = model
            self.flow = tt.MergeTurntableLoop(args, self.flow_log, protocol=self.protocol)
        elif stage == 'process':
            # 颜色与位置逐项对应，按指令码第2/4组的原始顺序放置。
            args = proc.parse_args(['--colors', *map(str, colors),
                                    '--positions', *map(str, positions),
                                    '--grab-colors', *map(str, colors)])
            args.model, args.timeout = model, timeout
            for name, value in getattr(self, 'ring_vision_config', {}).items():
                setattr(args, name, value)
            self.flow = proc.RingPlaceGrabTest(args, self.flow_log, protocol=self.protocol)
        elif stage == 'repository':
            args = repo.parse_args(['--colors', *map(str, self.batch1_colors),
                                    '--positions', *map(str, self.batch1_positions),
                                    '--slot-colors', *map(str, self._slot_colors)])
            args.timeout = timeout
            for name, value in getattr(self, 'ring_vision_config', {}).items():
                setattr(args, name, value)
            self.flow = repo.RingPlaceTest(args, self.flow_log, protocol=self.protocol)
        elif stage == 'stack':
            args = stack.parse_args([
                '--first-round-colors', *map(str, self._first_round_colors),
                '--first-round-positions', *map(str, (
                    self.color_to_ring[color] for color in self._first_round_colors)),
                '--slot-colors', *map(str, self._slot_colors)], integrated=True)
            args.model, args.timeout = model, timeout
            args.roi = list(self.get_parameter('tested_stack_roi').value)
            for name, value in getattr(self, 'ring_vision_config', {}).items():
                setattr(args, name, value)
            args.ring_color_map = dict(getattr(self, 'color_to_ring', {}))
            self.flow = stack.StackPlaceTask(args, self.protocol, self.flow_log)
        else:
            raise ValueError('未知区域任务: ' + stage)
        self.stage = stage
        self.state = f'b{self.current_batch}_{stage}'
        self._consumed_frame = self._frame_number
        self.get_logger().info(f'批次{self.current_batch} 开始 {stage}')

    def _finish_stage(self):
        stage = self.stage
        if stage == 'turntable':
            self._slot_colors = sorted(self.flow.order, key=self.flow.color_to_ring.__getitem__)
        elif stage == 'process':
            self._slot_colors = list(self.flow.grab_colors)
            self.flow.close()
        elif stage == 'repository':
            self._first_round_colors = list(self.flow.placement_colors)
            self.color_to_ring = dict(zip(self._first_round_colors, self.flow.ring_seq))
            self.flow.close()
        self.flow, self.stage = None, None
        self.protocol.is_crane_done, self.protocol.on_rx_data = False, None
        if stage == 'turntable':
            zone, state = 3, STATE_GOTO_PROC1 if self.current_batch == 1 else STATE_GOTO_PROC2
        elif stage == 'process':
            zone, state = 4, STATE_GOTO_REPO1 if self.current_batch == 1 else STATE_GOTO_REPO2
        elif stage == 'repository':
            self.current_batch = 2
            zone, state = 2, STATE_GOTO_MATERIAL
        else:
            zone, state = 0, STATE_GOTO_START
        self._send_navigate(zone)
        self.state = state

    def _step_stage(self):
        flow = self.flow
        controller = getattr(flow, 'view_search', None)
        if controller is not None and (
            controller.pending is not None or controller.state in ('FAILED', 'ERROR', 'RECOVERY')
        ):
            gate_visual(flow, getattr(flow, 'target_ring', None), {}, self.protocol, True)
            if getattr(controller, 'resumed', False):
                self._consumed_frame = self._frame_number
                if callable(getattr(self, 'get_clock', None)):
                    self.protocol.ring_shift_channel.done_stamp_ns = self.get_clock().now().nanoseconds
                self._publish_status(controller.reason)
                return
            if controller.pending is not None or controller.state in ('FAILED', 'ERROR', 'RECOVERY'):
                self._consumed_frame = self._frame_number
                self._publish_status(controller.reason)
                return
        if self._current_frame is None or self._consumed_frame == self._frame_number:
            return
        self._consumed_frame = self._frame_number
        flow = self.flow
        flow.frame_stamp_ns = getattr(self, '_current_frame_stamp_ns', None)
        cutoff = self.protocol.ring_shift_channel.done_stamp_ns
        if cutoff and (flow.frame_stamp_ns is None or flow.frame_stamp_ns <= cutoff):
            return
        width, height = flow.args.res, flow.args.res * 3 // 4
        frame = self._current_frame
        if frame.shape[1] * 3 != frame.shape[0] * 4:
            raise ValueError('已测脚本的相机标定要求4:3图像')
        if frame.shape[:2] != (height, width):
            frame = cv2.resize(frame, (width, height))
        done = flow.step_frame(frame)
        self._publish_image(frame)
        self._publish_status(f'{self.state}: {flow.phase}')
        if done:
            self._finish_stage()

    def state_machine_tick(self):
        if self.state == 'tested_error':
            return
        if self._await_mcu_startup():
            return
        if not self.protocol.is_connected:
            self._request_connection()
            self._publish_status(f'{self.state}: waiting serial bridge')
            return
        try:
            if self.flow is not None:
                self._step_stage()
            elif self.state == STATE_IDLE:
                self._state_idle()
            elif self.state == STATE_GOTO_QR:
                self._handle_goto_qr()
            elif self.state == STATE_ALL_DONE:
                self._state_all_done()
            elif self._check_nav_arrived():
                if self.state == STATE_GOTO_MATERIAL:
                    self._start_stage('turntable')
                elif self.state in (STATE_GOTO_PROC1, STATE_GOTO_PROC2):
                    self._start_stage('process')
                elif self.state == STATE_GOTO_REPO1:
                    self._start_stage('repository')
                elif self.state == STATE_GOTO_REPO2:
                    self._start_stage('stack')
                elif self.state == STATE_GOTO_START:
                    self.state = STATE_ALL_DONE
        except Exception as error:
            self.state = 'tested_error'
            if self.stage == 'process' and self.flow is not None:
                self.flow.close()
            self.get_logger().error(f'已测脚本流程停止: {error}')
            self._publish_status(f'tested_error: {error}')

    def car_reached_callback(self, msg):
        """STM32车体/塔吊移动到位"""
        if msg.data:
            self._car_reached = True
            self.get_logger().info('收到车体到位信号')

    def _send_navigate(self, zone_id):
        """
        发送导航指令到STM32, 开始移动并重置到位标志

        :param zone_id: 区域编号 0=起点 1=二维码区 2=原料区 3=粗加工区 4=暂存区
        STM32 根据区域编号自行映射实际地图坐标, MOVE_ABS 只发索引。
        连发10帧防丢包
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

    def _state_idle(self):
        """初始状态, 直接导航到二维码板"""
        self._publish_status('idle: starting, navigating to QR board')
        self._goto_qr_nav_sent = False
        self._qr_trigger_sent = False
        self._qr_scan_trigger_time = 0.0
        self._qr_search_count = 0
        self._qr_search_moving = False
        self.state = STATE_GOTO_QR

    # 二维码识别暂时停用（目前没有二维码）；恢复时取消注释。
    # def _trigger_qr_scan(self):
    #     """触发一次扫码并记录时间"""
    #     msg = Bool()
    #     msg.data = True
    #     self.pub_qr_trigger.publish(msg)
    #     self._qr_scan_trigger_time = time.time()

    def _handle_goto_qr(self):
        """导航到二维码板, 到达后直接前往下一位置（二维码识别暂时停用）"""
        if not self._goto_qr_nav_sent:
            self._send_navigate(1)
            self._goto_qr_nav_sent = True

        if not self._check_nav_arrived():
            self._publish_status('goto_qr: navigating to QR board...')
            return

        # 二维码识别暂时停用：到达二维码区后不再扫码，直接使用固定任务码。
        # 恢复时取消下面注释，并注释掉 _apply_task_code 的固定任务码分支。
        # if not self._qr_trigger_sent:
        #     self._qr_trigger_sent = True
        #     self._trigger_qr_scan()
        #     self.get_logger().info('到达二维码板位置, 已触发扫码, 等待结果...')
        #     self._publish_status('goto_qr: arrived, scanning QR code...')
        #     return
        if not self.batch1_colors:
            if not self._apply_task_code(self.task_code):
                self._publish_status(
                    'goto_qr: no QR, invalid fixed task_code: ' + str(self.task_code))
                return
            self.get_logger().info(
                f'二维码识别已停用, 使用固定任务码: {self.task_code}')
        self._publish_status('goto_qr: arrived, skip QR, navigating to next position')
        self._send_navigate(2)
        self.state = STATE_GOTO_MATERIAL

    # 二维码识别旧逻辑（暂时停用，恢复时取消注释，并恢复
    # __init__ 中的 sub_qr/pub_qr_trigger 与 qr_result_callback）：
    #     if not arrived:
    #         self._publish_status('goto_qr: navigating to QR board...')
    #         return
    #
    #     # 首次到达 → 触发扫码
    #     if not self._qr_trigger_sent:
    #         self._qr_trigger_sent = True
    #         self._trigger_qr_scan()
    #         self.get_logger().info('到达二维码板位置, 已触发扫码, 等待结果...')
    #         self._publish_status('goto_qr: arrived, scanning QR code...')
    #         return
    #
    #     # 搜索前进中 → 等车停稳后重新触发扫码
    #     if self._qr_search_moving:
    #         if self._car_reached:
    #             self._qr_search_moving = False
    #             self._car_reached = False
    #             self._trigger_qr_scan()
    #             self.get_logger().info(
    #                 f'搜索前进到位, 重新扫码 '
    #                 f'({self._qr_search_count}/{self.qr_search_max})'
    #             )
    #             self._publish_status(
    #                 f'goto_qr: re-scan after search '
    #                 f'{self._qr_search_count}/{self.qr_search_max}'
    #             )
    #         return
    #
    #     # 等待扫码结果, 超时则向前爬一步
    #     elapsed = time.time() - self._qr_scan_trigger_time
    #     if elapsed > 6.0:
    #         if self._qr_search_count >= self.qr_search_max:
    #             self.get_logger().error(
    #                 f'二维码搜索{self.qr_search_max}次仍未扫到, 放弃'
    #             )
    #             self._publish_status('goto_qr: QR search exhausted!')
    #             return
    #
    #         self._qr_search_count += 1
    #         cmd = String()
    #         cmd.data = f'MOVE_REL {self.qr_search_step} 0 30'
    #         self.pub_serial_cmd.publish(cmd)
    #         self._car_reached = False
    #         self._qr_search_moving = True
    #         self.get_logger().info(
    #             f'扫码超时, 向前搜索 {self.qr_search_step}mm '
    #             f'({self._qr_search_count}/{self.qr_search_max})'
    #         )
    #         self._publish_status(
    #             f'goto_qr: searching forward '
    #             f'{self._qr_search_count}/{self.qr_search_max}'
    #         )

    def _state_all_done(self):
        """全部完成"""
        self._publish_status('ALL_DONE: competition task complete')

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
    node = None
    try:
        node = TaskManagerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.stage == 'process' and node.flow is not None:
                node.flow.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
