#!/usr/bin/env python3
"""完整任务状态机（手动按键推进导航版本）。

导航指令按原任务逻辑发送，通过手动按键补充 car_reach 信号推进地点间的状态转移。
默认 send_nav_cmd=true，每次进入导航阶段连发 10 条 MOVE_ABS，由串口桥编码为 0x21。
仅测试手动状态、不发导航时，可用 --ros-args -p send_nav_cmd:=false。
可从当前目录直接运行:
  python3 task_manager_node_manual.py
本节点复用 /camera/image_raw，需另外启动 camera_node 和 serial_bridge_node。
画面随当前作业脚本切换，等待时显示串口/相机/到位状态；窗口也支持回车确认。
无桌面环境时仍发布 /material_detect/processed_image。
粗加工使用ring_process_task模块：数字缓存放置，抓回检查空环并用YOLO定位物料。
关闭窗口显示: --ros-args -p show_debug:=false

交互方式：
1. 终端按键：当小车到达对应区域就位后，在此终端按下 [回车 Enter]、[空格 Space]、'c' 或 'n'
2. ROS 话题：外部向 /task/manual_arrive 发布 std_msgs/msg/Bool(data=True)
             或向 /task/cmd 发布 std_msgs/msg/String(data='next')
3. 兼容下位机信号：若单片机恢复发送 /serial_bridge/car_reached，依然能自动响应
4. 预设指令码：运行 test/manual_preset_cmds.py 手动发送 MOVE_ABS/SELECT_RING/CRANE_EXECUTE 等指令

任务流程：
  起点 -> [按键] -> 二维码区(按键确认到达后触发扫码识别4组任务码，或 fallback 用固定码)
  -> [按键] -> 原料区(第1轮转盘抓取)
  -> [按键] -> 粗加工区(第1轮放置与取回) -> [按键] -> 暂存区(第1轮放置)
  -> [按键] -> 原料区(第2轮转盘抓取) -> [按键] -> 粗加工区(第2轮放置与取回)
  -> [按键] -> 暂存区(第2轮码垛放置) -> [按键] -> 起点 -> [按键] -> 全部完成 (ALL_DONE)
"""

import atexit
from concurrent.futures import Future
import importlib
import os
from pathlib import Path
import select
import signal
import sys
import termios
import threading
import time
import tty

# 直接从 agv_vision/ 目录运行时，优先加载外层完整包，避免命中内层旧副本。
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from agv_vision.ring_shift_protocol import RingShiftBridgeMixin
from agv_vision.ring_shift_controller import gate_visual, SEARCH_ARGUMENTS, SHIFT_DEFAULTS
from agv_vision.runtime_config import get_section
from agv_vision.image_bridge import ImageBridge

from agv_vision.mcu_heartbeat import HeartbeatTaskMixin, HEARTBEAT_DEFAULTS
from agv_vision.screen_start import SCREEN_START_DEFAULTS, screen_start_qos, manual_start_control
from agv_vision.qr_detector import QRDetector
from agv_vision.material_detector import COLOR_NAMES

try:
    from agv_interfaces.msg import QRResult
except ImportError:
    QRResult = None

STATE_IDLE = 'idle'
STATE_GOTO_QR = 'goto_qr'
STATE_GOTO_MATERIAL = 'goto_material'
STATE_GOTO_PROC1 = 'goto_process_1'
STATE_GOTO_PROC2 = 'goto_process_2'
STATE_GOTO_REPO1 = 'goto_repository_1'
STATE_GOTO_REPO2 = 'goto_repository_2'
STATE_GOTO_START = 'goto_start'
STATE_ALL_DONE = 'all_done'

# 区域ID与中文名称定义
ZONE_NAMES = {
    0: '起点 (Start Point)',
    1: '二维码区 (QR Board)',
    2: '原料区 (Material Area - 转盘抓取)',
    3: '粗加工区 (Process Area - 放置与取回)',
    4: '暂存区 (Repository Area - 放置/码垛)',
}

# 导航状态详细说明
NAV_STATE_PROMPTS = {
    STATE_GOTO_QR: {
        'zone_id': 1,
        'title': '【二维码区】任务码识别',
        'desc': '到达二维码板后触发扫码（支持 /qr_scan/result 话题与主摄像头直扫）并下发 STM32 显示',
        'action': '请将小车移动至 [二维码板] 前对准二维码，按 [回车 Enter] 或 [空格 Space] 开始扫码',
    },
    STATE_GOTO_MATERIAL: {
        'zone_id': 2,
        'title': '【原料区】转盘物料视觉抓取',
        'desc': '使用 YOLO 识别转盘物料并按任务颜色装盘抓取',
        'action': '请将小车移动至 [原料区]，对准转盘就位后，按 [回车 Enter] 或 [空格 Space] 启动抓取',
    },
    STATE_GOTO_PROC1: {
        'zone_id': 3,
        'title': '【粗加工区】第 1 轮放置与取回',
        'desc': '按任务码环位放置 3 个物料，放置完成后抓回',
        'action': '请将小车移动至 [粗加工区]，对准圆环就位后，按 [回车 Enter] 或 [空格 Space] 启动粗加工',
    },
    STATE_GOTO_PROC2: {
        'zone_id': 3,
        'title': '【粗加工区】第 2 轮放置与取回',
        'desc': '按第 2 批任务码环位放置 3 个物料，放置完成后抓回',
        'action': '请将小车移动至 [粗加工区]，对准圆环就位后，按 [回车 Enter] 或 [空格 Space] 启动粗加工',
    },
    STATE_GOTO_REPO1: {
        'zone_id': 4,
        'title': '【暂存区】第 1 轮物料放置',
        'desc': '按第 1 批颜色与环位映射放置物料到暂存区',
        'action': '请将小车移动至 [暂存区]，对准圆环就位后，按 [回车 Enter] 或 [空格 Space] 启动暂存放置',
    },
    STATE_GOTO_REPO2: {
        'zone_id': 4,
        'title': '【暂存区】第 2 轮码垛放置',
        'desc': '按第 2 批任务码在第 1 批物块上方进行码垛叠放',
        'action': '请将小车移动至 [暂存区]，对准圆环就位后，按 [回车 Enter] 或 [空格 Space] 启动码垛作业',
    },
    STATE_GOTO_START: {
        'zone_id': 0,
        'title': '【起点】返回出发点',
        'desc': '两批全部作业完成，小车返回起点',
        'action': '请将小车推回 [起点]，就位后按 [回车 Enter] 或 [空格 Space] 结束全部比赛任务',
    },
}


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
        if not getattr(self.node, 'require_serial_bridge', True):
            return True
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
        self.node._manual_arrive_requested = False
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
        pass


class FlowLog:
    def __init__(self, publisher):
        self.publisher = publisher

    def publish(self, text):
        self.publisher.publish(String(data=text))


class StagePreview:
    """记录步骤实际使用的检测结果，复用原测试脚本绘图，不重复更新环位跟踪。"""

    def __init__(self, stage, flow):
        self.stage, self.flow = stage, flow
        self.results = {}
        self.drawing = False
        if stage in ('process', 'repository'):
            self._record(flow.detector, 'process_frame', 'rings')
            self._record(flow, '_detect_slots', 'slots')
        else:
            self._record(flow.detector, 'detect_all', 'materials')

    def _record(self, owner, method_name, key):
        method = getattr(owner, method_name)

        def record(*args, **kwargs):
            if self.drawing and key in self.results:
                return self.results[key]
            result = method(*args, **kwargs)
            self.results[key] = result
            return result

        setattr(owner, method_name, record)

    def step_frame(self, frame):
        self.results.clear()
        return self.flow.step_frame(frame)

    def draw(self, frame):
        flow = self.flow
        self.drawing = True
        try:
            if self.stage == 'turntable':
                return flow.draw(frame)
            if self.stage in ('process', 'repository'):
                return flow.draw(frame, self.results.get('rings', {'detected': False}),
                                 self.results.get('slots', {}))
            display = frame.copy()
            if flow.args.roi:
                x, y, w, h = flow.args.roi
                cv2.rectangle(display, (x, y), (x + w, y + h), (0, 200, 200), 1)
            flow.detector.draw_overlay(display, self.results.get('materials', []),
                                       target_color_id=flow.color)
            cv2.putText(display, f'{flow.phase} ring={flow.target_ring} '
                        f'color={flow.color} slot={flow.slot}', (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
            cv2.putText(display, flow.reason, (10, 48),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
            return display
        finally:
            self.drawing = False


class KeyboardListener:
    """后台线程监听终端按键输入，按键即触发到位信号。"""

    def __init__(self, callback, logger=None):
        self.callback = callback
        self.logger = logger
        self.running = False
        self.thread = None
        self._old_settings = None
        self._fd = None
        self._tty_stream = None

    def start(self):
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._run, name='keyboard_listener', daemon=True)
        self.thread.start()

    def _run(self):
        stream = sys.stdin
        try:
            is_tty = stream.isatty()
        except Exception:
            is_tty = False

        if not is_tty:
            try:
                # ROS launch 子进程 stdin 是管道，但仍属于启动它的控制终端。
                self._tty_stream = stream = open('/dev/tty', 'r')
                is_tty = stream.isatty()
            except OSError:
                pass

        if not is_tty:
            if self.logger:
                self.logger.info('stdin 非交互式终端：launch 终端按键可能不会传入本节点；'
                                 '请点击 AGV 预览窗口后按回车，或发布 /task/manual_arrive')
            while self.running:
                try:
                    line = stream.readline()
                    if not line:
                        time.sleep(0.1)
                        continue
                    self.callback('enter')
                except Exception:
                    break
            return

        try:
            self._fd = stream.fileno()
            self._old_settings = termios.tcgetattr(self._fd)
            # 使用 cbreak 模式：单个按键直接响应，同时保留 Ctrl+C 信号
            tty.setcbreak(self._fd)
            if self.logger and self._tty_stream is not None:
                self.logger.info('已连接 launch 的控制终端：可直接按 Enter / 空格确认到位')
            while self.running:
                rlist, _, _ = select.select([self._fd], [], [], 0.1)
                if not self.running:
                    break
                if rlist:
                    ch = os.read(self._fd, 1).decode('utf-8', errors='ignore')
                    if not ch:
                        continue
                    if ch == '\x03':  # Ctrl+C
                        os.kill(os.getpid(), signal.SIGINT)
                        break
                    elif ch in ('\r', '\n', ' ', 'c', 'C', 'n', 'N'):
                        self.callback(ch)
        except Exception as e:
            if self.running and self.logger:
                self.logger.warn(f'键盘监听循环退出: {e}')
        finally:
            self.restore()

    def restore(self):
        if self._fd is not None and self._old_settings is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_settings)
            except Exception:
                pass
            self._old_settings = None
        if self._tty_stream is not None:
            self._tty_stream.close()
            self._tty_stream = None

    def stop(self):
        self.running = False
        self.restore()
        if self.thread and self.thread.is_alive() and threading.current_thread() != self.thread:
            self.thread.join(timeout=0.5)


class TaskManagerNodeManual(HeartbeatTaskMixin, Node):
    """手动按键推进导航的任务状态机节点。"""

    def __init__(self):
        super().__init__('task_manager_node_manual')
        task_cfg = get_section('task')
        ring_vision_cfg = get_section('ring_vision')
        defaults = {
            'tested_scripts_dir': '',
            'tested_action_timeout_sec': task_cfg['tested_action_timeout_sec'],
            'tested_stack_roi': list(task_cfg['tested_stack_roi']),
            'nav_timeout_sec': task_cfg['nav_timeout_sec'],
            'qr_search_step_mm': task_cfg['qr_search_step_mm'],
            'qr_search_max': task_cfg['qr_search_max'],
            'enable_qr_scan': True,
            'qr_scan_timeout_sec': task_cfg['qr_scan_timeout_sec'],
            'qr_min_consecutive': task_cfg['qr_min_consecutive'],
            'qr_use_main_camera': True,
            'task_code': task_cfg['task_code'],
            'send_nav_cmd': True,
            'require_serial_bridge': True,
            'skip_qr_wait': False,
            'show_debug': True,
        }
        defaults.update(ring_vision_cfg)
        defaults.update(SHIFT_DEFAULTS)
        defaults.update(HEARTBEAT_DEFAULTS)
        defaults.update(SCREEN_START_DEFAULTS)
        for name, default in defaults.items():
            self.declare_parameter(name, default)

        self._init_mcu_heartbeat()
        self.modules = load_tested_modules(self.get_parameter('tested_scripts_dir').value)
        self.declare_parameter('tested_model_path', os.environ.get('AGV_YOLO_MODEL') or
                               str(Path(self.modules[0].PROJECT_DIR) / 'best.onnx'))
        self.nav_timeout = float(self.get_parameter('nav_timeout_sec').value)
        self.qr_search_step = self.get_parameter('qr_search_step_mm').value
        self.qr_search_max = self.get_parameter('qr_search_max').value
        self.enable_qr_scan = bool(self.get_parameter('enable_qr_scan').value)
        self.qr_scan_timeout = float(self.get_parameter('qr_scan_timeout_sec').value)
        self.qr_min_consecutive = max(1, int(self.get_parameter('qr_min_consecutive').value))
        self.qr_use_main_camera = bool(self.get_parameter('qr_use_main_camera').value)
        self.task_code = self.get_parameter('task_code').value
        self.send_nav_cmd = bool(self.get_parameter('send_nav_cmd').value)
        self.require_serial_bridge = bool(self.get_parameter('require_serial_bridge').value)
        self.skip_qr_wait = bool(self.get_parameter('skip_qr_wait').value)
        self.show_debug = bool(self.get_parameter('show_debug').value)
        self.ring_vision_config = {name: self.get_parameter(name).value for name in (
            'ring_digit_backend', 'ring_digit_model_dir', 'ring_confirm_readings',
            'ring_change_readings', 'ring_cache_sec', 'ring_digit_interval_sec',
            *SEARCH_ARGUMENTS)}
        if self.show_debug and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            self.show_debug = False
            self.get_logger().info('无桌面显示环境，仅发布 /material_detect/processed_image')
        self._window_name = 'AGV Manual Task - active test script'
        self._window_open = False
        self._display_frame = None
        self._display_frame_number = -1
        self._display_state = None
        self._status_text = 'starting'
        self._last_status_logged = None
        self._last_status_key = None
        self._last_status_log_time = 0.0
        self._last_frame_time = None
        self._stage_preview = None

        self.nav_targets = {}
        for zone, name in enumerate(('start_point', 'qr_board', 'material_area', 'process_area', 'repository')):
            self.declare_parameter('nav_' + name, [0, 0, 50])
            self.nav_targets[zone] = self.get_parameter('nav_' + name).value

        self.bridge = ImageBridge()
        self.state = self._startup_wait_state()
        self.current_batch = 1
        self.batch1_colors, self.batch1_positions = [], []
        self.batch2_colors, self.batch2_positions = [], []
        self.color_to_ring = {}

        # 导航与按键相关状态
        self._car_reached = False
        self._manual_arrive_requested = False
        self._nav_start_time = 0.0
        self._current_nav_zone = 0
        self._nav_prompt_shown = False
        self._last_reminder_time = 0.0
        self._all_done_logged = False

        self._bridge_connected, self._disconnected_at = False, None
        self._last_connect_request = 0.0
        self._current_frame = None
        self._frame_number = self._consumed_frame = 0
        self._first_round_colors, self._slot_colors = [], []
        self.flow, self.stage = None, None
        self._goto_qr_nav_sent = self._qr_arrived = self._qr_trigger_sent = False
        self._qr_search_moving = False
        self._qr_scan_trigger_time, self._qr_search_count = 0.0, 0
        self._qr_last_raw = ''
        self.qr_detector = (
            QRDetector(timeout_sec=self.qr_scan_timeout, min_consecutive=self.qr_min_consecutive)
            if self.enable_qr_scan and self.qr_use_main_camera else None
        )

        # ROS 通信
        self.pub_status = self.create_publisher(String, '/task/status', 10)
        self.pub_serial_cmd = self.create_publisher(String, '/serial_bridge/cmd', 10)
        self.pub_processed = self.create_publisher(Image, '/material_detect/processed_image', 10)
        self.pub_qr_trigger = self.create_publisher(Bool, '/qr_scan/trigger', 10)
        self.flow_log = FlowLog(self.create_publisher(String, '/task/serial_log', 10))
        self.protocol = BridgeProtocol(self)

        self.sub_image = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        if QRResult is not None:
            self.sub_qr = self.create_subscription(QRResult, '/qr_scan/result', self.qr_result_callback, 10)
        else:
            self.sub_qr = None
            self.get_logger().warn('未找到 agv_interfaces.msg.QRResult，仅使用主摄像头本地扫码')
        self.sub_car_reached = self.create_subscription(Bool, '/serial_bridge/car_reached', self.car_reached_callback, 10)
        self.sub_crane_done = self.create_subscription(Bool, '/serial_bridge/crane_done', self.crane_done_callback, 10)
        self.sub_bridge_status = self.create_subscription(String, '/serial_bridge/status', self._bridge_status_callback, 10)
        self.sub_ring_shift_status = self.create_subscription(String, '/serial_bridge/ring_shift_status', self.protocol.ring_shift_status_callback, 20)
        self.sub_mcu_heartbeat = self.create_subscription(String, '/serial_bridge/mcu_heartbeat', self._mcu_heartbeat_callback, 10)
        self.sub_screen_start = self.create_subscription(
            String, '/serial_bridge/screen_start', self._screen_start_callback, screen_start_qos())
        self.sub_start_status = self.create_subscription(
            String, '/serial_bridge/start_status', self._start_status_callback, screen_start_qos())

        # 手动到位专用 ROS 话题订阅
        self.sub_manual_arrive = self.create_subscription(Bool, '/task/manual_arrive', self._manual_arrive_topic_callback, 10)
        self.pub_manual_start = self.create_publisher(Bool, '/task/manual_start', 10)
        self.sub_task_cmd = self.create_subscription(String, '/task/cmd', self._task_cmd_callback, 10)

        # 启动按键监听后台线程
        self.keyboard_listener = KeyboardListener(self._on_key_pressed, self.get_logger())
        self.keyboard_listener.start()
        atexit.register(self.keyboard_listener.restore)

        # 30Hz 定时器推进状态机
        self.timer = self.create_timer(1.0 / 30.0, self.state_machine_tick)

        self.get_logger().info('=' * 65)
        self.get_logger().info('【手动按键导航任务状态机】已启动！')
        if self.enable_qr_scan and not self.skip_qr_wait:
            self.get_logger().info(
                f'二维码识别: 已启用 (main_cam={self.qr_use_main_camera}, '
                f'timeout={self.qr_scan_timeout}s, 确认帧数={self.qr_min_consecutive}; '
                f'备用任务码: {self.task_code})'
            )
        else:
            self.get_logger().info(f'固定任务码模式: {self.task_code}')
        self.get_logger().info('地点推进方式: ' + self._arrival_input_hint())
        self.get_logger().info(f'导航指令发送 send_nav_cmd={self.send_nav_cmd} '
                               '(false 时不发送 MOVE_ABS / 0x21)')
        self.get_logger().info('话题推进方式: ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool "{data: true}"')
        self.get_logger().info('画面随当前测试阶段切换；本节点订阅 /camera/image_raw，需要 camera_node 提供图像')
        self.get_logger().info('作业依赖 serial_bridge_node 的 connected 状态和 crane_done 反馈')
        self.get_logger().info('=' * 65)

        # 导航和扫码期间异步完成 CUDA 初始化及首次推理。
        self._pending_stage = None
        self._turntable_model_future = Future()
        model_path = self.get_parameter('tested_model_path').value
        self._model_preload_thread = threading.Thread(
            target=self._preload_turntable_model,
            args=(self._turntable_model_future, model_path),
            name='turntable_model_preload', daemon=True)
        self._model_preload_thread.start()
        self.get_logger().info(f'YOLO 后台预加载及预热已启动: {model_path}')

    @staticmethod
    def _release_preloaded_model(future):
        try:
            detector, _ = future.result()
        except Exception:
            return
        if detector.backend == 'tensorrt':
            detector.net.close()

    @staticmethod
    def _preload_turntable_model(future, model_path):
        """只准备视觉资源，不接触相机、串口或任务状态。"""
        started = time.monotonic()
        detector = None
        try:
            from agv_vision.yolo_detector import YoloDetector
            detector = YoloDetector(model_path=model_path)
            size = detector.input_size
            detector.detect_all(np.zeros((size, size, 3), dtype=np.uint8))
        except Exception as error:
            try:
                if detector is not None and detector.backend == 'tensorrt':
                    detector.net.close()
            finally:
                future.set_exception(error)
        else:
            future.set_result((detector, time.monotonic() - started))

    def destroy_node(self):
        future = getattr(self, '_turntable_model_future', None)
        if future is not None:
            # 加载尚未完成时也不阻塞关闭；完成后再释放其 CUDA 资源。
            future.add_done_callback(self._release_preloaded_model)
        if self.stage == 'process' and self.flow is not None:
            self.flow.close()
        if hasattr(self, 'keyboard_listener') and self.keyboard_listener:
            self.keyboard_listener.stop()
        if self._window_open:
            cv2.destroyWindow(self._window_name)
        super().destroy_node()

    # ---------------- 按键与话题回调 ----------------

    def _on_key_pressed(self, key):
        """终端键盘按键触发"""
        self.trigger_manual_arrive(source="终端按键")

    def _manual_arrive_topic_callback(self, msg):
        """ROS /task/manual_arrive 话题触发"""
        if msg.data:
            self.trigger_manual_arrive(source="ROS话题 /task/manual_arrive")

    def _manual_start_available(self):
        gate = getattr(self, 'screen_start_gate', None)
        control = manual_start_control(self.state, 0., getattr(self, '_start_request_status', None),
                                       time.monotonic() - getattr(self, '_start_status_received_at', float('-inf')))
        return bool(gate is not None and gate.enabled and not gate.started and not gate.received
                    and gate.error is None and self.state == 'wait_screen_start'
                    and control['enabled']
                    and time.monotonic() - getattr(self, '_manual_start_sent_at', float('-inf')) >= 2.)

    def trigger_manual_start(self):
        if not self._manual_start_available():
            return False
        self.pub_manual_start.publish(Bool(data=True))
        self._manual_start_sent_at = time.monotonic()
        self.get_logger().info('已登记手动启动，等待串口连接及串口桥放行')
        return True

    def _task_cmd_callback(self, msg):
        """ROS /task/cmd 话题字符串触发"""
        raw = msg.data.strip()
        cmd = raw.lower()
        if cmd == 'ring_shift_recover':
            flow = self.flow
            controller = getattr(flow, 'view_search', None)
            if controller is not None:
                if not controller.manual_recovery(self.protocol):
                    self.get_logger().warn('粗移恢复未确认：等待串口连接')
                    return
                self._consumed_frame = self._frame_number
                self.protocol.ring_shift_channel.done_stamp_ns = self.get_clock().now().nanoseconds
                identity = getattr(flow, 'identity', None)
                if identity is not None:
                    identity.reset()
                self.get_logger().warn('操作员已确认粗移停车/取消，清理旧请求；等待新图像')
            return
        if cmd in ('next', 'arrive', 'reach', 'step', 'ok', 'go', '1'):
            self.trigger_manual_arrive(source=f"ROS指令 /task/cmd '{cmd}'")
        elif cmd in ('fallback', 'skip_qr', 'use_fixed') and self.state == STATE_GOTO_QR:
            self._use_fallback_task_code(source=f"ROS指令 /task/cmd '{cmd}'")
        elif self.state == STATE_GOTO_QR:
            candidate = raw.split(None, 1)[1].strip() if cmd.startswith('qrcode ') else raw
            if QRDetector.parse_qr_data(candidate) is not None:
                self._on_qr_code_detected(candidate, source='ROS话题 /task/cmd')

    def trigger_manual_arrive(self, source="手动触发"):
        """设置到位标志，仅在导航等待阶段生效，防止作业中误触。"""
        nav_states = (
            STATE_GOTO_QR, STATE_GOTO_MATERIAL,
            STATE_GOTO_PROC1, STATE_GOTO_PROC2,
            STATE_GOTO_REPO1, STATE_GOTO_REPO2,
            STATE_GOTO_START
        )
        if self.state in nav_states:
            self._manual_arrive_requested = True
            prompt_info = NAV_STATE_PROMPTS.get(self.state, {})
            title = prompt_info.get('title', self.state)
            print("\n" + "-" * 65)
            if (self.state == STATE_GOTO_QR and getattr(self, '_qr_arrived', False)
                    and getattr(self, 'enable_qr_scan', True)):
                print(f"\033[1;32m>>> [{source}] 已请求重新触发二维码扫描；"
                      "如需跳过扫码使用固定任务码，请发 /task/cmd fallback。\033[0m")
                self._publish_status(f'{self.state}: rescan QR requested via {source}')
            else:
                print(f"\033[1;32m>>> [{source} 确认到位] {title}，已记录，等待状态机处理。\033[0m")
                if self.require_serial_bridge and not self.protocol.is_connected:
                    print('串口桥未连接：导航确认已保留，区域作业将等待串口连接。')
                self._publish_status(f'{self.state}: manual arrive confirmed via {source}')
            print("-" * 65 + "\n")
        elif self.state == STATE_IDLE:
            print('\n[按键提醒] 尚在启动准备，请等待导航提示；若提示 waiting serial bridge，请先连接串口桥。')
        else:
            print(f"\n\033[1;33m[按键提醒] 当前正在进行作业阶段 ({self.state})，按键已忽略。\033[0m")

    # ---------------- 导航提示交互 ----------------

    def _arrival_input_hint(self):
        if getattr(self, 'show_debug', False):
            return '在启动终端按 Enter / 空格，或点击 AGV 预览窗口的 CONFIRM ARRIVAL 按钮'
        if sys.stdin.isatty():
            return '在直接运行本节点的终端按 Enter / 空格，或发布 /task/manual_arrive'
        return '另开终端发布 /task/manual_arrive: std_msgs/msg/Bool {data: true}'

    def _print_nav_banner(self):
        """打印清晰显眼的导航等待操作卡片。"""
        prompt = NAV_STATE_PROMPTS.get(self.state)
        if not prompt:
            return
        title = prompt['title']
        desc = prompt['desc']
        action = prompt['action'].replace('按 [回车 Enter] 或 [空格 Space]',
                                          '使用下方输入方式确认到位')
        batch_text = f"第 {self.current_batch} 批" if 'proc' in self.state or 'repo' in self.state or 'material' in self.state else "全局流程"

        banner = [
            "",
            "╔" + "═" * 68 + "╗",
            f"║ 📍 【手动导航推进】等待车辆移动到位",
            f"║    批次阶段: {batch_text} | 当前状态: {self.state}",
            f"║    目标区域: {title}",
            f"║    作业内容: {desc}",
            f"║",
            f"║ 👉 \033[1;36m操作指引: {action}\033[0m",
            f"║    输入方式: {self._arrival_input_hint()}",
            f"║    (备用命令: ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool '{{data: true}}')",
            "╚" + "═" * 68 + "╝",
            "",
        ]
        print("\n".join(banner))
        self._nav_prompt_shown = True
        self._last_reminder_time = time.time()

    # ---------------- ROS 基础回调 ----------------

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
            self._last_frame_time = time.monotonic()
        except Exception as error:
            self.get_logger().warn(f'相机图像转换失败: {error}')

    def crane_done_callback(self, msg):
        if not msg.data:
            return
        if self.flow is None:
            self.get_logger().info(f'收到 crane_done (0x43)，当前 {self.state} 无区域作业，忽略')
            return
        if not self.protocol.is_connected:
            self.get_logger().warn(f'收到 crane_done (0x43)，串口桥未连接，忽略；当前 {self.state}')
            return
        flow = self.flow
        before_phase = flow.phase
        before_done = getattr(flow, 'done_count', None)
        before_color = getattr(flow, '_cur_target_color', None)
        last_rx = getattr(flow, '_last_crane_rx_t', 0.0)
        received_at = time.time()
        self.protocol.is_crane_done = True
        if self.protocol.on_rx_data is not None:
            self.protocol.on_rx_data('crane_done', bytes.fromhex('43 ff ff 43'))
        if self.stage == 'turntable' and before_done is not None:
            if flow.done_count > before_done:
                completed = f'{COLOR_NAMES.get(before_color, "?")}({before_color})'
                text = (f'[串口反馈 0x43] crane_done (0x43) 已处理: {completed} 完成；'
                        f'{self._turntable_progress()} phase={flow.phase}')
                self.get_logger().info(text)
            else:
                self.protocol.is_crane_done = False
                tt = self.modules[0]
                if before_phase == tt.PHASE_WAIT:
                    reason = '等待当前目标可见/转盘停稳，尚未开始本色作业；忽略重复或过期反馈'
                elif before_phase == tt.PHASE_DONE:
                    reason = '本批次已完成'
                elif received_at - last_rx < tt.CRANE_DONE_DEBOUNCE:
                    reason = f'{tt.CRANE_DONE_DEBOUNCE:g}s 重复反馈抑制窗口内'
                else:
                    reason = '等待流程消费完成标志'
                text = (f'[串口反馈 0x43] crane_done (0x43) 未换色: {reason}；'
                        f'phase={before_phase} {self._turntable_progress()}')
                self.get_logger().info(text)
            self._publish_status(f'{self.state}: {text}')
        else:
            text = f'[串口反馈 0x43] 收到 crane_done (0x43)，已交给 {self.state} / {flow.phase} 处理'
            self.get_logger().info(text)
            self._publish_status(f'{self.state}: rx_crane_done(0x43) phase={flow.phase}')

    def _turntable_progress(self):
        if self.stage != 'turntable' or self.flow is None:
            return ''
        flow = self.flow
        done, total = flow.done_count, flow.total_count
        if done >= total:
            return f'target=complete done={done}/{total}'
        color = flow._cur_target_color
        return f'target={COLOR_NAMES.get(color, "?")}({color}) done={done}/{total}'

    def car_reached_callback(self, msg):
        """兼容保留：若 STM32/单片机有朝一日发送到位信号，也能触发。"""
        if msg.data:
            self._car_reached = True
            self.get_logger().info(f'[串口反馈 0x39] 收到下位机车体到位信号 (state={self.state})')

    def _apply_task_code(self, data):
        """解析并应用任务码。"""
        parsed = QRDetector.parse_qr_data(data)
        if parsed is None:
            self._publish_status('task_parse_failed: need exactly 4 groups of 3 ASCII digits: ' + str(data))
            return False
        if not parsed['parse_ok']:
            self._publish_status('task_rejected: ' + parsed['error'])
            return False
        for name in ('batch1_colors', 'batch1_positions', 'batch2_colors', 'batch2_positions'):
            setattr(self, name, list(parsed[name]))
        self.applied_task_code = parsed['code']
        self.current_batch = 1
        self.color_to_ring = dict(zip(self.batch1_colors, self.batch1_positions))
        self._first_round_colors, self._slot_colors = [], []
        return True

    def _send_qrcode_to_stm32(self, code):
        """向串口桥连发 10 帧 QRCODE 指令，供下位机屏幕显示。"""
        for _ in range(10):
            cmd = String()
            cmd.data = f'QRCODE {code}'
            self.pub_serial_cmd.publish(cmd)
        self.get_logger().info(f'已发送任务码到下位机: {code}')

    def _trigger_qr_scan(self):
        """同时触发独立扫码节点 (/qr_scan/trigger) 与主摄像头本地 QRDetector。"""
        self._qr_trigger_sent = True
        self._qr_scan_trigger_time = time.time()
        pub_trigger = getattr(self, 'pub_qr_trigger', None)
        if pub_trigger is not None:
            msg = Bool()
            msg.data = True
            pub_trigger.publish(msg)
        detector = getattr(self, 'qr_detector', None)
        if detector is not None and getattr(self, 'qr_use_main_camera', True):
            detector.start_scan()

    def _release_qr_scanner(self):
        """扫码完成后停止并释放本地 QRDetector 及独立扫码节点/摄像头。"""
        detector = getattr(self, 'qr_detector', None)
        if detector is not None:
            detector.stop_scan()
            self.qr_detector = None
        pub_trigger = getattr(self, 'pub_qr_trigger', None)
        if pub_trigger is not None:
            msg = Bool()
            msg.data = False
            pub_trigger.publish(msg)

    def _on_qr_code_detected(self, data, source='扫码'):
        """统一处理扫描到的任务码：校验、下发下位机并切换至原料区。"""
        text = str(data).strip()
        self._qr_last_raw = text
        self._qr_search_moving = False
        if not self._apply_task_code(text):
            self.get_logger().warn(f'[{source}] 识别内容不是有效 4 组任务码: {text}，继续扫码')
            self._trigger_qr_scan()
            return False

        self._release_qr_scanner()
        code = getattr(self, 'applied_task_code', text)
        self._send_qrcode_to_stm32(code)
        self.get_logger().info(
            f'[{source}] 任务码解析成功: {code} | '
            f'第1批颜色={self.batch1_colors} 位置={self.batch1_positions}, '
            f'第2批颜色={self.batch2_colors} 位置={self.batch2_positions}'
        )
        self._publish_status(f'goto_qr: scanned {code}, navigating to material area')
        self.state = STATE_GOTO_MATERIAL
        self._send_navigate(2)
        return True

    def _use_fallback_task_code(self, source='固定任务码'):
        """使用预设固定任务码并切至原料区。"""
        if not self._apply_task_code(self.task_code):
            self._publish_status('goto_qr: no QR, invalid fixed task_code: ' + str(self.task_code))
            return False
        self._release_qr_scanner()
        code = getattr(self, 'applied_task_code', self.task_code)
        self._send_qrcode_to_stm32(code)
        self.get_logger().info(f'[{source}] 已加载固定任务码: {code}')
        self._publish_status(f'goto_qr: using fallback {code}, navigating to material area')
        self.state = STATE_GOTO_MATERIAL
        self._send_navigate(2)
        return True

    def qr_result_callback(self, msg):
        """接收 /qr_scan/result 话题的二维码扫描结果。"""
        if self.state != STATE_GOTO_QR or not getattr(msg, 'detected', False):
            return
        if not getattr(self, '_qr_arrived', True):
            return
        self.get_logger().info(f'收到扫码节点结果: {msg.data}')
        self._on_qr_code_detected(msg.data, source='扫码节点 /qr_scan/result')

    def _request_connection(self):
        now = time.monotonic()
        if now - self._last_connect_request >= 2.0:
            self._last_connect_request = now
            self.protocol.connect()

    def _send_navigate(self, zone_id):
        """
        进入新的地点导航阶段：重置标志位，打印操作卡片，可选发送 MOVE_ABS 指令。
        """
        self._manual_arrive_requested = False
        self._car_reached = False
        self._nav_start_time = time.time()
        self._current_nav_zone = zone_id
        self._nav_prompt_shown = False

        if self.send_nav_cmd:
            for _ in range(10):
                cmd = String()
                cmd.data = f'MOVE_ABS {zone_id}'
                self.pub_serial_cmd.publish(cmd)
            self.get_logger().info(f'导航指令已发布: MOVE_ABS {zone_id} ×10 '
                                   '(串口桥编码为 0x21，等待到位确认)')
        else:
            self.get_logger().info(f'导航发送已关闭: 目标区域 {zone_id}，不发送 MOVE_ABS / 0x21')

        zone_name = ZONE_NAMES.get(zone_id, f'区域{zone_id}')
        target = self.nav_targets.get(zone_id, [0, 0, 50])
        self.get_logger().info(f'开始导航阶段 -> {zone_name}: {target} (等待手动按键到位)')
        self._print_nav_banner()

    def _check_nav_arrived(self):
        """
        检查导航是否完成：
        1. 手动按键或话题确认 (最高优先级)
        2. 下位机 car_reached 到位信号 (兼容)
        3. 超时推进 (仅在 nav_timeout_sec > 0 时有效，默认 0.0 不超时)
        """
        if self._manual_arrive_requested:
            self._manual_arrive_requested = False
            self._car_reached = False
            self._nav_prompt_shown = False
            return True

        if self._car_reached:
            self._car_reached = False
            self._nav_prompt_shown = False
            self.get_logger().info('下位机到位信号推进成功！')
            return True

        if self.nav_timeout > 0.0 and (time.time() - self._nav_start_time > self.nav_timeout):
            self._nav_prompt_shown = False
            self.get_logger().warn(f'导航超时 ({self.nav_timeout}s)，自动继续下一步')
            return True

        # 定期输出提醒 (每 12 秒)
        now = time.time()
        if now - self._last_reminder_time >= 12.0:
            self._last_reminder_time = now
            prompt = NAV_STATE_PROMPTS.get(self.state)
            title = prompt['title'] if prompt else self.state
            self.get_logger().info(f'{title}: 等待到位确认；{self._arrival_input_hint()}')

        return False

    def _get_batch_data(self):
        """获取当前批次的颜色和位置列表"""
        if self.current_batch == 1:
            return self.batch1_colors, self.batch1_positions
        else:
            return self.batch2_colors, self.batch2_positions

    # ---------------- 各作业阶段启动与完成 ----------------

    def _start_stage(self, stage):
        tt, proc, repo, stack = self.modules
        timeout = self.get_parameter('tested_action_timeout_sec').value
        model = self.get_parameter('tested_model_path').value
        detector = None
        future = getattr(self, '_turntable_model_future', None)
        if stage == 'turntable' and future is not None:
            if not future.done():
                self._pending_stage = stage
                self._publish_status(
                    f'{self.state}: arrival confirmed, waiting YOLO warmup')
                return
            try:
                detector, elapsed = future.result()
            except Exception as error:
                raise RuntimeError(f'YOLO 预加载/预热失败: {error}') from error
            if os.path.realpath(detector.model_path) != os.path.realpath(model):
                raise RuntimeError('YOLO 模型路径已改变，请重启节点以重新预加载')
            self.get_logger().info(f'复用已预热 YOLO 模型 (后台准备耗时 {elapsed:.2f}s)')
        self._pending_stage = None
        stage_started = time.monotonic()
        self.protocol.is_crane_done, self.protocol.on_rx_data = False, None
        self._manual_arrive_requested = False
        colors, positions = self._get_batch_data()

        if stage == 'turntable':
            args = tt.parse_args([])
            args.order = list(colors)
            # 按任务颜色顺序装入车槽1/2/3，粗加工按同一顺序逐项放置。
            args.task_map = {color: slot for slot, color in enumerate(colors, 1)}
            args.model = model
            self.flow = tt.MergeTurntableLoop(
                args, self.flow_log, protocol=self.protocol, detector=detector)
        elif stage == 'process':
            # 颜色与位置逐项对应，按指令码第2/4组的原始顺序放置。
            args = proc.parse_args(['--colors', *map(str, colors),
                                    '--positions', *map(str, positions),
                                    '--grab-colors', *map(str, colors)])
            args.model, args.timeout = model, timeout
            from agv_vision.ring_process_task import RingProcessTask
            for name, value in getattr(self, 'ring_vision_config', {}).items():
                setattr(args, name, value)
            self.flow = RingProcessTask(args, self.flow_log, protocol=self.protocol)
            self.get_logger().info('粗加工模块: 数字缓存放置；抓回检查裸露数字跳过空环，YOLO定位物料')
        elif stage == 'repository':
            args = repo.parse_args(['--colors', *map(str, self.batch1_colors),
                                    '--positions', *map(str, self.batch1_positions),
                                    '--slot-colors', *map(str, self._slot_colors)])
            args.timeout = timeout
            for name, value in getattr(self, 'ring_vision_config', {}).items():
                setattr(args, name, value)
            self.flow = repo.RingPlaceTest(args, self.flow_log, protocol=self.protocol)
            self.get_logger().info('暂存模块: 环内印刷数字识别与缓存放置')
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
        self._stage_preview = StagePreview(stage, self.flow)
        self.state = f'b{self.current_batch}_{stage}'
        self._consumed_frame = self._frame_number
        self.get_logger().info(f'===== 批次 {self.current_batch} 开始作业: {stage} '
                             f'(阶段创建 {time.monotonic() - stage_started:.3f}s) =====')
        self._publish_status(f'{self.state}: starting, waiting next camera frame')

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

        self.get_logger().info(f'===== 批次 {self.current_batch} 作业完成: {stage} =====')
        self.flow, self.stage = None, None
        self._stage_preview = None
        self.protocol.is_crane_done, self.protocol.on_rx_data = False, None
        self._manual_arrive_requested = False

        if stage == 'turntable':
            zone, state = 3, STATE_GOTO_PROC1 if self.current_batch == 1 else STATE_GOTO_PROC2
        elif stage == 'process':
            zone, state = 4, STATE_GOTO_REPO1 if self.current_batch == 1 else STATE_GOTO_REPO2
        elif stage == 'repository':
            self.current_batch = 2
            zone, state = 2, STATE_GOTO_MATERIAL
        else:
            zone, state = 0, STATE_GOTO_START

        self.state = state
        self._send_navigate(zone)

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
            received_at = getattr(self, '_last_frame_time', None)
            if (self._current_frame is None or received_at is None
                    or time.monotonic() - received_at >= 1.0):
                self._publish_status(f'{self.state}: waiting camera /camera/image_raw (no new frame)')
            return
        self._consumed_frame = self._frame_number
        flow = self.flow
        flow.frame_stamp_ns = getattr(self, '_current_frame_stamp_ns', None)
        cutoff = self.protocol.ring_shift_channel.done_stamp_ns
        if cutoff and (flow.frame_stamp_ns is None or flow.frame_stamp_ns <= cutoff):
            self._publish_status('RING_SHIFT: waiting frame captured after DONE/recovery')
            return
        width, height = flow.args.res, flow.args.res * 3 // 4
        frame = self._current_frame
        if frame.shape[1] * 3 != frame.shape[0] * 4:
            raise ValueError('已测脚本的相机标定要求4:3图像')
        if frame.shape[:2] != (height, width):
            frame = cv2.resize(frame, (width, height))
        done = self._stage_preview.step_frame(frame)
        # 保存已叠加检测结果的画面，供窗口及 ROS 图像话题共用。
        try:
            self._display_frame = self._stage_preview.draw(frame)
        except Exception as error:
            # 观测故障不能让刚执行的机械动作失去后续完成处理。
            if not getattr(self._stage_preview, 'error_logged', False):
                self.get_logger().warn(f'检测标注绘制失败，显示相机原图: {error}')
                self._stage_preview.error_logged = True
            self._display_frame = frame.copy()
        self._display_frame_number = self._frame_number
        self._display_state = self.state
        reason = (getattr(flow, 'reason', '') or getattr(flow, '_reason', '')
                  or getattr(flow, '_stream_reason', ''))
        progress = self._turntable_progress()
        self._publish_status(f'{self.state}: {flow.phase} {progress} {reason}'.strip())
        if done:
            self._finish_stage()

    # ---------------- 状态机主循环 ----------------

    def state_machine_tick(self):
        try:
            self._advance_state_machine()
        except Exception as error:
            self.state = 'tested_error'
            if self.stage == 'process' and self.flow is not None:
                self.flow.close()
            self.get_logger().error(f'流程执行异常停止: {error}')
            self._publish_status(f'tested_error: {error}')
        finally:
            self._refresh_preview()

    def _advance_state_machine(self):
        if self.state == 'tested_error':
            return
        if self._await_mcu_startup():
            return
        if self.require_serial_bridge and not self.protocol.is_connected:
            self._request_connection()
            # 人工导航不依赖串口；实际作业及启用 MOVE_ABS 的模式仍需连接。
            if (self.flow is not None or self.send_nav_cmd
                    or self.state in (STATE_GOTO_MATERIAL, STATE_GOTO_PROC1,
                                      STATE_GOTO_PROC2, STATE_GOTO_REPO1, STATE_GOTO_REPO2)):
                confirmed = 'yes' if self._manual_arrive_requested else 'no'
                self._publish_status(f'{self.state}: waiting serial bridge '
                                     f'/serial_bridge/status=connected; arrive_confirmed={confirmed}')
                return
        if getattr(self, '_pending_stage', None) is not None:
            self._start_stage(self._pending_stage)
            return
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
        else:
            self._publish_status(f'{self.state}: waiting manual arrive (Enter / Space)')

    def _state_idle(self):
        """初始状态，根据配置进入二维码区或直奔原料区"""
        self._publish_status('idle: starting, waiting manual advance')
        self._goto_qr_nav_sent = False
        self._qr_arrived = False
        self._qr_trigger_sent = False
        self._qr_scan_trigger_time = 0.0
        self._qr_search_count = 0
        self._qr_search_moving = False
        self._qr_last_raw = ''

        if self.skip_qr_wait:
            if not self._apply_task_code(self.task_code):
                self.state = 'tested_error'
                return
            code = getattr(self, 'applied_task_code', self.task_code)
            self._send_qrcode_to_stm32(code)
            self.get_logger().info(f'跳过二维码阶段, 直接加载固定任务码: {code}')
            self.state = STATE_GOTO_MATERIAL
            self._send_navigate(2)
        else:
            self.state = STATE_GOTO_QR
            self._send_navigate(1)
            self._goto_qr_nav_sent = True

    def _draw_qr_overlay(self, frame):
        """在主相机画面上叠加当前扫码状态提示。"""
        overlay = frame.copy()
        count = getattr(self, '_qr_search_count', 0)
        last_raw = getattr(self, '_qr_last_raw', '')
        cv2.putText(overlay, f'QR SCANNING... (retry={count})', (12, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        if last_raw:
            cv2.putText(overlay, f'Last read: {last_raw}', (12, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
        return overlay

    def _handle_goto_qr(self):
        """二维码区阶段：按键确认到达后触发扫码；扫到有效任务码后发 STM32 并进入第 1 轮原料区。"""
        if not self._goto_qr_nav_sent:
            self._send_navigate(1)
            self._goto_qr_nav_sent = True

        if not getattr(self, '_qr_arrived', False):
            if not self._check_nav_arrived():
                self._publish_status('goto_qr: waiting manual arrive at QR board...')
                return
            self._qr_arrived = True
            if not getattr(self, 'enable_qr_scan', True):
                self._use_fallback_task_code(source='固定任务码(扫码已停用)')
                return
            self._trigger_qr_scan()
            self.get_logger().info('到达二维码板位置，已触发扫码，等待识别 4 组任务码...')
            self._publish_status('goto_qr: arrived, scanning QR code...')
            return

        if not getattr(self, 'enable_qr_scan', True):
            self._use_fallback_task_code(source='固定任务码(扫码已停用)')
            return

        if self._manual_arrive_requested:
            self._manual_arrive_requested = False
            self._trigger_qr_scan()
            self.get_logger().info('已手动重新触发扫码，请将摄像头对准二维码板')
            self._publish_status('goto_qr: rescan QR triggered...')

        detector = getattr(self, 'qr_detector', None)
        if (detector is not None and getattr(self, 'qr_use_main_camera', True)
                and self._current_frame is not None and self._consumed_frame != self._frame_number):
            self._consumed_frame = self._frame_number
            frame = self._current_frame
            if not detector.is_scanning:
                detector.start_scan()
            success, data = detector.process_frame(frame)
            self._display_frame = self._draw_qr_overlay(frame)
            self._display_frame_number = self._frame_number
            self._display_state = self.state
            if success and data:
                self._on_qr_code_detected(data, source='主相机扫码')
                return

        timeout = float(getattr(self, 'qr_scan_timeout', 6.0))
        if timeout > 0.0 and (time.time() - self._qr_scan_trigger_time > timeout):
            self._qr_search_count += 1
            self._trigger_qr_scan()
            self.get_logger().warn(
                f'扫码超时 ({timeout:.0f}s)，已自动重触发第 {self._qr_search_count} 次扫码；'
                '请调整二维码角度/距离，或发 /task/cmd fallback 使用固定任务码'
            )
            self._publish_status(f'goto_qr: scan timeout, retry #{self._qr_search_count}...')

    def _state_all_done(self):
        """全部完成"""
        if not self._all_done_logged:
            self._all_done_logged = True
            print("\n" + "═" * 70)
            print("  🎉🎉🎉 搬运与码垛全部比赛任务圆满完成 (ALL_DONE)！ 🎉🎉🎉")
            print("═" * 70 + "\n")
        self._publish_status('ALL_DONE: competition task complete')

    def _publish_status(self, text):
        self._status_text = text
        now = time.monotonic()
        status_key = tuple(text.split()[:2])
        elapsed = now - self._last_status_log_time
        if (status_key != self._last_status_key or elapsed >= 5.0
                or (text != self._last_status_logged and elapsed >= 1.0)):
            self.get_logger().info(text)
            self._last_status_logged, self._last_status_log_time = text, now
            self._last_status_key = status_key
        msg = String()
        msg.data = text
        self.pub_status.publish(msg)

    def _refresh_preview(self):
        """等待导航、串口或相机时也刷新画面和状态，窗口按键只确认导航到位。"""
        frame = self._current_frame
        if (getattr(self, '_display_frame_number', -1) != self._frame_number
                or getattr(self, '_display_state', None) != self.state):
            self._display_frame = (frame.copy() if frame is not None
                                   else np.zeros((480, 640, 3), dtype=np.uint8))
            self._display_frame_number, self._display_state = self._frame_number, self.state
        display = self._display_frame.copy()
        serial = 'connected' if self._bridge_connected else 'disconnected'
        if not self.require_serial_bridge:
            serial += ' (optional)'
        received_at = getattr(self, '_last_frame_time', None)
        camera = ('no image' if frame is None else
                  f'frame #{self._frame_number}' if received_at is None else
                  f'last frame {time.monotonic() - received_at:.1f}s ago')
        # 状态栏加在画面下方，保留各测试脚本原有的检测标注。
        display = cv2.copyMakeBorder(display, 0, 130, 0, 0, cv2.BORDER_CONSTANT)
        progress = self._turntable_progress()
        lines = [f'STATE: {self.state} | SERIAL: {serial} | {progress}'.rstrip(' |'),
                 f'CAMERA: {camera} | START TASK / CONFIRM ARRIVAL',
                 getattr(self, '_status_text', '')]
        for i, line in enumerate(lines):
            text_width = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, 0.43, 1)[0][0]
            font_scale = 0.43 * min(1.0, (display.shape[1] - 16) / max(text_width, 1))
            cv2.putText(display, line, (8, display.shape[0] - 106 + 25 * i),
                        cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 220, 255), 1)
        self._preview_button_rect = (8, display.shape[0] - 38,
                                     min(238, display.shape[1] - 8), display.shape[0] - 8)
        x1, y1, x2, y2 = self._preview_button_rect
        enabled = self.state in NAV_STATE_PROMPTS and self.flow is None
        pending = self._manual_arrive_requested
        scanning_qr = (self.state == STATE_GOTO_QR and getattr(self, '_qr_arrived', False)
                       and getattr(self, 'enable_qr_scan', True))
        if not enabled:
            label = 'BUSY: WAIT FOR JOB'
        elif pending:
            label = 'RESCAN REQUESTED' if scanning_qr else 'ARRIVAL RECORDED'
        else:
            label = 'RESCAN QR (Enter)' if scanning_qr else 'CONFIRM ARRIVAL (Enter)'
        color = (0, 120, 0) if enabled and not pending else (70, 70, 70)
        cv2.rectangle(display, (x1, y1), (x2, y2), color, -1)
        cv2.putText(display, label, (x1 + 8, y2 - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.43, (255, 255, 255), 1)
        self._preview_start_rect = (250, y1, min(430, display.shape[1] - 8), y2)
        sx1, sy1, sx2, sy2 = self._preview_start_rect
        start_enabled = self._manual_start_available()
        gate = getattr(self, 'screen_start_gate', None)
        start_label = ('TASK STARTED' if gate is not None and gate.started else
                       'WAIT SERIAL' if getattr(self, '_start_request_status', {}).get('pending') else
                       'START REQUESTED' if self.state == 'wait_screen_start' and
                       time.monotonic() - getattr(self, '_manual_start_sent_at', float('-inf')) < 2.
                       else 'START TASK')
        cv2.rectangle(display, (sx1, sy1), (sx2, sy2), (150, 85, 0) if start_enabled else (70, 70, 70), -1)
        cv2.putText(display, start_label, (sx1 + 8, sy2 - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.43, (255, 255, 255), 1)
        self._publish_image(display)
        if not getattr(self, 'show_debug', False):
            return
        try:
            if not self._window_open:
                cv2.namedWindow(self._window_name, cv2.WINDOW_NORMAL)
                cv2.setMouseCallback(self._window_name, self._on_preview_mouse)
                self._window_open = True
            cv2.imshow(self._window_name, display)
            key = cv2.waitKey(1) & 0xff
            if key in (10, 13, 32, ord('c'), ord('C'), ord('n'), ord('N')):
                self.trigger_manual_arrive(source='画面按键')
        except cv2.error as error:
            self.show_debug = False
            self.get_logger().warn(f'画面窗口不可用，继续发布 ROS 图像: {error}')

    def _on_preview_mouse(self, event, x, y, flags, param):
        start_rect = getattr(self, '_preview_start_rect', None)
        if event == cv2.EVENT_LBUTTONDOWN and start_rect is not None:
            x1, y1, x2, y2 = start_rect
            if x1 <= x <= x2 and y1 <= y <= y2:
                self.trigger_manual_start()
                return
        rect = getattr(self, '_preview_button_rect', None)
        if (event != cv2.EVENT_LBUTTONDOWN or rect is None or self.flow is not None
                or self.state not in NAV_STATE_PROMPTS or self._manual_arrive_requested):
            return
        x1, y1, x2, y2 = rect
        if x1 <= x <= x2 and y1 <= y <= y2:
            self.trigger_manual_arrive(source='画面按钮')

    def _publish_image(self, frame):
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            self.pub_processed.publish(msg)
        except Exception as error:
            now = time.monotonic()
            if now - getattr(self, '_last_image_publish_error', 0.0) >= 5.0:
                self._last_image_publish_error = now
                self.get_logger().warn(f'预览图像发布失败: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TaskManagerNodeManual()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
