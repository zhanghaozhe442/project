#!/usr/bin/env python3
"""放置→抓取 全流程串口测试 (0x31帧格式见 ring_serial_protocol.py)

流程 (与流程图一一对应):
  放置阶段 (按 --colors/--positions 的任务码顺序):
    1) i=1, 发送 i 号环坐标: 每帧 CIRCLE_CENTRE(0x31) 流 (环心-死区中心 偏移mm)
    2) 首次成功发送0x31即开始等待0x43完成反馈，禁止本件因丢环盲目粗移
    3) 持续发送坐标流，--dz-frames 只用于视觉到位显示
    4) 收到 0x43 crane_done, 放置完毕 -> i++ 回到 1); i>3 进入抓取阶段

  抓取阶段 (按 --grab-colors 的物料顺序抓回，默认同放置):
    1) 检测实际环心；默认以印刷数字确认环号，已放物料颜色辅助验证
    2) 按任务码环位顺序选择当前目标环坐标, 1/2/3 必须是物理位置
    3) 发送该物理环XY及二维码映射的转盘槽位的14字节0x33，Z仅本地使用，不发CIRCLE_CENTRE
    4) 坐标发送成功后, 开始等待0x43完成反馈, 并继续坐标流
    5) 收到 0x43, 抓取完毕 -> 下一个物理环；1/2/3 完成后 DONE

本脚本仅发送 CIRCLE_CENTRE(0x31)、RAWDATA(0x33)，0x44/0x42发送已注释;
0x31的 stable 字段改为 float32 LE 偏航角(度), 总长14字节, 环号使用uint16 LE; 0x61发送已注释。
实际对准/移动/夹爪动作由下位机自行完成。

用法:
    python test/test_ring_place_grab.py
    python test/test_ring_place_grab.py /dev/ttyUSB0
    python test/test_ring_place_grab.py --camera 0 --res 640 --port /dev/ttyUSB0
    python test/test_ring_place_grab.py --timeout 60
    python test/test_ring_place_grab.py --headless  # 强制无窗口

无 DISPLAY 时自动无窗口运行，按键直接在终端输入，无需回车；Ctrl+C 退出。
浏览器预览默认开启: http://<NX_IP>:8080/ (--web-port 0 关闭)，
SSH 登录时可直接查看检测画面与控制阶段状态。
    python test/test_ring_place_grab.py --align-center -20 -30
    python test/test_ring_place_grab.py --ros   # 串口收发记录发到ROS话题

调试 (另开终端):
    ros2 topic echo /ring_place_grab/serial_log

按键:
    q        退出
    s        截图
    c/空格   串口未连接时: 模拟收到 crane_done (推进流程)
    r        从放置阶段环1重新开始
"""

import argparse
import math
import os
import select
import sys
import termios
import threading
import tty
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR in sys.path:
    sys.path.remove(PROJECT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.ring_slot_tracker import RingSlotTracker
from agv_vision.ring_view_search import RingViewSearch, add_arguments as add_view_search_arguments
from agv_vision.ring_shift_controller import gate_visual
from agv_vision.ring_digit_reader import RingDigitReader
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.async_ring_identifier import AsyncRingIdentifier, identify_placed_materials
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.detection_filter import EmaFilterAngle
from web_view import WebViewer, display_available
from ring_serial_protocol import RingSTM32Protocol as STM32Protocol

from material_serial import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)

INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

PLACE_ORDER = (1, 2, 3)     # 放置顺序 i=1→2→3
GRAB_ORDER = (1, 2, 3)      # 未指定任务时的默认抓回顺序；实际随本批任务环位
# CRANE_ACTION_PLACE = 0    # 0x44发送停用

SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

# 死区矩形尺寸 (像素): (长x, 宽y) —— 目标环心像素须落在此矩形内
# 可直接改这里, 或运行时用 --dz-size LEN WID 覆盖
DZ_SIZE_PX = (6.0, 4.0)

PHASE_PLACE = 'place'
PHASE_GRAB = 'grab'
PHASE_DONE = 'done'


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='按任务码顺序放置(0x31)后按物料同序抓回(0x33)，收到0x43推进')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='分辨率 (默认640)')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次成功发送当前件坐标后等待 crane_done 的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--colors', nargs=3, type=int, choices=range(1, 7),
                   help='二维码本批的三个物料颜色，按抓取顺序填写')
    p.add_argument('--positions', nargs=3, type=int, choices=(1, 2, 3),
                   help='与 --colors 逐项对应的放置环位')
    p.add_argument('--grab-colors', nargs=3, type=int, choices=range(1, 7),
                   help='抓回的物料顺序及车上槽位1/2/3颜色；默认与放置顺序相同')
    p.add_argument('--ring-id-mode', choices=('digits', 'tracking'), default='digits',
                   help='环号来源：默认识别环内印刷数字；tracking仅保留旧版调试')
    p.add_argument('--ring-ocr-model-dir', default=None,
                   help='离线环号OCR模型目录')
    # NX 上 OCR 单次约2秒，默认放宽确认条件；需要原严格模式时用 --ocr-strict。
    p.add_argument('--ocr-min-conf', type=float, default=0.6,
                   help='OCR数字最低置信度 (默认 %(default)s，原严格值0.92)')
    p.add_argument('--ocr-confirm', type=int, default=1,
                   help='连续几次OCR结果一致才确认环号 (默认 %(default)s，原严格值3)')
    p.add_argument('--ocr-memory-sec', type=float, default=10.0,
                   help='环号识别后保持多少秒 (默认 %(default)s，原严格值1.5)')
    p.add_argument('--ocr-max-age', type=float, default=6.0,
                   help='后台OCR结果最长有效期秒 (默认 %(default)s，原0.8/NX 3.5)')
    p.add_argument('--ocr-threads', type=int, default=0,
                   help='OCR线程数，0=按CPU核数 (默认 %(default)s，原2)')
    p.add_argument('--ocr-all-rotations', action='store_true',
                   help='每次都识别4个方向(慢)；默认先识别正向，读不出才补其他方向')
    p.add_argument('--ocr-strict', action='store_true',
                   help='恢复原严格参数(0.92/3次/1.5秒/4方向/2线程)')
    p.add_argument('--dz-center', '--align-center', dest='dz_center',
                   type=float, nargs=2, default=[12.0-2, -50.0],
                   metavar=('X', 'Y'),
                   help='死区中心mm；0x31发送(环心-死区中心)偏移，'
                        '--align-center为兼容别名 (默认 %(default)s)')
    p.add_argument('--dz-size', type=float, nargs=2, default=list(DZ_SIZE_PX),
                   metavar=('LEN', 'WID'),
                   help='死区矩形尺寸px (默认 %(default)s): '
                        '目标环心像素须落在 长LENx宽WID 矩形内')
    p.add_argument('--dz-frames', type=int, default=1,
                   help='视觉到位显示所需连续死区帧数，不影响本件开始或0x43接收 '
                        '(默认 %(default)s)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough圆检测缩放比例，0.5=320x240提速约5倍 (默认 %(default)s)')
    p.add_argument('--model', default=os.path.join(PROJECT_DIR, 'best.onnx'),
                   help='抓取物体的 YOLO ONNX 模型路径')
    p.add_argument('--conf', type=float, default=0.25,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place_grab/serial_log',
                   help='ROS2话题名 (默认 %(default)s)')
    p.add_argument('--web-host', default='0.0.0.0',
                   help='内置浏览器预览监听地址 (默认 %(default)s)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='内置浏览器预览端口，0=关闭 (默认 %(default)s)')
    p.add_argument('--headless', '--no-gui', action='store_true',
                   help='无窗口运行，按键从终端读取；未设置 DISPLAY 时自动开启')
    add_view_search_arguments(p)
    args = p.parse_args(argv)
    try:
        RingViewSearch.from_args(args)
    except ValueError as error:
        p.error(str(error))
    args.headless = args.headless or not display_available()
    if (args.colors is None) != (args.positions is None):
        p.error('--colors 与 --positions 必须同时指定')
    if args.colors is not None and (len(set(args.colors)) != 3 or sorted(args.positions) != [1, 2, 3]):
        p.error('颜色不能重复，位置必须为 1/2/3 的排列')
    if args.grab_colors is not None and (args.colors is None
                                       or sorted(args.grab_colors) != sorted(args.colors)):
        p.error('--grab-colors 必须与 --colors 包含相同的三个物料')
    args.port = args.port or args.port_opt
    scale = args.res / 640.0
    if args.min_radius is None:
        args.min_radius = max(6, int(20 * scale))
    if args.max_radius is None:
        args.max_radius = int(180 * scale)
    if args.min_dist is None:
        args.min_dist = max(8, int(30 * scale))
    return args


class TerminalKeyboard:
    """无窗口模式从当前终端读取单键，离开时恢复终端设置。"""

    def __init__(self, enabled):
        self.enabled = enabled
        self.fd = None
        self.saved = None

    def __enter__(self):
        if not self.enabled:
            return self
        if not sys.stdin.isatty():
            print('ℹ️  标准输入不是终端，按键不可用；SSH 交互请使用 ssh -t，Ctrl+C 退出')
            return self
        try:
            self.fd = sys.stdin.fileno()
            self.saved = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)  # 保留 Ctrl+C 信号，不等待回车。
        except (OSError, ValueError, termios.error) as exc:
            self.__exit__(None, None, None)
            print(f'⚠️  终端按键初始化失败: {exc}；可用 Ctrl+C 退出')
        return self

    def read(self):
        if self.fd is None:
            return -1
        ready, _, _ = select.select([self.fd], [], [], 0)
        if not ready:
            return -1
        key = os.read(self.fd, 1)
        return key[0] if key else -1

    def __exit__(self, *_):
        if self.saved is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
            except (OSError, termios.error):
                pass
        self.fd = None
        self.saved = None


def usb_serial_devices():
    import glob
    ports = set()
    for pattern in ('/dev/ttyUSB[0-9]*', '/dev/ttyACM[0-9]*'):
        ports.update(glob.glob(pattern))
    return sorted(ports)


def connect_serial(port):
    """优先指定端口, 否则自动搜索 USB 串口; 失败返回未连接的对象"""
    tried = []
    if port:
        tried.append(port)
        proto = STM32Protocol(port=port, baud=115200)
        if proto.connect():
            print(f'✅ 串口已连接: {port}')
            return proto
        print(f'⚠️  端口 {port} 连接失败, 自动搜索...')

    devs = usb_serial_devices()
    if devs:
        print(f'🔍 发现 USB 串口: {", ".join(devs)}')
    for dev in devs:
        if dev in tried:
            continue
        proto = STM32Protocol(port=dev, baud=115200)
        if proto.connect():
            print(f'✅ 串口自动搜索成功: {dev}')
            return proto

    fallback = port or (devs[0] if devs else '/dev/ttyUSB0')
    proto = STM32Protocol(port=fallback, baud=115200)
    print(f'⚠️  未连接串口 ({fallback}), 可用 c/空格 键模拟 crane_done')
    return proto


def ros_available():
    """检测当前 shell 是否已 source ROS2 环境 (rclpy 可导入)"""
    if not os.environ.get('ROS_DISTRO'):
        return False
    try:
        import rclpy  # noqa: F401
        return True
    except Exception:
        return False


class RosSerialLogPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place_grab/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (CIRCLE_CENTRE / RAWDATA)
      RX ...  STM32→上位机 (crane_done / 其他原始帧)
    """

    def __init__(self, topic='/ring_place_grab/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'ring_place_grab_log_{os.getpid()}')
        self._pub = self._node.create_publisher(String, topic, 10)
        self._executor = SingleThreadedExecutor(
            context=self._node.context)
        self._executor.add_node(self._node)
        import threading
        self._spin_thread = threading.Thread(
            target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def publish(self, text):
        try:
            msg = self._String()
            dt = time.time() - self._t0
            msg.data = f'[{dt:7.2f}s #{self._count}] {text}'
            self._pub.publish(msg)
            self._count += 1
        except Exception as e:
            print(f'⚠️  ROS2 话题发布失败: {e}')

    def shutdown(self):
        try:
            self._executor.shutdown()
        except Exception:
            pass
        try:
            if self._spin_thread.is_alive():
                self._spin_thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceGrabTest:
    """按指定物料/环位放置(0x31)，按抓回物料顺序装回车槽1/2/3(0x33)。"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.web = None
        self.yaw_filter = EmaFilterAngle(alpha=0.4)

        # 阶段: 放完本批三个任务色，再按本批任务色顺序逐一抓回。
        self.phase = PHASE_PLACE
        self.place_idx = 0          # i-1 (放置)
        self.grab_idx = 0           # 指向 GRAB_ORDER
        self.place_order = tuple(getattr(args, 'positions', None) or PLACE_ORDER)
        colors = getattr(args, 'colors', None)
        self.ring_colors = dict(zip(self.place_order, colors)) if colors else {r: r for r in PLACE_ORDER}
        self.place_colors = [self.ring_colors[r] for r in self.place_order]
        self.grab_colors = list(getattr(args, 'grab_colors', None) or self.place_colors)
        color_to_ring = {color: ring for ring, color in self.ring_colors.items()}
        self.grab_order = tuple(color_to_ring[color] for color in self.grab_colors)
        self.target_ring = self.place_order[0]
        self._placed_rings = set()
        self.place_count = 0
        self.grab_count = 0
        self.last_mm = None
        self.cc_count = 0
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0
        # 各槽位像素位置/代号 (绘制用)
        self._slot_px = {}
        self._slot_labels = []
        self._materials = []
        self.dz_center = tuple(map(float, args.dz_center))
        self.align_center = self.dz_center  # 兼容旧属性名
        self.dz_size = tuple(map(float, args.dz_size))
        self.dz_frames_required = max(1, args.dz_frames)
        self._dz_count = 0
        self._waiting_done = False
        self.view_search = RingViewSearch.from_args(args)

        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or (args.res, args.res * 3 // 4)
            if (self.width, self.height) != (args.res, args.res * 3 // 4):
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        else:
            self.cap, self.cam_idx = open_camera(args.camera)
            if self.cap is None:
                raise SystemExit(
                    f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
                )
            # 尽量开启 MJPG 与 30FPS 最小缓冲，避免 USB2.0 YUYV 限制在 ~15FPS
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.width, self.height = set_camera_resolution(
                self.cap, args.res, int(args.res * 0.75)
            )

        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], ring_diameter_mm=50.0,
            material_diameter_mm=50.0,
        )

        hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
        self.detector = RingDetector({
            'center_x': self.width // 2,
            'center_y': self.height // 2,
            'min_radius': args.min_radius,
            'max_radius': args.max_radius,
            'hough_param1': 100.0,
            'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
            'min_dist': args.min_dist,
            'hough_scale': hough_scale,
            'min_group_circles': 2 if hough_scale < 1.0 else 3,
            'stability_frames': 8,
            'stability_threshold': 5.0,
            'color_detect': True,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.material_detector = YoloDetector(
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.converter.cx, center_y=self.converter.cy,
        )

        self.digit_reader = None
        self.identity_worker = None
        if args.ring_id_mode == 'digits':
            if args.ocr_strict:
                self.digit_reader = RingDigitReader(model_dir=args.ring_ocr_model_dir)
                self.slot_tracker = NumberedRingTracker(match_dist=90.0 * self.width / 640.0,
                                                        memory_seconds=1.5)
                self.identity_worker = AsyncRingIdentifier(self.digit_reader, self.material_detector)
            else:
                self.digit_reader = RingDigitReader(
                    model_dir=args.ring_ocr_model_dir, min_confidence=args.ocr_min_conf,
                    upright_first=not args.ocr_all_rotations, rotation_margin=0.0,
                    threads=args.ocr_threads, use_cuda='auto')
                self.slot_tracker = NumberedRingTracker(
                    match_dist=90.0 * self.width / 640.0, confirm_frames=max(1, args.ocr_confirm),
                    min_confidence=args.ocr_min_conf, memory_seconds=args.ocr_memory_sec,
                    strict_revision=False)
                self.identity_worker = AsyncRingIdentifier(
                    self.digit_reader, self.material_detector,
                    interval=0.05, max_age=args.ocr_max_age)
            print(f'✅ 环号OCR: strict={args.ocr_strict} conf>={self.slot_tracker.min_confidence} '
                  f'confirm={self.slot_tracker.confirm_frames} memory={self.slot_tracker.memory_seconds}s '
                  f'max_age={self.identity_worker.max_age}s upright_first={self.digit_reader.upright_first}')
        else:
            self.slot_tracker = RingSlotTracker(
                max_id=3, match_dist=90.0 * self.width / 640.0,
                lost_frames=8, ghost_frames=30,
            )

        self.stm32 = protocol if protocol is not None else connect_serial(args.port)
        self.stm32.on_rx_data = self._on_rx

    # ---------------- 发送 ----------------

    def _ros_log(self, text):
        """串口收发记录 -> ROS话题 (未启用则忽略)"""
        if self.ros_pub is not None:
            self.ros_pub.publish(text)

    def _on_rx(self, name, raw):
        """每收到一帧下位机数据 -> ROS话题记录"""
        self._ros_log(f'RX {name} {bytes(raw).hex(" ")}')

    def _send_circle_centre(self, ox, oy, ring_id, yaw_angle, detail=''):
        # 每帧最多调用一次 -> 每帧只发 1 条 CIRCLE_CENTRE (单环中心)
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        source_slot = self.place_idx + 1 if hasattr(self,'place_idx') else int(ring_id)
        if (self.stm32.is_connected
                and self.stm32.circle_centre_send(ox_i, oy_i, source_slot,
                                                 yaw_angle=yaw_angle)):
            self.cc_count += 1
            self._ros_log(f'TX CIRCLE_CENTRE slot={source_slot} ground_ring={self.target_ring} '
                          f'({ox_i},{oy_i})mm yaw_angle={yaw_angle}deg {detail}')
            return True
        return False

    # 0x44发送停用，放置由下位机根据坐标流处理。
    # def _send_crane_place(self, ring_id):
    #     if (self.stm32.is_connected
    #             and self.stm32.crane_execute(CRANE_ACTION_PLACE)):
    #         self._ros_log(f'TX CRANE_EXECUTE(0x44) action=0 (放置环{ring_id})')
    #         return True
    #     return False

    def _send_rawdata_grab(self, material_id, x_mm, y_mm, z_mm=None,
                           target_index=None):
        """0x33 RAWDATA：XY与车上转盘目标槽位，Z仅在上位机使用"""
        if target_index is None:
            colors = getattr(self, 'grab_colors', getattr(self, 'place_colors', ()))
            target_index = (colors.index(material_id) + 1
                            if material_id in colors else 1)
        x_i, y_i = clamp_int16(x_mm), clamp_int16(y_mm)
        if (self.stm32.is_connected
                and self.stm32.rawdata_send(x_i, y_i, target_index)):
            self._ros_log(f'TX RAWDATA(0x33) material={material_id} '
                          f'({x_i},{y_i})mm target_index={target_index}')
            return True
        return False

    # 0x42发送停用，抓取由下位机根据坐标流处理。
    # def _send_select_ring(self, ring_id):
    #     if self.stm32.is_connected and self.stm32.select_ring(int(ring_id)):
    #         self._ros_log(f'TX SELECT_RING(0x42) ring={ring_id} 触发抓取')
    #         return True
    #     return False

    # 0x61单独旋转指令停用, 偏航角随0x31发送。
    # def _send_rotate(self, result):
    #     angle = -(result.get('yaw_angle') or 0.0)
    #     if self.stm32.is_connected:
    #         return self.stm32.car_rotate(angle, speed=0)
    #     return False

    # ---------------- 视觉 ----------------
    # 默认以印刷数字确定物理环号；不要求三环同框，不按左右位置分配编号。

    def _detect_slots(self, result, frame=None):
        if len(result.get('centers_3', [])) == 3:
            centers = result['centers_3']
        elif len(result.get('centers_2', [])) == 2:
            centers = result['centers_2']
        elif result.get('detected'):
            centers = [(result['center_x'], result['center_y'])]
        else:
            centers = []

        dets = [{'cx': float(c[0]), 'cy': float(c[1])} for c in centers]
        reader = getattr(self, 'digit_reader', None)
        worker = getattr(self, 'identity_worker', None)
        if worker is not None:
            # 实时线程只做Hough轨迹关联；OCR/Yolo在后台处理最新快照。
            self.slot_tracker.update(dets, frame=frame)
            placed = getattr(self, '_placed_rings', set())
            context = tuple(sorted((color, ring) for ring, color in self.ring_colors.items() if ring in placed))
            self.slot_tracker.apply_identifications(worker.poll(context))
            tracked = self.slot_tracker.observed_results(dets)
            worker.submit(frame, dets, result, context)
        elif reader is not None:
            reader.annotate(frame, dets, result)
            self._identify_covered_rings(frame, dets, result)
            tracked = self.slot_tracker.update(dets, frame=frame)
        else:
            tracked = self.slot_tracker.update(dets, frame=frame)
        self._slot_tracking_status = self.slot_tracker.status
        slot_mm = {}
        # 槽位像素位置 + 实际代号 (x从左到右, 与 centers_3/centers_2 同序)
        self._slot_px = {}
        labels = {(t['cx'], t['cy']): str(t['slot_id']) for t in tracked}
        self._slot_labels = [labels.get((float(x), float(y)), '?') for x, y in centers]
        for t in tracked:
            self._slot_px[t['slot_id']] = (int(round(t['cx'])),
                                           int(round(t['cy'])))
            mm = self.converter.ring_offset_to_mm(
                t['cx'] - self.detector.center_x,
                t['cy'] - self.detector.center_y,
                result.get('min_radius', self.args.min_radius),
            )
            if mm is not None:
                slot_mm[t['slot_id']] = (mm[0], mm[1])
        return slot_mm

    def _identify_covered_rings(self, frame, detections, result):
        """仅对已反馈放置完成的环，用任务颜色与实测环心交叉验证身份。"""
        placed = getattr(self, '_placed_rings', set())
        if not placed or frame is None or not detections:
            return
        colors_to_ring = {color: ring for ring, color in self.ring_colors.items() if ring in placed}
        material_detections = self.material_detector.detect_all(frame)
        identify_placed_materials(detections, material_detections, colors_to_ring, result)

    def close(self):
        worker = getattr(self, 'identity_worker', None)
        if worker is not None:
            worker.close()

    def _target(self, slot_mm):
        # 目标环不可见时停止坐标流，不能把2号环坐标标成另一个目标环。
        if self.target_ring in slot_mm:
            return self.target_ring, slot_mm[self.target_ring]
        return None, None

    def _target_xy(self, slot_mm):
        return self._target(slot_mm)[1]

    def _dz_center_px(self, result):
        """死区中心像素位置 (当前帧内圈半径估深度, 把 mm 反投影回像素)"""
        min_r = result.get('min_radius') or 0.0
        if min_r < 1.0:
            return None
        z = self.converter.estimate_depth(min_r * 2.0,
                                          self.converter.ring_diameter_mm)
        if z <= 0:
            return None
        return (self.detector.center_x
                + self.dz_center[0] * self.converter.fx / z,
                self.detector.center_y
                + self.dz_center[1] * self.converter.fy / z,
                z)

    def _in_deadzone_px(self, result):
        """目标环心像素是否落在死区矩形内 (DZ_SIZE_PX / --dz-size)"""
        p = self._slot_px.get(self.target_ring)
        d = self._dz_center_px(result)
        if p is None or d is None:
            return False
        half_w = self.dz_size[0] / 2.0
        half_h = self.dz_size[1] / 2.0
        return (abs(p[0] - d[0]) <= half_w
                and abs(p[1] - d[1]) <= half_h)

    def _stream_align(self, result, slot_mm):
        """发送环坐标流，返回本帧是否成功发送；死区计数仅用于显示。"""
        yaw_angle = result.get('yaw_angle')
        # 单环/丢环时的默认0不是有效角度测量, 不混入EMA历史。
        if (result.get('ring_count', 0) >= 2
                and yaw_angle is not None and math.isfinite(yaw_angle)):
            yaw_angle = self.yaw_filter.update(yaw_angle)
        else:
            self.yaw_filter.reset()
            yaw_angle = 0.0
        valid = [r for r in (1, 2, 3) if r in slot_mm]

        rid, target = self._target(slot_mm)
        sent = False
        if target is not None:
            tx, ty = target
            self.last_mm = (tx, ty)
            # 发 (环心 - 死区中心): 下位机把 CIRCLE_CENTRE 坐标趋零,
            # 环心才会停在死区中心。
            sx = tx - self.dz_center[0]
            sy = ty - self.dz_center[1]
            sent = self._send_circle_centre(
                sx, sy, self.target_ring, yaw_angle,
                detail=f'visible={valid} dz={self._dz_count}'
                       f'/{self.dz_frames_required} '
                       f'raw=({tx:.0f},{ty:.0f})')
            self._reason = (f'ring{self.target_ring} send '
                            f'({sx:.1f},{sy:.1f})mm '
                            f'dz={self._dz_count}/{self.dz_frames_required} '
                            f'raw({tx:.0f},{ty:.0f})')
        else:
            self.last_mm = None
            self._reason = (f'waiting ring{self.target_ring} visible... '
                            + getattr(self, '_slot_tracking_status', ''))

        # 死区计数: 仅当前目标环本人可见且坐标有效时判定
        if self.target_ring in valid and self._in_deadzone_px(result):
            self._dz_count += 1
        else:
            self._dz_count = 0

        return sent

    # ---------------- 阶段 ----------------

    def _search_missing_target(self, slot_mm):
        return gate_visual(self,self.target_ring,slot_mm,self.stm32,self._waiting_done)

    def _consume_step_done(self, tag):
        if not self.stm32.is_crane_done:
            return False
        if not self._waiting_done:
            self.stm32.is_crane_done = False
            self._ros_log(f'忽略当前{tag}尚未开始时的旧0x43')
            return False
        search = getattr(self, 'view_search', None)
        if search is not None and search.pending is not None:
            # 明确拒绝应先结束旧粗移占用，再记录本件真实完成工位。
            self._search_missing_target({})
        self._ros_log(f'RX crane_done -> {tag}环{self.target_ring} 完毕')
        self._on_step_done(tag)
        return True

    def step_place(self, result, slot_mm):
        """首次成功发送0x31即开始本件，持续发坐标，收到0x43后i++。"""
        if self._consume_step_done('放置'):
            return
        if self._search_missing_target(slot_mm):
            self._check_timeout('放置')
            return
        target_sent = self._stream_align(result, slot_mm)

        if not self._waiting_done and target_sent:
            # self._send_crane_place(self.target_ring)  # 0x44停用
            self._waiting_done = True
            self._send_t0 = time.time()
            print(f'✅ [放置] 环{self.target_ring} 0x31坐标已发送，等待0x43')

        if self._consume_step_done('放置'):
            return

        self._check_timeout('放置')

    def step_grab(self, result, slot_mm):
        """抓取阶段: 按任务码环位顺序发送0x33坐标，收到0x43后切换。"""
        if self._consume_step_done('抓取'):
            return
        if self._search_missing_target(slot_mm):
            return

        target = slot_mm.get(self.target_ring)
        target_sent = False
        if target is None:
            self.last_mm = None
            self._reason = (f'waiting ring{self.target_ring} visible... '
                            + getattr(self, '_slot_tracking_status', ''))
        else:
            tx, ty = target
            # 使用实测环心坐标；车槽索引按抓回物料顺序映射。
            self.last_mm = (tx, ty)
            target_color = getattr(self, 'ring_colors', {}).get(
                self.target_ring, self.target_ring)
            slot_colors = getattr(self, 'grab_colors', self.place_colors)
            target_index = (slot_colors.index(target_color) + 1
                            if target_color in slot_colors
                            else self.target_ring)
            self._reason = (f'ring{self.target_ring} grab '
                            f'({tx:.1f},{ty:.1f})mm')
            target_sent = self._send_rawdata_grab(
                self.target_ring, tx, ty, target_index=target_index)

        if not self._waiting_done and target_sent:
            # self._send_select_ring(self.target_ring)  # 0x42停用
            self._waiting_done = True
            self._send_t0 = time.time()
            print(f'✅ [抓取] 物理环{self.target_ring} 0x33坐标已发送，等待0x43')

        self._check_timeout('抓取')

    def _check_timeout(self, tag):
        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ [{tag}] 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_step_done(self, tag):
        """收到0x43才推进下标；放置和抓回分别遵循各自配置的环位顺序。"""
        if getattr(self, 'view_search', None) is not None:
            self.view_search.record_completion(self.target_ring)
        self.stm32.is_crane_done = False
        self._waiting_done = False
        self._send_t0 = None
        place_order = getattr(self, 'place_order', PLACE_ORDER)
        grab_order = getattr(self, 'grab_order', GRAB_ORDER)
        if tag == '放置':
            if not hasattr(self, '_placed_rings'):
                self._placed_rings = set()
            self._placed_rings.add(self.target_ring)
            self.place_count += 1
            self.place_idx += 1          # i++
            if self.place_idx >= len(place_order):
                self.phase = PHASE_GRAB
                self.grab_idx = 0
                self.target_ring = grab_order[0]
                self._reset_ring_state()
                self._reason = f'all placed, grab ring{self.target_ring}'
                print('🎉 1/2/3 号圆环全部放置完成, 进入抓取阶段 '
                      f'(物理环{self.target_ring})')
                return
            self.target_ring = place_order[self.place_idx]
        else:
            getattr(self, '_placed_rings', set()).discard(self.target_ring)
            self.grab_count += 1
            self.grab_idx += 1
            if self.grab_idx >= len(grab_order):
                self.phase = PHASE_DONE
                self._reason = 'all done'
                print(f'🎉 按任务码顺序抓回完成: {grab_order}')
                return
            self.target_ring = grab_order[self.grab_idx]

        self._reset_ring_state()
        self._reason = f'{tag} done, switch to ring{self.target_ring}'
        condition = ('持续发送0x31坐标，等待0x43'
                     if self.phase == PHASE_PLACE
                     else f'持续发送物理环{self.target_ring}的0x33坐标，等待0x43')
        print(f'➡️  [{tag}] i={self.target_ring} ({condition})')

    def _reset_ring_state(self):
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self._waiting_done = False
        self._send_t0 = None
        self.last_mm = None
        self._materials = []
        self._dz_count = 0

    def restart(self):
        if getattr(self, 'view_search', None) is not None:
            if self.view_search.pending is not None or self.view_search._request_id is not None:
                self.view_search.reset()
                self._reason = self.view_search.reason
                print('环间粗移待人工停车/取消确认，保留当前任务进度')
                return
            self.view_search.reset()
        self._placed_rings = set()
        self.phase = PHASE_PLACE
        self.place_count = self.grab_count = 0
        self.place_idx = 0
        self.grab_idx = 0
        self.target_ring = getattr(self, 'place_order', PLACE_ORDER)[0]
        self.stm32.is_crane_done = False
        self.slot_tracker.reset()
        self._reset_ring_state()
        self._reason = 'restart: place ring1'
        print('🔄 重新开始: 放置阶段 环1 (持续发送0x31坐标，等待0x43)')

    def step_frame(self, frame):
        """本文件负责整段粗加工放置与抓回，以及超时/完成判定。"""
        if self.phase in (PHASE_PLACE, PHASE_GRAB):
            result = self.detector.process_frame(frame)
            slot_mm = self._detect_slots(result, frame)
            if self.phase == PHASE_PLACE:
                self.step_place(result, slot_mm)
            else:
                self.step_grab(result, slot_mm)
        done = (self.place_count == len(self.place_order)
                and self.grab_count == len(self.grab_order))
        if self.phase == PHASE_DONE and not done:
            raise RuntimeError('粗加工动作超时，未完成全部放置和抓回')
        return done

    # ---------------- 串口自动重连 ----------------

    def _auto_reconnect_serial(self):
        if self.stm32.is_connected:
            return
        now = time.time()
        if now - self._last_serial_scan < SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan = now
        candidates = (usb_serial_devices()
                      or ['/dev/ttyUSB0', '/dev/ttyUSB1',
                          '/dev/ttyACM0', '/dev/ttyACM1'])
        for port in candidates:
            if self.stm32.is_connected:
                break
            try:
                self.stm32.disconnect()
                self.stm32.port = port
                if self.stm32.connect():
                    print(f'✅ 串口已自动重连: {port}')
                    break
            except Exception:
                continue

    # ---------------- 绘制 ----------------

    def _draw_deadzone(self, display, result, slot_mm):
        """死区框 + 目标环实际位置到死区中心的偏移线"""
        d = self._dz_center_px(result)
        if d is None:
            return
        px, py = d[0], d[1]
        half_w = int(round(self.dz_size[0] / 2.0))
        half_h = int(round(self.dz_size[1] / 2.0))
        dz_color = ((0, 255, 0) if self._dz_count >= self.dz_frames_required
                    else (0, 140, 255))
        cv2.rectangle(display,
                      (int(px - half_w), int(py - half_h)),
                      (int(px + half_w), int(py + half_h)), dz_color, 1)
        cv2.drawMarker(display, (int(px), int(py)), dz_color,
                       cv2.MARKER_CROSS, 12, 2)

        rid = self.target_ring
        if rid not in slot_mm:
            return
        p = self._slot_px.get(rid)
        if p is None:
            return
        xmm, ymm = slot_mm[rid]
        cv2.line(display, p, (int(px), int(py)), SLOT_COLORS[rid], 1)
        off = (xmm - self.dz_center[0], ymm - self.dz_center[1])
        mid = (int((p[0] + px) / 2), int((p[1] + py) / 2) - 4)
        cv2.putText(display, f'{rid}:({off[0]:+.0f},{off[1]:+.0f})mm',
                    mid, cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    SLOT_COLORS[rid], 1)

    def draw(self, frame, result, slot_mm):
        display = frame.copy()
        if result:
            self.detector.draw_overlay(display, result,
                                       labels=self._slot_labels or None)
            if self.phase == PHASE_PLACE:
                self._draw_deadzone(display, result, slot_mm)

        tag = {'place': 'PLACE 0x31', 'grab': 'GRAB 0x33',
               'done': 'DONE'}[self.phase]
        color = {'place': (0, 255, 255), 'grab': (255, 0, 255),
                 'done': (0, 255, 0)}[self.phase]
        cv2.putText(display,
                    f'[{tag}] ring={self.target_ring} '
                    f'placed={self.place_count} grabbed={self.grab_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        for i, rid in enumerate((1, 2, 3)):
            if rid in slot_mm:
                x, y = slot_mm[rid]
                cv2.putText(display, f'ring{rid}=({x:.1f},{y:.1f})mm',
                            (10, 46 + i * 20), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, SLOT_COLORS[rid], 1)

        if self._reason:
            cv2.putText(display, self._reason, (10, 46 + 3 * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if self.phase == PHASE_PLACE:
            wait_txt = (f'dz {self._dz_count}/{self.dz_frames_required} '
                        f'center=({self.dz_center[0]:.0f},'
                        f'{self.dz_center[1]:.0f})mm '
                        f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px')
            if self._waiting_done:
                wait_txt += '  waiting 0x43'
        else:
            wait_txt = ('waiting 0x43' if self._waiting_done
                        else 'waiting target coordinates')
        cv2.putText(display, wait_txt, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 300, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        cv2.putText(display, getattr(self, '_slot_tracking_status', ''),
                    (10, self.height - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 200, 255), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 放置顺序: {self.place_order} (0x31) | '
              f'抓取物理环位: {self.grab_order} (0x33)，环号模式={self.args.ring_id_mode} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        print('放置阶段每帧发 1 条 CIRCLE_CENTRE(0x31), '
              '抓取阶段发目标物理环 RAWDATA(0x33), 不发 CIRCLE_CENTRE')
        print(f'放置阶段环心连续 {self.dz_frames_required} 帧进入死区 '
              f'center=({self.dz_center[0]:.0f},{self.dz_center[1]:.0f})mm '
              f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px 后才等待0x43；'
              f'0x44/0x42发送已注释')
        headless = getattr(self.args, 'headless', not os.environ.get('DISPLAY'))
        if headless:
            print('✅ 无窗口模式：终端直接按 c/空格 模拟完成，r 重置，s 截图，q/Ctrl+C 退出')
        else:
            print('等 crane_done 推进 i, 按 q 退出, 按 r 重新开始')
        print('-' * 60)

        self._reason = f'place ring{self.target_ring} align'

        last_status = float('-inf')
        fps_t0 = time.monotonic()
        fps_frames = 0
        fps_val = 0.0
        try:
            with TerminalKeyboard(headless) as keyboard:
                fail = 0
                while True:
                    self.frame_stamp_ns = time.time_ns()
                    ret, frame = self.cap.read()
                    if not ret:
                        fail += 1
                        if fail >= 5:
                            print('❌ 连续读取帧失败, 退出')
                            break
                        continue
                    fail = 0
                    fps_frames += 1
                    now_fps = time.monotonic()
                    if now_fps - fps_t0 >= 1.0:
                        fps_val = fps_frames / (now_fps - fps_t0)
                        fps_frames = 0
                        fps_t0 = now_fps

                    self._auto_reconnect_serial()

                    result = {}
                    slot_mm = {}
                    if self.phase in (PHASE_PLACE, PHASE_GRAB):
                        result = self.detector.process_frame(frame)
                        slot_mm = self._detect_slots(result, frame)
                        if self.phase == PHASE_PLACE:
                            self.step_place(result, slot_mm)
                        else:
                            self.step_grab(result, slot_mm)

                    display = None
                    key = 0xFF
                    if headless:
                        key = keyboard.read()
                        now = time.monotonic()
                        if now - last_status >= 2.0:
                            print(f'[状态] fps={fps_val:.1f} phase={self.phase} ring={self.target_ring} '
                                  f'placed={self.place_count} grabbed={self.grab_count} '
                                  f'waiting_0x43={self._waiting_done} '
                                  f'coords={slot_mm} {self._reason}', flush=True)
                            last_status = now
                    else:
                        display = self.draw(frame, result, slot_mm)
                        cv2.imshow('Ring Place+Grab (0x31 place / 0x33 grab)', display)
                        key = cv2.waitKey(1) & 0xFF
                    if self.web is not None:
                        if display is None:
                            display = self.draw(frame, result, slot_mm)
                        self.web.update(display)
                        web_key = self.web.get_key()
                        if web_key is not None and len(web_key) == 1:
                            key = ord(web_key)
                    if key == ord('q'):
                        break
                    elif key == ord('s'):
                        path = os.path.join(
                            SCRIPT_DIR,
                            f'ring_place_grab_{time.strftime("%H%M%S")}.png')
                        if display is None:
                            display = self.draw(frame, result, slot_mm)
                        if cv2.imwrite(path, display):
                            print(f'✅ 截图已保存: {path}')
                        else:
                            print(f'❌ 截图保存失败: {path}')
                    elif key == ord('r'):
                        self.restart()
                    elif key in (ord('c'), ord(' ')):
                        if self.phase in (PHASE_PLACE, PHASE_GRAB):
                            tag = '放置' if self.phase == PHASE_PLACE else '抓取'
                            print(f'🔧 模拟收到 crane_done ({tag} 环'
                                  f'{self.target_ring})')
                            self.stm32.is_crane_done = True
                            self._on_step_done(tag)

        finally:
            self.cap.release()
            self.stm32.disconnect()
            if not headless:
                cv2.destroyAllWindows()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])
    ros_pub = None
    enable_ros = (not args.no_ros) and (args.ros or ros_available())
    if enable_ros:
        try:
            ros_pub = RosSerialLogPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}')
            ros_pub = None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')
    flow = None
    viewer = None
    try:
        if args.headless and args.web_port != 0:
            viewer = WebViewer('Ring Place+Grab',
                               host=args.web_host, port=args.web_port)
            print(f'🌐 浏览器画面: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/空格)')
        flow = RingPlaceGrabTest(args, ros_pub=ros_pub)
        flow.web = viewer
        flow.run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if flow is not None:
            flow.close()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
