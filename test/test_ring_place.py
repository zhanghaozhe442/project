#!/usr/bin/env python3
"""圆环放置串口流程测试 - 摄像头实时检测 1/2/3 号圆环, 依次发坐标等 crane_done

流程 (一次只对一号环, 0x31帧格式见 ring_serial_protocol.py):
  1) 摄像头实时检测圆环, 跟踪出物理环号 1/2/3
  2) 每帧把 (目标环心 - 死区中心) 的偏移发 CIRCLE_CENTRE(0x31) 数据流
     (下位机把该偏移趋零 -> 环心停在死区中心;
      目标环不可见时不发坐标，本件已开始后禁止盲目粗移)
  3) 首次成功发送0x31即标记本件开始，持续发坐标并等待0x43。
     目标环心连续 --dz-frames 帧落在死区矩形内只用于视觉到位显示
     (死区中心 --dz-center X Y mm 反投影到像素; 尺寸 --dz-size 长 宽 px,
      默认 12x6, 也可直接改代码顶部 DZ_SIZE_PX)
     放置由下位机根据0x31驱动，不发送0x44
  4) 收到 crane_done(0x43) → 切下一环, 重复 2)~4)
  5) 3 号环也 crane_done → DONE

本脚本发送 CIRCLE_CENTRE，目标尚未开始且不可见时可申请RING_SHIFT;
0x31的 stable 字段改为 float32 LE 偏航角(度), 总长14字节, 环号使用uint16 LE; 0x61发送已注释。
实际对准/移动/抓放由下位机自行完成。

用法:
    python test/test_ring_place.py
    python test/test_ring_place.py /dev/ttyUSB0
    python test/test_ring_place.py --camera 0 --res 640 --port /dev/ttyUSB0
    python test/test_ring_place.py --timeout 60
    python test/test_ring_place.py --dz-size 16 8 --dz-frames 10
    python test/test_ring_place.py --dz-center -20 -30 --dz-size 16 8
    python test/test_ring_place.py --ros   # 串口收发记录发到ROS话题
    python test/test_ring_place.py --ring-digit-backend ocr   # 环号改回通用OCR
    python test/test_ring_place.py --ring-digit-model-dir /path/to/model  # 指定CNN模型
    python test/test_ring_place.py --web   # 无桌面/SSH: 浏览器看画面并点按钮

调试 (另开终端):
    ros2 topic echo /ring_place/serial_log
    每帧只发 1 条 CIRCLE_CENTRE (单环中心), TX 消息带 ring/x/y/dz 计数可核对

按键:
    q        退出
    s        截图
    c/空格   串口未连接时: 模拟收到 crane_done (切下一环)
    r        从 1 号环重新开始
"""

import argparse
import math
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR in sys.path:
    sys.path.remove(PROJECT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.ring_identity_cache import RingIdentityVision
from agv_vision.ring_shift_controller import RingShiftController, gate_visual, add_arguments as add_shift_arguments
from agv_vision.coord_converter import CoordConverter
from agv_vision.detection_filter import EmaFilterAngle
from ring_serial_protocol import RingSTM32Protocol as STM32Protocol

from material_serial import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)
from web_view import WebViewer, display_available

INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

RING_SEQUENCE = (1, 2, 3)
SERIAL_RESCAN_INTERVAL = 2.0
CRANE_ACTION_PLACE = 0
CRANE_PLACE_REPEAT = 0  # v1由0x31驱动放置，不再发送旧0x44。
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

# 死区矩形尺寸 (像素): (长x, 宽y) —— 目标环心像素须落在此矩形内
# 可直接改这里, 或运行时用 --dz-size LEN WID 覆盖
DZ_SIZE_PX = (6.0, 4.0)

PHASE_ALIGN = 'align'
PHASE_DONE = 'done'


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='摄像头检测圆环, 依次发 1/2/3 坐标并等 crane_done')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='分辨率 (默认640)')
    p.add_argument('--ring-order', nargs=3, type=int, choices=(1, 2, 3),
                   help='按车上颜色顺序与二维码映射得到的暂存环位顺序')
    p.add_argument('--colors', nargs=3, type=int, choices=range(1, 7),
                   help='第一轮二维码物料颜色')
    p.add_argument('--positions', nargs=3, type=int, choices=(1, 2, 3),
                   help='与 --colors 对应的暂存环位')
    p.add_argument('--slot-colors', nargs=3, type=int, choices=range(1, 7),
                   help='粗加工抓回后车上槽位1/2/3的实际颜色')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次成功发送0x31后等待 crane_done 的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--dz-center', type=float, nargs=2, default=[12.0-2, -50.0],
                   metavar=('X', 'Y'),
                   help='死区中心 mm (默认 %(default)s)')
    p.add_argument('--dz-size', type=float, nargs=2, default=list(DZ_SIZE_PX),
                   metavar=('LEN', 'WID'),
                   help='死区矩形尺寸px (默认 %(default)s): '
                        '目标环心像素须落在 长LENx宽WID 矩形内')
    p.add_argument('--dz-frames', type=int, default=1,
                   help='视觉到位显示所需的连续死区帧数，不影响本件开始或0x43接收 '
                        '(默认 %(default)s)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough 圆检测降采样比例 (0.25~1.0, 默认 0.5 提速)')
    p.add_argument('--ring-digit-backend', choices=('cnn', 'ocr'), default='cnn',
                   help='环号识别后端: cnn=轻量模型(默认v5), ocr=通用OCR')
    p.add_argument('--ring-digit-model-dir', default='',
                   help='环号模型目录；空为所选后端默认模型')
    p.add_argument('--ring-confirm-readings', type=int, default=3,
                   help='首次确认环号所需独立识别次数')
    p.add_argument('--ring-change-readings', type=int, default=5,
                   help='已确认环号改号所需证据数')
    p.add_argument('--ring-cache-sec', type=float, default=3.0,
                   help='无同号有效证据后的身份缓存秒数')
    p.add_argument('--ring-digit-interval-sec', type=float, default=0.1,
                   help='后台环内ROI识别采样间隔秒数')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place/serial_log',
                   help='ROS2话题名 (默认 /ring_place/serial_log)')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--no-window', action='store_true',
                   help='禁用本地窗口, 只保留浏览器画面')
    add_shift_arguments(p)
    args = p.parse_args(argv)
    try:
        RingShiftController.from_args(args, zone=4)
    except ValueError as error:
        p.error(str(error))
    args.port = args.port or args.port_opt
    scale = args.res / 640.0
    if args.min_radius is None:
        args.min_radius = max(6, int(20 * scale))
    if args.max_radius is None:
        args.max_radius = int(180 * scale)
    if args.min_dist is None:
        args.min_dist = max(8, int(30 * scale))
    return args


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


class RosSerialTxPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (CIRCLE_CENTRE 环心 / RING_SHIFT 粗移)
      RX ...  STM32→上位机 (crane_done / 其他原始帧)
    """

    def __init__(self, topic='/ring_place/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'ring_place_serial_log_{os.getpid()}')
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
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceTest:
    """摄像头检测圆环 → 依次发 1/2/3 坐标 → 等 crane_done"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.web = None
        self.show_window = True
        self.yaw_filter = EmaFilterAngle(alpha=0.8)
        self.ring_seq = list(getattr(args, 'ring_order', None) or RING_SEQUENCE)
        colors, positions = getattr(args, 'colors', None), getattr(args, 'positions', None)
        slots = getattr(args, 'slot_colors', None)
        if any(v is not None for v in (colors, positions, slots)):
            if (any(v is None for v in (colors, positions, slots))
                    or len(set(colors)) != 3 or sorted(colors) != sorted(slots)
                    or sorted(positions) != [1, 2, 3]):
                raise ValueError('必须提供一致的二维码颜色、环位和车上槽位颜色')
            mapping = dict(zip(colors, positions))
            # 下位机按车上槽位1/2/3顺序取料，按各槽位实际颜色确定目标环位。
            self.ring_seq = [mapping[color] for color in slots]
            self.placement_colors = list(slots)
        else:
            self.placement_colors = []
        if sorted(self.ring_seq) != [1, 2, 3]:
            raise ValueError('暂存环位顺序必须为 1/2/3 的排列')
        self.ring_idx = 0
        self.view_search = RingShiftController.from_args(args, zone=4)
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.place_count = 0
        self.cc_count = 0
        self.last_mm = None
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0
        # 各槽位像素位置/代号 (绘制用: 实际代号标签 + 到死区中心偏移线)
        self._slot_px = {}
        self._slot_labels = []

        # 死区计数仅用于视觉到位显示；本件开始由首次成功发送0x31确定。
        # 死区中心可调 (--dz-center), 尺寸为像素矩形 (--dz-size / DZ_SIZE_PX)
        self.dz_center = (float(args.dz_center[0]), float(args.dz_center[1]))
        self.dz_size = (float(args.dz_size[0]), float(args.dz_size[1]))
        self.dz_frames_required = max(1, args.dz_frames)
        self._dz_count = 0
        self._place_sent = False  # 本件已成功发送0x31，与死区计数独立。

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
            self.width, self.height = set_camera_resolution(
                self.cap, args.res, int(args.res * 0.75)
            )

        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], ring_diameter_mm=50.0,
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
            'color_detect': False,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.identity = RingIdentityVision(
            model_dir=getattr(args, 'ring_digit_model_dir', ''),
            backend=getattr(args, 'ring_digit_backend', 'cnn'),
            confirm_readings=getattr(args, 'ring_confirm_readings', 3),
            change_readings=getattr(args, 'ring_change_readings', 5),
            memory_seconds=getattr(args, 'ring_cache_sec', 3.),
            interval=getattr(args, 'ring_digit_interval_sec', .1),
            match_dist=90.0 * self.width / 640.0,
        )
        # 兼容旧属性；环号来自印刷数字，不再按左右位置推断。
        self.slot_tracker = self.identity.tracker
        self.digit_reader = self.identity.reader
        print(f'✅ 环号识别: backend={args.ring_digit_backend} '
              f'model={getattr(self.digit_reader, "model_dir", "-")}')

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

    def _send_crane_place(self, ring_id):
        """发送 CRANE_EXECUTE(0x44, action=0) 触发当前环放置"""
        if self.stm32.is_connected:
            for _ in range(CRANE_PLACE_REPEAT):
                self.stm32.crane_execute(CRANE_ACTION_PLACE)
            self._ros_log(f'TX CRANE_EXECUTE(0x44) action=0 ring={ring_id} '
                          f'x{CRANE_PLACE_REPEAT}')

    # 0x61单独旋转指令停用, 偏航角随0x31发送。
    # def _send_rotate(self, result):
    #     angle = -(result.get('yaw_angle') or 0.0)
    #     if self.stm32.is_connected:
    #         return self.stm32.car_rotate(angle, speed=0)
    #     return False

    def _send_circle_centre(self, ox, oy, ring_id, yaw_angle, detail=''):
        # 每帧最多调用一次 -> 每帧只发 1 条 CIRCLE_CENTRE (单环中心)
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        if self.stm32.is_connected:
            sent = self.stm32.circle_centre_send(ox_i, oy_i, getattr(self,'ring_idx',0)+1,
                                          yaw_angle=yaw_angle)
            if not sent:
                return False
            self.cc_count += 1
            self._ros_log(f'TX CIRCLE_CENTRE slot={getattr(self,"ring_idx",0)+1} ground_ring={ring_id} '
                          f'({ox_i},{oy_i})mm yaw_angle={yaw_angle}deg {detail}')
            return True
        return False

    # ---------------- 视觉 ----------------

    def _detect_slots(self, result, frame=None):
        tracked = self.identity.process(frame, result)
        slot_mm = {}
        # 槽位像素位置 + 印刷数字识别出的实际环号。
        self._slot_px = {}
        self._slot_labels = list(self.identity.labels)
        self._slot_tracking_status = self.identity.status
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

    def _target(self, slot_mm):
        # 目标环不可见时不借用2号环坐标，避免把别的环当成当前目标。
        if self.target_ring in slot_mm:
            return self.target_ring, slot_mm[self.target_ring]
        return None, None

    def _target_xy(self, slot_mm):
        return self._target(slot_mm)[1]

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

    # ---------------- 阶段 ----------------

    def _consume_place_done(self):
        if not self.stm32.is_crane_done:
            return False
        if not self._place_sent:
            self.stm32.is_crane_done = False
            self._ros_log('忽略当前件尚未发送0x31时的旧0x43')
            return False
        search = getattr(self, 'view_search', None)
        if search is not None and search.pending is not None:
            # 先结算已到达的0x24拒绝，避免旧pending阻止记录真实完成工位。
            gate_visual(self, self.target_ring, {}, self.stm32, True)
        self._ros_log(f'RX crane_done -> ring{self.target_ring} done')
        self._on_place_done()
        return True

    def step_align(self, result, slot_mm):
        if self._consume_place_done():
            return
        if gate_visual(self,self.target_ring,slot_mm,self.stm32,self._place_sent):
            return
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
        if target is not None:
            tx, ty = target
            self.last_mm = (tx, ty)
            # 发 (环心 - 死区中心): 下位机把 CIRCLE_CENTRE 坐标趋零,
            # 环心才会停在死区中心; 发原始准心偏移则永远停在准心,
            # --dz-center 只会改变画面框而不影响停车点
            sx = tx - self.dz_center[0]
            sy = ty - self.dz_center[1]
            sent = self._send_circle_centre(
                sx, sy, self.target_ring, yaw_angle,
                detail=f'visible={valid} dz={self._dz_count}'
                       f'/{self.dz_frames_required} '
                       f'raw=({tx:.0f},{ty:.0f})')
            if sent and not self._place_sent:
                self._place_sent = True
                self._send_t0 = time.time()
                self._ros_log(f'环{self.target_ring} 首次0x31发送成功，等待0x43；禁止本件盲目粗移')
            self._reason = (f'ring{self.target_ring} send '
                            f'({sx:.1f},{sy:.1f})mm '
                            f'raw({tx:.0f},{ty:.0f})')
        else:
            self._reason = f'waiting ring{self.target_ring} visible...'

        # 死区计数仅用于显示，与本件是否已开始、是否接收0x43无关。
        if self.target_ring in valid and self._in_deadzone_px(result):
            self._dz_count += 1
        else:
            self._dz_count = 0

        if self._consume_place_done():
            return

        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_place_done(self):
        if getattr(self,'view_search',None) is not None:
            self.view_search.record_completion(self.target_ring)
        self.stm32.is_crane_done = False
        self._place_sent = False
        self._send_t0 = None
        self.place_count += 1
        print(f'✅ 环{self.target_ring} 放置完成 (#{self.place_count})')

        self.ring_idx += 1
        if self.ring_idx >= len(self.ring_seq):
            self.phase = PHASE_DONE
            self._reason = 'all rings done'
            print('🎉 1/2/3 号圆环全部放置完成')
            return

        self.target_ring = self.ring_seq[self.ring_idx]
        self._ros_log(f'target -> ring{self.target_ring}')
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self._dz_count = 0
        self._reason = f'switch to ring{self.target_ring}'
        print(f'➡️  切换到环{self.target_ring} (持续发送0x31，收到0x43后切环)')

    def restart(self):
        if getattr(self,'view_search',None) is not None:
            if self.view_search.pending is not None or self.view_search._request_id is not None:
                self.view_search.reset()
                self._reason = self.view_search.reason
                print('环间粗移待人工停车/取消确认，保留当前任务进度')
                return
            self.view_search.reset()
        self.place_count = 0
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self.identity.reset()
        self._dz_count = 0
        self._place_sent = False
        self._send_t0 = None
        self._reason = 'restart: ring1'
        print('🔄 重新开始: 环1 (首次成功发送0x31后等待0x43)')

    def step_frame(self, frame):
        """按本文件的环位顺序完成整段暂存放置。"""
        if self.phase == PHASE_ALIGN and self._consume_place_done():
            return self.place_count == len(self.ring_seq)
        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
            gate_visual(self,self.target_ring,{},self.stm32,True)
            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
                if (self.args.timeout > 0 and self._send_t0 is not None
                        and time.time() - self._send_t0 > self.args.timeout):
                    raise RuntimeError('暂存区等待当前件0x43超时，粗移状态阻塞')
                return False
        if self.phase == PHASE_ALIGN:
            result = self.detector.process_frame(frame)
            self.step_align(result, self._detect_slots(result, frame))
        done = self.place_count == len(self.ring_seq)
        if self.phase == PHASE_DONE and not done:
            raise RuntimeError('暂存区动作超时，未完成全部放置')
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

    def _draw_deadzone(self, display, result, slot_mm):
        """死区框 + 目标环实际位置到死区中心的偏移线"""

        d = self._dz_center_px(result)
        if d is None:
            return
        px, py = d[0], d[1]
        half_w = int(round(self.dz_size[0] / 2.0))
        half_h = int(round(self.dz_size[1] / 2.0))
        dz_color = (0, 255, 0) if self._dz_count >= self.dz_frames_required else (0, 140, 255)
        cv2.rectangle(display,
                        (int(px - half_w), int(py - half_h)),
                        (int(px + half_w), int(py + half_h)), dz_color, 1)
        cv2.drawMarker(display, (int(px), int(py)), dz_color,
                        cv2.MARKER_CROSS, 12, 2)

        # 只画目标环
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
        self.detector.draw_overlay(display, result,
                                   labels=self._slot_labels or None)
        self._draw_deadzone(display, result, slot_mm)

        cv2.putText(display,
                    f'[PLACE] ring={self.target_ring}/3 '
                    f'phase={self.phase} done={self.place_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    SLOT_COLORS.get(self.target_ring, (255, 255, 255)), 2)

        for i, rid in enumerate((1, 2, 3)):
            if rid in slot_mm:
                x, y = slot_mm[rid]
                cv2.putText(display, f'ring{rid}=({x:.1f},{y:.1f})mm',
                            (10, 46 + i * 20), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, SLOT_COLORS[rid], 1)

        if self._reason:
            cv2.putText(display, self._reason, (10, 46 + 3 * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        dz_txt = (f'dz {self._dz_count}/{self.dz_frames_required} '
                  f'center=({self.dz_center[0]:.0f},{self.dz_center[1]:.0f})mm '
                  f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px')
        if self._place_sent:
            dz_txt += '  ACTIVE / WAIT 0x43'
        cv2.putText(display, dz_txt, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0) if self._place_sent else (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count}',
                    (self.width - 260, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        return display

    def close(self):
        self.identity.close()

    def _render(self, display):
        if self.web is not None:
            self.web.update(display)
        if self.show_window:
            cv2.imshow('Ring Place Test (CIRCLE_CENTRE + crane_done)',
                       display)

    def _read_key(self):
        key = None
        if self.show_window:
            key = cv2.waitKey(1) & 0xFF
        if self.web is not None:
            web_key = self.web.get_key()
            if web_key is not None:
                key = ord(web_key) if len(web_key) == 1 else 0xFF
        return 0xFF if key is None else key

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 圆环序列: {self.ring_seq} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        print('每帧发 1 条 CIRCLE_CENTRE(0x31) (单环中心), '
              '首次发送成功后等待0x43，放置由下位机驱动')
        print(f'目标环心连续 {self.dz_frames_required} 帧落在死区矩形 '
              f'center=({self.dz_center[0]:.0f},{self.dz_center[1]:.0f})mm '
              f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px 内 '
              f'-> 仅用于视觉到位显示')
        print('等 crane_done 切下一环, 按 q 退出, 按 r 重新开始')
        print('-' * 60)

        self._reason = f'ring{self.target_ring} align'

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

            self._auto_reconnect_serial()

            result = self.detector.process_frame(frame)
            slot_mm = {}
            if self.phase == PHASE_ALIGN:
                slot_mm = self._detect_slots(result, frame)
                self.step_align(result, slot_mm)

            display = self.draw(frame, result, slot_mm)
            self._render(display)

            key = self._read_key()
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(
                    SCRIPT_DIR,
                    f'ring_place_snapshot_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif key == ord('r'):
                self.restart()
            elif key in (ord('c'), ord(' ')):
                if self.phase == PHASE_ALIGN:
                    print('🔧 模拟收到 crane_done')
                    self.stm32.is_crane_done = True
                    self._on_place_done()

        self.cap.release()
        if self.show_window:
            cv2.destroyAllWindows()
        self.stm32.disconnect()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])
    ros_pub = None
    enable_ros = (not args.no_ros) and (args.ros or ros_available())
    if enable_ros:
        try:
            ros_pub = RosSerialTxPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}')
            ros_pub = None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')
    flow = None
    viewer = None
    has_gui = display_available()
    want_web = (args.web or args.no_window or not has_gui) and args.web_port != 0
    try:
        if want_web:
            viewer = WebViewer('Ring Place Test', port=args.web_port)
            print(f'🌐 无桌面/浏览器模式: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/空格)')
        flow = RingPlaceTest(args, ros_pub=ros_pub)
        flow.web = viewer
        flow.show_window = (not args.no_window) and has_gui and not args.web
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
