#!/usr/bin/env python3
"""放置→抓取 全流程串口测试 (逻辑按流程图, 帧格式见 serial_protocol.py)

流程 (与流程图一一对应):
  放置阶段 (i = 1→2→3):
    1) i=1, 发送 i 号环坐标: 每帧 CIRCLE_CENTRE(0x31) 流 (环心-死区中心 偏移mm)
    2) 放置阶段, 上位机检测死区: i 号环心连续 --dz-frames 帧落在死区矩形内
    3) 到位 -> 发送 0x44 (CRANE_EXECUTE action=0) 触发放置
    4) 收到 0x43 crane_done, 放置完毕 -> i++ 回到 1); i>3 进入抓取阶段

  抓取阶段 (i = 3→2→1):
    1) 与 merge_turntable.py 一样, 取画面最靠下的物料检测框,
       每帧发送 RAWDATA(0x33) 相机坐标 x,y,z mm, 只提供定位数据
    2) 上位机判断物料中心连续 --dz-frames 帧进入死区, 即认为对准完成
    3) 发送 SELECT_RING(0x42) i 触发抓取, 停止坐标流
    4) 收到一次 0x43 塔吊动作完成 -> i--; i=0 -> DONE
       每个 i 都重新发送当前物料坐标, 不复用上一次目标的坐标

放置仍使用 CIRCLE_CENTRE(0x31) + CRANE_EXECUTE(0x44, action=0)。
视觉到位由上位机判断, 车辆微调和塔吊动作由下位机执行。
0x42 仅下发, 不接收对准反馈; 每次抓取/放置只接收一次动作完成反馈。

用法:
    python test/test_ring_place_grab.py
    python test/test_ring_place_grab.py --port /dev/ttyUSB0
    python test/test_ring_place_grab.py 0 --res 640 --port /dev/ttyUSB0
    python test/test_ring_place_grab.py --timeout 60
    python test/test_ring_place_grab.py --dz-size 16 8 --dz-frames 10
    python test/test_ring_place_grab.py --dz-center -20 -30 --dz-size 16 8
    python test/test_ring_place_grab.py --ros   # 串口收发记录发到ROS话题
    python test/test_ring_place_grab.py --select-repeat 1 --smooth-alpha 0.4
    python test/test_ring_place_grab.py 0 --headless --preview-only --stream-port 8080 --no-ros
    # 浏览器打开 http://NX_IP:8080/; 预览模式不打开串口或执行动作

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
import sys
import time

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
WS_DIR = os.path.dirname(os.path.dirname(PROJECT_DIR))
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.material_detector import MaterialSlotTracker
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol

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
GRAB_ORDER = (3, 2, 1)      # 抓取顺序 i=3→2→1
CRANE_ACTION_PLACE = 0      # crane_execute: 0=放置, 1=抓取
SELECT_RING_REPEAT = 10    # 与 merge_turntable.py 相同, 下位机应对重复帧去重

SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

# 死区矩形尺寸 (像素): 放置看环心, 抓取看物料中心
# 可直接改这里, 或运行时用 --dz-size LEN WID 覆盖
DZ_SIZE_PX = (6.0, 4.0)

PHASE_PLACE = 'place'
PHASE_GRAB = 'grab'
PHASE_DONE = 'done'
GRAB_ALIGN = 'align'       # 0x33 数据流 + 上位机连续帧死区判断 -> 发 0x42
GRAB_WAIT = 'wait_done'    # 不再发坐标流, 只等一次 0x43 塔吊抓取完成


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='放置1→2→3(0x44), 物料坐标流0x33, SELECT_RING抓取3→2→1')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='分辨率 (默认640)')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='放置/抓取触发后等待塔吊完成的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--dz-center', type=float, nargs=2, default=[12.0, -50.0],
                   metavar=('X', 'Y'),
                   help='放置/抓取死区中心 mm (默认 %(default)s)')
    p.add_argument('--dz-size', type=float, nargs=2, default=list(DZ_SIZE_PX),
                   metavar=('LEN', 'WID'),
                   help='放置/抓取死区矩形尺寸px (默认 %(default)s): '
                        '环心/物料中心须落在 长LENx宽WID 矩形内')
    p.add_argument('--dz-frames', type=int, default=3,
                   help='环心/物料中心连续停留在死区内的帧数才触发放置/抓取 '
                        '(默认3)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--model', default=os.path.join(WS_DIR, 'best.engine'),
                   help='抓取用 TensorRT 模型, 与 merge_turntable.py 相同')
    p.add_argument('--conf', type=float, default=0.35,
                   help='抓取物料检测置信度 (默认0.35)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='抓取物料检测 NMS IoU (默认0.45)')
    p.add_argument('--min-area', type=int, default=None,
                   help='物料检测框等效面积下限 (320=200, 640=800)')
    p.add_argument('--grab-roi', type=int, nargs=4, metavar=('X', 'Y', 'W', 'H'),
                   help='抓取物料检测区域, 默认整幅画面; 可排除车上物料')
    p.add_argument('--smooth-alpha', type=float, default=0.4,
                   help='0x33 XYZ 的 EMA 平滑系数, 0<alpha<=1 (默认0.4)')
    p.add_argument('--select-repeat', type=int, default=SELECT_RING_REPEAT,
                   help='每次 SELECT_RING 连发次数 (默认10, 与参考脚本相同)')
    p.add_argument('--headless', action='store_true',
                   help='禁用 OpenCV 窗口; Linux 无 DISPLAY/WAYLAND_DISPLAY 时自动启用')
    p.add_argument('--preview-only', action='store_true',
                   help='只预览原始摄像头画面, 不检测、不连接串口、不执行动作')
    p.add_argument('--video-file', default=None, help='用视频文件代替相机，便于离线调试')
    p.add_argument('--stream-port', type=int, default=0,
                   help='网页视频预览端口, 如8080; 默认0表示不启用')
    p.add_argument('--stream-host', default='0.0.0.0',
                   help='视频服务监听地址 (默认0.0.0.0)')
    p.add_argument('--stream-fps', type=float, default=10.0,
                   help='视频编码最大发送帧率 (默认10), 不限制视觉处理帧率')
    p.add_argument('--stream-quality', type=int, default=75,
                   help='JPEG 质量1~100 (默认75)')
    p.add_argument('--duration', type=float, default=0.0,
                   help='运行秒数后自动退出, 默认0表示一直运行')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place_grab/serial_log',
                   help='ROS2话题名 (默认 %(default)s)')
    args = p.parse_args(argv)
    args.port = args.port or args.port_opt
    scale = args.res / 640.0
    if args.min_radius is None:
        args.min_radius = max(6, int(20 * scale))
    if args.max_radius is None:
        args.max_radius = int(180 * scale)
    if args.min_dist is None:
        args.min_dist = max(8, int(30 * scale))
    if args.min_area is None:
        args.min_area = 200 if args.res == 320 else 800
    if not 0.0 < args.smooth_alpha <= 1.0:
        p.error('--smooth-alpha 必须满足 0<alpha<=1')
    if args.select_repeat < 1:
        p.error('--select-repeat 必须至少为1')
    if args.grab_roi and (min(args.grab_roi[:2]) < 0 or min(args.grab_roi[2:]) < 1):
        p.error('--grab-roi 的 X/Y 不能为负, W/H 必须大于0')
    if not 0 <= args.stream_port <= 65535 or not 0 < args.stream_fps <= 120:
        p.error('--stream-port 必须为0~65535, --stream-fps 必须为0~120且不能为0')
    if not 1 <= args.stream_quality <= 100 or not math.isfinite(args.duration) or args.duration < 0:
        p.error('--stream-quality 必须为1~100, --duration 必须为非负有限数')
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


class RosSerialLogPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place_grab/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (CIRCLE_CENTRE / 0x44 / RAWDATA / SELECT_RING)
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
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceGrabTest:
    """放置1→2→3(0x44) → 物料坐标流0x33 → SELECT_RING抓取3→2→1"""

    def __init__(self, args, ros_pub=None):
        self.args = args
        self.ros_pub = ros_pub

        # 阶段: place(i=1..3) -> grab(i=3..1) -> done
        self.phase = PHASE_PLACE
        self.place_idx = 0          # i-1 (放置)
        self.grab_idx = 0           # 指向 GRAB_ORDER
        self.target_ring = PLACE_ORDER[0]
        self.place_count = 0
        self.grab_count = 0
        self.last_mm = None
        self.cc_count = 0
        self.raw_count = 0
        self.select_count = 0
        self.material_detector = None  # 进入抓取阶段才加载 TRT, 不改变放置检测
        self._materials = []
        self._grab_state = GRAB_ALIGN
        self._grab_dz_px = None
        self._grab_point_px = None
        self._xyz_smooth = None
        self._smooth_color = None
        self._offline_simulation = False
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0
        # 各槽位像素位置/代号 (绘制用)
        self._slot_px = {}
        self._slot_labels = []

        # 死区判定: 环心/物料中心连续 N 帧落在死区矩形内才发触发指令
        self.dz_center = (float(args.dz_center[0]), float(args.dz_center[1]))
        self.dz_size = (float(args.dz_size[0]), float(args.dz_size[1]))
        self.dz_frames_required = max(1, args.dz_frames)
        self._dz_count = 0
        self._trig_sent = False

        self.cap, self.cam_idx = open_camera(args.video_file or args.camera)
        if self.cap is None:
            raise SystemExit(
                f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
            )
        self.width, self.height = set_camera_resolution(
            self.cap, args.res, int(args.res * 0.75)
        )

        if args.preview_only:
            self.detector = self.converter = self.slot_tracker = self.stm32 = None
            return

        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], ring_diameter_mm=50.0,
        )

        self.detector = RingDetector({
            'center_x': self.width // 2,
            'center_y': self.height // 2,
            'min_radius': args.min_radius,
            'max_radius': args.max_radius,
            'hough_param1': 100.0,
            'hough_param2': 0.85,
            'min_dist': args.min_dist,
            'stability_frames': 8,
            'stability_threshold': 5.0,
            'color_detect': True,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.slot_tracker = MaterialSlotTracker(
            max_id=3, match_dist=90.0 * self.width / 640.0,
            lost_frames=8, ghost_frames=30,
        )

        self.stm32 = connect_serial(args.port)
        self.stm32.on_rx_data = self._on_rx

    # ---------------- 发送 ----------------

    def _ros_log(self, text):
        """串口收发记录 -> ROS话题 (未启用则忽略)"""
        if self.ros_pub is not None:
            self.ros_pub.publish(text)

    def _on_rx(self, name, raw):
        """每收到一帧下位机数据 -> ROS话题记录"""
        self._ros_log(f'RX {name} {bytes(raw).hex(" ")}')

    def _send_circle_centre(self, ox, oy, ring_id, stable, detail=''):
        # 每帧最多调用一次 -> 每帧只发 1 条 CIRCLE_CENTRE (单环中心)
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        if self.stm32.is_connected:
            self.stm32.circle_centre_send(ox_i, oy_i, int(ring_id),
                                          int(stable))
            self.cc_count += 1
            self._ros_log(f'TX CIRCLE_CENTRE ring={ring_id} '
                          f'({ox_i},{oy_i})mm stable={stable} {detail}')
            return True
        return False

    def _send_crane_place(self, ring_id):
        """0x44 CRANE_EXECUTE action=0 -> 触发放置 i 号环"""
        if self.stm32.is_connected:
            self.stm32.crane_execute(CRANE_ACTION_PLACE)
            self._ros_log(f'TX CRANE_EXECUTE(0x44) action=0 '
                          f'(放置环{ring_id})')
            return True
        return False

    def _send_rawdata_grab(self, ring_id, x_mm, y_mm, z_mm):
        """0x33 RAWDATA 持续物料坐标流, 不触发抓取, 不减死区中心"""
        x_i, y_i, z_i = (clamp_int16(x_mm), clamp_int16(y_mm),
                         clamp_int16(z_mm))
        if self.stm32.is_connected:
            ok = self.stm32.rawdata_send(x_i, y_i, z_i)
            if not ok:
                return False
            self.raw_count += 1
            self._ros_log(f'TX RAWDATA(0x33) ring={ring_id} '
                          f'({x_i},{y_i},{z_i})mm 物料坐标流')
            return True
        return False

    def _send_select_ring_grab(self, ring_id):
        """0x42 触发抓取; 任一帧发送成功即进入塔吊完成等待"""
        sent = 0
        # 视觉到位不接收反馈; 发触发前清旧标志, 保留发送过程中返回的新完成反馈。
        self.stm32.is_crane_done = False
        for _ in range(self.args.select_repeat):
            if not self.stm32.is_connected:
                break
            if self.stm32.select_ring(ring_id):
                sent += 1
                self.select_count += 1
        self._ros_log(f'TX SELECT_RING(0x42) ring={ring_id} '
                      f'sent={sent}/{self.args.select_repeat} 触发抓取')
        return sent > 0

    # ---------------- 视觉 ----------------

    def _grab_target(self, frame):
        """与参考脚本相同: TRT 检测 -> 最靠下物料 -> 检测框宽度换算 XYZ"""
        if self.material_detector is None:
            from agv_vision.trt_detector import TrtDetector
            roi = self.args.grab_roi
            if roi and (roi[0] + roi[2] > self.width or roi[1] + roi[3] > self.height):
                raise ValueError('--grab-roi 超出实际相机画面')
            self.material_detector = TrtDetector(
                model_path=self.args.model, conf=self.args.conf, iou=self.args.iou,
                center_x=self.converter.cx, center_y=self.converter.cy,
                roi=roi, min_area=self.args.min_area,
            )
            print(f'✅ 抓取 TensorRT 模型已加载: {self.args.model}')
        self._materials = self.material_detector.detect_all(frame)
        best, best_xyz = None, None
        for material in self._materials:
            xyz = self.material_detector.box_width_to_mm(material.get('box'), self.converter)
            if xyz is None or not all(math.isfinite(v) for v in xyz) or xyz[2] <= 0:
                continue
            if best is None or material['cy'] > best['cy']:
                best, best_xyz = material, xyz
        return best, best_xyz

    def _smooth_grab_xyz(self, color_id, xyz):
        if self._xyz_smooth is None or self._smooth_color != color_id:
            self._xyz_smooth = xyz
        else:
            alpha = self.args.smooth_alpha
            self._xyz_smooth = tuple(old + alpha * (new - old)
                                     for old, new in zip(self._xyz_smooth, xyz))
        self._smooth_color = color_id
        return self._xyz_smooth

    def _grab_deadzone_px(self, z_mm):
        """用当前物料深度把死区中心投影到图像, 含相机畸变"""
        if not math.isfinite(z_mm) or z_mm <= 0:
            return None
        point = np.array([[[self.dz_center[0] / z_mm,
                            self.dz_center[1] / z_mm, 1.0]]], dtype=np.float64)
        pixels, _ = cv2.projectPoints(point, np.zeros(3), np.zeros(3),
                                      self.converter.K, self.converter.dist_coeffs)
        return float(pixels[0, 0, 0]), float(pixels[0, 0, 1])

    def _grab_in_deadzone_px(self, material, xyz):
        """使用当前原始检测中心判断死区, 不用滞后的滤波坐标触发"""
        self._grab_point_px = (float(material['cx']), float(material['cy']))
        self._grab_dz_px = self._grab_deadzone_px(xyz[2])
        if self._grab_dz_px is None:
            return False
        return (abs(self._grab_point_px[0] - self._grab_dz_px[0]) <= self.dz_size[0] / 2.0
                and abs(self._grab_point_px[1] - self._grab_dz_px[1]) <= self.dz_size[1] / 2.0)

    def _detect_slots(self, result):
        if len(result.get('centers_3', [])) == 3:
            centers = result['centers_3']
        elif len(result.get('centers_2', [])) == 2:
            centers = result['centers_2']
        elif result.get('detected'):
            centers = [(result['center_x'], result['center_y'])]
        else:
            centers = []

        dets = [{'cx': float(c[0]), 'cy': float(c[1])} for c in centers]
        tracked = self.slot_tracker.update(dets)
        slot_mm = {}
        # 槽位像素位置 + 实际代号 (x从左到右, 与 centers_3/centers_2 同序)
        self._slot_px = {}
        self._slot_labels = [str(t['slot_id']) for t in tracked]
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

    def _target_xy(self, slot_mm):
        for rid in (self.target_ring, 2):
            if rid in slot_mm:
                return slot_mm[rid]
        return None, None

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
        """放置专用: CIRCLE_CENTRE 流 + 死区计数"""
        stable = 1 if result.get('stable') else 0
        valid = [r for r in (1, 2, 3) if r in slot_mm]

        tx, ty = self._target_xy(slot_mm)
        if tx is not None:
            self.last_mm = (tx, ty)
            # 发 (环心 - 死区中心): 下位机把 CIRCLE_CENTRE 坐标趋零,
            # 环心才会停在死区中心
            sx = tx - self.dz_center[0]
            sy = ty - self.dz_center[1]
            self._send_circle_centre(
                sx, sy, self.target_ring, stable,
                detail=f'visible={valid} dz={self._dz_count}'
                       f'/{self.dz_frames_required} '
                       f'raw=({tx:.0f},{ty:.0f})')
            if self.target_ring in valid:
                self._reason = (f'ring{self.target_ring} send '
                                f'({sx:.1f},{sy:.1f})mm '
                                f'raw({tx:.0f},{ty:.0f})')
            else:
                self._reason = (f'ring{self.target_ring} 缺失, 退回2号环 '
                                f'({sx:.1f},{sy:.1f})mm')
        else:
            self._reason = f'waiting ring{self.target_ring} visible...'

        # 死区计数: 仅目标环本人可见时判定 (退回2号环坐标不计)
        if self.target_ring in valid and self._in_deadzone_px(result):
            self._dz_count += 1
        else:
            self._dz_count = 0

        return tx, ty

    # ---------------- 阶段 ----------------

    def step_place(self, result, slot_mm):
        """放置阶段: 坐标流 -> 死区到位 -> 0x44 -> 等 0x43 -> i++"""
        if not self._trig_sent:
            self.stm32.is_crane_done = False
        tx, ty = self._stream_align(result, slot_mm)

        # 上位机检测死区: 目标环心连续 N 帧停在死区矩形内 -> 0x44 触发放置
        if not self._trig_sent and self._dz_count >= self.dz_frames_required:
            self._send_crane_place(self.target_ring)
            self._trig_sent = True
            self._send_t0 = time.time()
            print(f'✅ [放置] 环{self.target_ring} 环心连续 {self._dz_count} 帧'
                  f'在死区 {self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px '
                  f'({tx:.1f},{ty:.1f})mm -> 发 0x44 触发放置')

        if self._trig_sent and self.stm32.is_crane_done:
            self._ros_log(f'RX crane_done -> 放置环{self.target_ring} 完毕')
            self._on_step_done('放置')
            return

        self._check_timeout('放置')

    def step_grab(self, material, xyz):
        """每个目标: 0x33流 + 视觉死区 -> 0x42触发 -> 一次0x43完成"""
        if self._grab_state == GRAB_WAIT:
            if self.stm32.is_crane_done:
                self._ros_log(f'RX crane_done -> 抓取环{self.target_ring} 完毕')
                self._on_step_done('抓取')
            else:
                self._check_timeout('抓取完成')
            return

        # 未发0x42时不消费任何完成反馈, 上位机只用视觉判断对准。
        if self.stm32.is_crane_done:
            self.stm32.is_crane_done = False
            self._ros_log('RX crane_done ignored: SELECT_RING not sent')

        if material is None or xyz is None or not all(math.isfinite(v) for v in xyz) or xyz[2] <= 0:
            self._xyz_smooth = None
            self._smooth_color = None
            self._dz_count = 0
            self._grab_dz_px = None
            self._grab_point_px = None
            self.last_mm = None
            self._reason = f'grab {self.target_ring}: waiting material...'
            return
        if self._smooth_color is not None and self._smooth_color != material['color_id']:
            self._dz_count = 0
        x, y, z = self._smooth_grab_xyz(material['color_id'], xyz)
        self.last_mm = (x, y, z)
        raw_ok = self._send_rawdata_grab(self.target_ring, x, y, z)
        if self._grab_in_deadzone_px(material, xyz):
            self._dz_count += 1
        else:
            self._dz_count = 0
        self._reason = (f'RAWDATA ({x:.0f},{y:.0f},{z:.0f})mm, '
                        f'visual dz={self._dz_count}/{self.dz_frames_required}')
        simulated = self._offline_simulation and not self.stm32.is_connected
        if self._dz_count >= self.dz_frames_required and (raw_ok or simulated):
            ok = self._send_select_ring_grab(self.target_ring)
            if ok or simulated:
                self._trig_sent = True
                self._grab_state = GRAB_WAIT
                self._send_t0 = time.time()
                self._reason = f'SELECT_RING {self.target_ring} sent, waiting crane done'
                print(f'✅ [抓取] 上位机视觉死区连续{self._dz_count}帧到位 '
                      f'-> SELECT_RING {self.target_ring} (0x42) '
                      f'{"模拟" if simulated else "已发送"}, 等一次0x43')
            else:
                self._reason = 'SELECT_RING send failed, waiting serial...'

    def _check_timeout(self, tag):
        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ [{tag}] 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_step_done(self, tag):
        """收到 0x43: 当前环完毕, 推进 i (放置 i++, 抓取 i--)"""
        self.stm32.is_crane_done = False
        self._send_t0 = None
        if tag == '放置':
            self.place_count += 1
            self.place_idx += 1          # i++
            if self.place_idx >= len(PLACE_ORDER):   # i>3 -> 抓取阶段
                self.phase = PHASE_GRAB
                self.grab_idx = 0
                self.target_ring = GRAB_ORDER[0]     # i=3
                self._reset_ring_state()
                self._reason = f'all placed, grab ring{self.target_ring}'
                print('🎉 1/2/3 号圆环全部放置完成, 进入抓取阶段 '
                      f'(i={self.target_ring})')
                return
            self.target_ring = PLACE_ORDER[self.place_idx]
        else:
            self.grab_count += 1
            self.grab_idx += 1           # i--
            if self.grab_idx >= len(GRAB_ORDER):     # i=0 -> done
                self.phase = PHASE_DONE
                self._reason = 'all done'
                print('🎉 3/2/1 号圆环全部抓取完成, 流程 DONE')
                return
            self.target_ring = GRAB_ORDER[self.grab_idx]

        self._reset_ring_state()
        self._reason = f'{tag} done, switch to ring{self.target_ring}'
        print(f'➡️  [{tag}] i={self.target_ring} '
              f'({"等待物料中心连续进死区" if tag == "抓取" else "等待环心进死区"})')

    def _reset_ring_state(self):
        self.detector.reset_stability()
        self._dz_count = 0
        self._trig_sent = False
        self._send_t0 = None
        self._grab_state = GRAB_ALIGN
        self._grab_dz_px = None
        self._grab_point_px = None
        self._xyz_smooth = None
        self._smooth_color = None
        self._materials = []
        self.last_mm = None

    def restart(self):
        self.phase = PHASE_PLACE
        self.place_idx = 0
        self.grab_idx = 0
        self.target_ring = PLACE_ORDER[0]
        self.stm32.is_crane_done = False
        self.slot_tracker.reset()
        self._offline_simulation = False
        self._reset_ring_state()
        self._reason = 'restart: place ring1'
        print('🔄 重新开始: 放置阶段 环1 (等环心连续'
              f'{self.dz_frames_required}帧进死区后发 0x44)')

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

    def _draw_grab_deadzone(self, display):
        if self._grab_dz_px is None:
            return
        px, py = self._grab_dz_px
        hw, hh = self.dz_size[0] / 2.0, self.dz_size[1] / 2.0
        color = (0, 255, 0) if self._trig_sent else (0, 140, 255)
        cv2.rectangle(display, (int(round(px-hw)), int(round(py-hh))),
                      (int(round(px+hw)), int(round(py+hh))), color, 1)
        cv2.drawMarker(display, (int(round(px)), int(round(py))), color,
                       cv2.MARKER_CROSS, 12, 2)
        if self._grab_point_px is not None:
            point = tuple(int(round(v)) for v in self._grab_point_px)
            cv2.line(display, point, (int(round(px)), int(round(py))), color, 1)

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
        dz_color = (0, 255, 0) if self._trig_sent else (0, 140, 255)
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
        if result is not None:
            self.detector.draw_overlay(display, result,
                                       labels=self._slot_labels or None)
            self._draw_deadzone(display, result, slot_mm)
        else:
            for material in self._materials:
                x1, y1, x2, y2 = (int(v) for v in material['box'])
                cv2.rectangle(display, (x1, y1), (x2, y2), (255, 180, 0), 2)
                cv2.putText(display, material.get('color_name', 'material'),
                            (x1, max(18, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (255, 180, 0), 1)
            self._draw_grab_deadzone(display)

        tag = {'place': 'PLACE 0x44', 'grab': 'GRAB 0x42',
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

        dz_txt = (f'dz {self._dz_count}/{self.dz_frames_required} '
                  f'center=({self.dz_center[0]:.0f},{self.dz_center[1]:.0f})mm '
                  f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px')
        if self._trig_sent:
            dz_txt += ('  0x44 SENT' if self.phase == PHASE_PLACE
                       else '  0x42 SENT')
        if self.phase == PHASE_GRAB:
            dz_txt = (f'grab={self._grab_state} dz={self._dz_count}/{self.dz_frames_required} '
                      f'RAWDATA={self.raw_count} SELECT={self.select_count}')
        cv2.putText(display, dz_txt, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0) if self._trig_sent else (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 300, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        use_gui = not self.args.headless and (os.name == 'nt' or bool(
            os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')))
        stream = None
        try:
            if self.args.stream_port:
                from frame_stream import FrameStream
                stream = FrameStream(self.args.stream_host, self.args.stream_port,
                                     self.args.stream_fps, self.args.stream_quality)
                print(f'✅ 网页视频预览: http://<NX_IP>:{stream.port}/', flush=True)
            if not use_gui:
                print('✅ 无窗口运行, 无需显示屏; Ctrl+C 退出', flush=True)
            self._run_capture_loop(use_gui, stream)
        finally:
            self.cap.release()
            if stream is not None:
                stream.close()
            if use_gui:
                cv2.destroyAllWindows()
            if self.stm32 is not None:
                self.stm32.disconnect()
            print('✅ 程序退出', flush=True)

    def _run_capture_loop(self, use_gui, stream):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        if self.args.preview_only:
            print('✅ 只预览摄像头: 不检测、不连接串口、不执行动作', flush=True)
        else:
            self._print_flow_info()
        started = time.monotonic()
        fail = 0
        while not self.args.duration or time.monotonic()-started < self.args.duration:
            ret, frame = self.cap.read()
            if not ret:
                fail += 1
                if fail >= 5:
                    print('❌ 连续读取帧失败, 退出')
                    break
                continue
            fail = 0

            if self.args.preview_only:
                display = frame
            else:
                self._auto_reconnect_serial()
                result = None
                slot_mm = {}
                if self.phase == PHASE_PLACE:
                    result = self.detector.process_frame(frame)
                    slot_mm = self._detect_slots(result)
                    self.step_place(result, slot_mm)
                elif self.phase == PHASE_GRAB:
                    if self._grab_state == GRAB_ALIGN:
                        material, xyz = self._grab_target(frame)
                    else:
                        material, xyz = None, None
                    self.step_grab(material, xyz)
                display = self.draw(frame, result, slot_mm)
            if stream is not None:
                stream.publish(display)
            if not use_gui:
                continue
            cv2.imshow('Ring Place+Grab (0x44 place / 0x33 stream / 0x42 grab)', display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(SCRIPT_DIR, f'ring_place_grab_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif not self.args.preview_only and key == ord('r'):
                self.restart()
            elif not self.args.preview_only and key in (ord('c'), ord(' ')):
                self._simulate_crane_done()

    def _print_flow_info(self):
        print(f'✅ 放置顺序: {PLACE_ORDER} (0x44) | '
              f'抓取顺序: {GRAB_ORDER} (SELECT_RING 0x42) '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        print('放置发 0x31 环心流; 抓取发 0x33 物料XYZ流, 对准后发0x42')
        print('上位机判断视觉死区到位, 下位机执行车辆微调和塔吊动作')
        print(f'环心/物料中心连续 {self.dz_frames_required} 帧落在死区矩形 '
              f'center=({self.dz_center[0]:.0f},{self.dz_center[1]:.0f})mm '
              f'rect={self.dz_size[0]:.0f}x{self.dz_size[1]:.0f}px 内:')
        print('  放置进死区 -> 0x44 | 抓取进死区 -> SELECT_RING 0x42')
        print('每个动作只等一次 crane_done 推进 i, 按 q 退出, 按 r 重新开始')
        print('-' * 60)

        self._reason = f'place ring{self.target_ring} align'

    def _simulate_crane_done(self):
        """断开串口时模拟一次动作完成; 抓取仍须视觉死区到位"""
        if self.stm32.is_connected:
            return False
        if self.phase == PHASE_PLACE:
            self._on_step_done('放置')
            return True
        if self.phase != PHASE_GRAB:
            return False
        if self._grab_state == GRAB_ALIGN:
            if self.last_mm is None or self._dz_count < self.dz_frames_required:
                print('🔧 尚未视觉死区到位, 不模拟抓取完成')
                return False
            self._offline_simulation = True
            self._trig_sent = True
            self._grab_state = GRAB_WAIT
            self._send_t0 = time.time()
            self._ros_log(f'SIM SELECT_RING {self.target_ring} (serial off)')
        self.stm32.is_crane_done = True
        print(f'🔧 模拟一次塔吊抓取完成 (环{self.target_ring})')
        return True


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
    try:
        RingPlaceGrabTest(args, ros_pub=ros_pub).run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
