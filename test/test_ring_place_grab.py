#!/usr/bin/env python3
"""放置→抓取 全流程串口测试 (0x31帧格式见 ring_serial_protocol.py)

流程 (与流程图一一对应):
  放置阶段 (按 --colors/--positions 的任务码顺序):
    1) i=1, 发送 i 号环坐标: 每帧 CIRCLE_CENTRE(0x31) 流 (环心-对准基准 偏移mm)
    2) 当前目标环坐标发送成功后, 开始等待0x43完成反馈
    3) 持续发送坐标流, 不判断死区或连续帧数
    4) 收到 0x43 crane_done, 放置完毕 -> i++ 回到 1); i>3 进入抓取阶段

  抓取阶段 (与放置任务同序，不逆序抓回):
    1) YOLO 检测物体, 按当前任务环位映射到真实颜色，选择相应 color_id 的物体
    2) 根据物体检测框换算 x,y mm, 不依赖被遮挡的圆环
    3) 发送该物体XY及转盘索引0的14字节0x33，Z仅本地使用，不发CIRCLE_CENTRE
    4) 物体坐标发送成功后, 开始等待0x43完成反馈, 并继续坐标流
    5) 收到 0x43, 抓取完毕 -> 下一任务色；三个任务色完成后 DONE

本脚本仅发送 CIRCLE_CENTRE(0x31)、RAWDATA(0x33)，0x44/0x42发送已注释;
0x31的 stable 字段改为 float32 LE 偏航角(度), 总长14字节, 环号使用uint16 LE; 0x61发送已注释。
实际对准/移动/夹爪动作由下位机自行完成。

用法:
    python test/test_ring_place_grab.py
    python test/test_ring_place_grab.py /dev/ttyUSB0
    python test/test_ring_place_grab.py --camera 0 --res 640 --port /dev/ttyUSB0
    python test/test_ring_place_grab.py --timeout 60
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
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR in sys.path:
    sys.path.remove(PROJECT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.material_detector import MaterialSlotTracker
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.detection_filter import EmaFilterAngle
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
GRAB_ORDER = (1, 2, 3)      # 无任务参数时的默认顺序；有二维码时与放置任务同序
# CRANE_ACTION_PLACE = 0    # 0x44发送停用

SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

PHASE_PLACE = 'place'
PHASE_GRAB = 'grab'
PHASE_DONE = 'done'


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='按任务码顺序放置(0x31)后同序抓回(0x33)，收到0x43推进')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='分辨率 (默认640)')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次目标坐标发送成功后等待 crane_done 的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--colors', nargs=3, type=int, choices=range(1, 7),
                   help='二维码本批的三个物料颜色，按抓取顺序填写')
    p.add_argument('--positions', nargs=3, type=int, choices=(1, 2, 3),
                   help='与 --colors 逐项对应的放置环位')
    p.add_argument('--align-center', '--dz-center', dest='align_center',
                   type=float, nargs=2, default=[12.0-2, -50.0],
                   metavar=('X', 'Y'),
                   help='0x31坐标偏移基准mm；--dz-center为兼容别名，无死区判定 (默认 %(default)s)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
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
    args = p.parse_args(argv)
    if (args.colors is None) != (args.positions is None):
        p.error('--colors 与 --positions 必须同时指定')
    if args.colors is not None and (len(set(args.colors)) != 3 or sorted(args.positions) != [1, 2, 3]):
        p.error('颜色不能重复，位置必须为 1/2/3 的排列')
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
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceGrabTest:
    """按二维码颜色/环位顺序放置(0x31)，再按同一任务顺序抓回(0x33)。"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.yaw_filter = EmaFilterAngle(alpha=0.4)

        # 阶段: 放完本批三个任务色，再按本批任务色顺序逐一抓回。
        self.phase = PHASE_PLACE
        self.place_idx = 0          # i-1 (放置)
        self.grab_idx = 0           # 指向 GRAB_ORDER
        self.place_order = tuple(getattr(args, 'positions', None) or PLACE_ORDER)
        self.grab_order = self.place_order
        colors = getattr(args, 'colors', None)
        self.ring_colors = dict(zip(self.place_order, colors)) if colors else {r: r for r in PLACE_ORDER}
        self.place_colors = [self.ring_colors[r] for r in self.place_order]
        self.grab_colors = [self.ring_colors[r] for r in self.grab_order]
        self.target_ring = self.place_order[0]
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
        self.align_center = tuple(map(float, args.align_center))
        self._waiting_done = False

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
            material_diameter_mm=50.0,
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

        self.material_detector = YoloDetector(
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.converter.cx, center_y=self.converter.cy,
        )

        self.slot_tracker = MaterialSlotTracker(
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
        if (self.stm32.is_connected
                and self.stm32.circle_centre_send(ox_i, oy_i, int(ring_id),
                                                 yaw_angle=yaw_angle)):
            self.cc_count += 1
            self._ros_log(f'TX CIRCLE_CENTRE ring={ring_id} '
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

    def _send_rawdata_grab(self, material_id, x_mm, y_mm, z_mm=None):
        """0x33 RAWDATA：XY与未配置转盘索引0，Z仅在上位机使用"""
        x_i, y_i = clamp_int16(x_mm), clamp_int16(y_mm)
        if (self.stm32.is_connected
                and self.stm32.rawdata_send(x_i, y_i, 0)):
            self._ros_log(f'TX RAWDATA(0x33) material={material_id} '
                          f'({x_i},{y_i})mm target_index=0')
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

    def _stream_align(self, result, slot_mm):
        """发送环坐标流，返回当前目标环坐标是否发送成功。"""
        yaw_angle = result.get('yaw_angle')
        # 单环/丢环时的默认0不是有效角度测量, 不混入EMA历史。
        if (result.get('ring_count', 0) >= 2
                and yaw_angle is not None and math.isfinite(yaw_angle)):
            yaw_angle = self.yaw_filter.update(yaw_angle)
        else:
            self.yaw_filter.reset()
            yaw_angle = 0.0
        valid = [r for r in (1, 2, 3) if r in slot_mm]

        tx, ty = self._target_xy(slot_mm)
        sent = False
        if tx is not None:
            self.last_mm = (tx, ty)
            # 保留原有坐标偏移基准，由下位机处理对准。
            sx = tx - self.align_center[0]
            sy = ty - self.align_center[1]
            sent = self._send_circle_centre(
                sx, sy, self.target_ring, yaw_angle,
                detail=f'visible={valid} '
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

        # 退回2号环的坐标只用于对准，不启动缺失目标的完成等待计时。
        return sent and self.target_ring in valid

    # ---------------- 阶段 ----------------

    def step_place(self, result, slot_mm):
        """放置阶段: 持续0x31坐标流，收到0x43后i++。"""
        if self.stm32.is_crane_done:
            self._ros_log(f'RX crane_done -> 放置环{self.target_ring} 完毕')
            self._on_step_done('放置')
            return
        target_sent = self._stream_align(result, slot_mm)

        if not self._waiting_done and target_sent:
            # self._send_crane_place(self.target_ring)  # 0x44停用
            self._waiting_done = True
            self._send_t0 = time.time()
            print(f'✅ [放置] 环{self.target_ring} 0x31坐标已发送，等待0x43')

        if self.stm32.is_crane_done:
            self._ros_log(f'RX crane_done -> 放置环{self.target_ring} 完毕')
            self._on_step_done('放置')
            return

        self._check_timeout('放置')

    def step_grab(self, frame):
        """抓取阶段: 选择当前任务颜色，收到0x43后推进到下一个任务。"""
        if self.stm32.is_crane_done:
            self._ros_log(f'RX crane_done -> 抓取物体{self.target_ring} 完毕')
            self._on_step_done('抓取')
            return

        self._materials = self.material_detector.detect_all(frame)
        target_sent = False
        # 环号是物理位置，颜色来自二维码；不能把环号直接当颜色 ID。
        target_color = getattr(self, 'ring_colors', {}).get(self.target_ring, self.target_ring)
        targets = [m for m in self._materials
                   if m['color_id'] == target_color]
        if not targets:
            self.last_mm = None
            self._reason = f'waiting color={target_color} at ring={self.target_ring}...'
        else:
            target = max(targets, key=lambda m: m['area'])
            xyz = self.material_detector.box_width_to_mm(
                target['box'], self.converter)
            if xyz is None or xyz[2] <= 0:
                self.last_mm = None
                self._reason = f'color={target_color} ring={self.target_ring} invalid box'
            else:
                x, y, z = xyz
                self.last_mm = (x, y)
                self._reason = (f'color={target_color} ring={self.target_ring} '
                                f'({x:.1f},{y:.1f},{z:.1f})mm')
                target_sent = self._send_rawdata_grab(target_color, x, y)

        if not self._waiting_done and target_sent:
            # self._send_select_ring(self.target_ring)  # 0x42停用
            self._waiting_done = True
            self._send_t0 = time.time()
            print(f'✅ [抓取] 环{self.target_ring} 颜色{target_color} 0x33坐标已发送，等待0x43')

        self._check_timeout('抓取')

    def _check_timeout(self, tag):
        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ [{tag}] 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_step_done(self, tag):
        """收到0x43才推进任务下标；放置和抓回均按二维码顺序。"""
        self.stm32.is_crane_done = False
        self._send_t0 = None
        place_order = getattr(self, 'place_order', PLACE_ORDER)
        grab_order = getattr(self, 'grab_order', GRAB_ORDER)
        if tag == '放置':
            self.place_count += 1
            self.place_idx += 1          # i++
            if self.place_idx >= len(place_order):
                self.phase = PHASE_GRAB
                self.grab_idx = 0
                self.target_ring = grab_order[0]
                self._reset_ring_state()
                self._reason = f'all placed, grab material ID={self.target_ring}'
                print('🎉 1/2/3 号圆环全部放置完成, 进入抓取阶段 '
                      f'(i={self.target_ring})')
                return
            self.target_ring = place_order[self.place_idx]
        else:
            self.grab_count += 1
            self.grab_idx += 1
            if self.grab_idx >= len(grab_order):
                self.phase = PHASE_DONE
                self._reason = 'all done'
                print(f'🎉 按任务顺序抓回完成: 颜色{getattr(self, "grab_colors", grab_order)}')
                return
            self.target_ring = grab_order[self.grab_idx]

        self._reset_ring_state()
        self._reason = f'{tag} done, switch to ring{self.target_ring}'
        condition = ('持续发送0x31坐标，等待0x43'
                     if self.phase == PHASE_PLACE
                     else f'持续发送物体ID={self.target_ring}的0x33坐标，等待0x43')
        print(f'➡️  [{tag}] i={self.target_ring} ({condition})')

    def _reset_ring_state(self):
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self._waiting_done = False
        self._send_t0 = None
        self.last_mm = None
        self._materials = []

    def restart(self):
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
        if self.phase == PHASE_PLACE:
            result = self.detector.process_frame(frame)
            self.step_place(result, self._detect_slots(result))
        elif self.phase == PHASE_GRAB:
            self.step_grab(frame)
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

    def draw(self, frame, result, slot_mm):
        display = frame.copy()
        if self.phase == PHASE_GRAB:
            self.material_detector.draw_overlay(
                display, self._materials, target_color_id=self.target_ring)
        elif result:
            self.detector.draw_overlay(display, result,
                                       labels=self._slot_labels or None)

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

        wait_txt = ('waiting 0x43' if self._waiting_done else 'waiting target coordinates')
        cv2.putText(display, wait_txt, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 300, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 放置顺序: {self.place_order} (0x31) | '
              f'抓取环位: {self.grab_order}，颜色: {self.grab_colors} (0x33) '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        print('放置阶段每帧发 1 条 CIRCLE_CENTRE(0x31), '
              '抓取阶段发目标物体 RAWDATA(0x33), 不发 CIRCLE_CENTRE')
        print('仅发送坐标，无死区或连续帧数门槛；0x44/0x42发送已注释')
        print('等 crane_done 推进 i, 按 q 退出, 按 r 重新开始')
        print('-' * 60)

        self._reason = f'place ring{self.target_ring} align'

        fail = 0
        while True:
            ret, frame = self.cap.read()
            if not ret:
                fail += 1
                if fail >= 5:
                    print('❌ 连续读取帧失败, 退出')
                    break
                continue
            fail = 0

            self._auto_reconnect_serial()

            result = {}
            slot_mm = {}
            if self.phase == PHASE_PLACE:
                result = self.detector.process_frame(frame)
                slot_mm = self._detect_slots(result)
                self.step_place(result, slot_mm)
            elif self.phase == PHASE_GRAB:
                self.step_grab(frame)

            display = self.draw(frame, result, slot_mm)
            cv2.imshow('Ring Place+Grab (0x31 place / 0x33 grab)',
                       display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(
                    SCRIPT_DIR,
                    f'ring_place_grab_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif key == ord('r'):
                self.restart()
            elif key in (ord('c'), ord(' ')):
                if self.phase in (PHASE_PLACE, PHASE_GRAB):
                    tag = '放置' if self.phase == PHASE_PLACE else '抓取'
                    print(f'🔧 模拟收到 crane_done ({tag} 环'
                          f'{self.target_ring})')
                    self.stm32.is_crane_done = True
                    self._on_step_done(tag)

        self.cap.release()
        cv2.destroyAllWindows()
        self.stm32.disconnect()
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
    try:
        RingPlaceGrabTest(args, ros_pub=ros_pub).run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
