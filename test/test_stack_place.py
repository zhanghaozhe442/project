#!/usr/bin/env python3
"""同色两层码垛测试: 持续发送RAWDATA(XY、圆盘目标索引、yaw)，收到0x43推进目标。

第二轮固定按物理环号1→2→3码垛，每完成一环才检测下一环的底层物体。
第一轮实际颜色/环位对应关系确定当前底块颜色，YOLO检测该色底块并选车上同色槽位。
本脚本只发送0x33，圆盘转位与放置由下位机处理。
原Z的两个字节发送当前待放颜色对应的车上圆盘槽号1/2/3。
复用 agv_vision 的 YOLO ONNX 检测器 (OpenCV DNN)、坐标转换和串口封装。
圆环检测车体yaw，经EmaFilterAngle(alpha=0.4)滤波后随0x33发送。
0x33: [39][33][x:int16 LE][y:int16 LE][target_index:uint16 LE][yaw:float32 LE][XOR][FF]，共14字节。
--dry-run 不打开串口；--preview-only 不加载模型、不连接串口。

ROS2串口日志 (source ROS2环境后自动启用，也可加 --ros):
    ros2 topic echo /stack_place/serial_log
    --ros-topic 可改话题，--no-ros 禁用；预演发送记录标为DRY。
"""

import argparse
import math
import os
from pathlib import Path
import sys
import time

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
if (PROJECT_DIR / 'agv_vision' / 'yolo_detector.py').is_file():
    sys.path.insert(0, str(PROJECT_DIR))
from agv_vision.ring_shift_controller import RingShiftController, gate_visual, add_arguments as add_shift_arguments
COLORS = {1: 'red', 2: 'yellow', 3: 'blue', 4: 'green',
          5: 'black', 6: 'lightblue'}
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}


def parse_args(argv=None, *, integrated=False):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('camera', nargs='?', type=int, default=None)
    p.add_argument('--port', help='实机串口，例 /dev/ttyUSB0；实机运行必须指定')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--first-round-colors', nargs=3, type=int, choices=range(1, 7),
                   metavar=('FIRST', 'SECOND', 'THIRD'),
                   help='第一轮实际放置的颜色，用于确认已有同色底层；1红 2黄 3蓝 4绿 5黑 6浅蓝')
    p.add_argument('--order-colors', '--second-round-colors', nargs=3, type=int,
                   choices=range(1, 7), dest='order_colors',
                   help='兼容旧参数，仅校验颜色；实际码垛顺序固定为环号1→2→3')
    p.add_argument('--slot-colors', nargs=3, type=int, choices=range(1, 7),
                   metavar=('SLOT1', 'SLOT2', 'SLOT3'),
                   help='第二轮车上槽位1/2/3颜色；用于匹配当前任务色的车上槽号')
    p.add_argument('--select-by-color', action='store_true',
                   help='兼容旧参数；现在始终按颜色匹配第二轮车上槽位')
    p.add_argument('--res', type=int, choices=(320, 640), default=640)
    p.add_argument('--model', default=str(PROJECT_DIR / 'best.onnx'),
                   help='YOLO onnx 模型路径 (默认项目根目录 best.onnx)')
    p.add_argument('--conf', type=float, default=0.35)
    p.add_argument('--iou', type=float, default=0.45)
    p.add_argument('--min-area', type=float, default=None)
    p.add_argument('--roi', nargs=4, type=int, metavar=('X', 'Y', 'W', 'H'),
                   help='仅检测暂存区下层物块，排除车上物料；默认全图')
    p.add_argument('--diameter-mm', type=float, default=50.0)
    p.add_argument('--depth-range', nargs=2, type=float, default=[1.0, 32767.0],
                   metavar=('MIN', 'MAX'))
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次有效0x33发送后等待0x43秒数；0不限；断线等待时间不计入')
    p.add_argument('--dry-run', action='store_true', help='检测/状态机预演，不连接串口')
    p.add_argument('--preview-only', action='store_true', help='只看相机，不加载模型/串口')
    p.add_argument('--headless', action='store_true', help='禁用窗口；无DISPLAY时自动启用')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--duration', type=float, default=0.0, help='运行秒数；0不限')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough 圆检测降采样比例 (0.25~1.0, 默认 0.5 提速)')
    ros = p.add_mutually_exclusive_group()
    ros.add_argument('--ros', action='store_true', help='启用ROS2串口日志；ROS环境下自动启用')
    ros.add_argument('--no-ros', action='store_true', help='禁用ROS2串口日志')
    p.add_argument('--ros-topic', default='/stack_place/serial_log',
                   help='串口收发日志话题，std_msgs/String (默认 %(default)s)')
    add_shift_arguments(p)
    p.add_argument('--first-round-positions', nargs=3, type=int, choices=(1,2,3),
                   help='必填：与第一轮实际颜色逐项对应的环号，决定1→2→3底块颜色及粗移目标')
    args = p.parse_args(argv)
    try:
        RingShiftController.from_args(args, zone=4)
    except ValueError as error:
        p.error(str(error))
    if args.first_round_positions is not None:
        if sorted(args.first_round_positions) != [1,2,3] or args.first_round_colors is None:
            p.error('第一层环位必须与颜色对应且为1/2/3排列')
        args.ring_color_map = dict(zip(args.first_round_colors,args.first_round_positions))
    if not args.preview_only and args.first_round_colors is None:
        p.error('请指定 --first-round-colors，填写第一轮第1/2/3次实际放置的颜色')
    if not args.preview_only:
        if args.first_round_positions is None:
            p.error('请指定 --first-round-positions，不能凭颜色列表猜测第一轮物料所在环号')
        if args.slot_colors is None:
            p.error('请指定 --slot-colors，填写第二轮车上槽位1/2/3的实际颜色')
        if len(set(args.slot_colors)) != 3:
            p.error('按颜色选槽位时，车上三个槽位的颜色必须不同')
        if sorted(args.first_round_colors) != sorted(args.slot_colors):
            p.error('第一轮目标颜色和第二轮车上颜色必须一致，才能按颜色选槽位')
        if args.order_colors is not None and sorted(args.order_colors) != sorted(args.first_round_colors):
            p.error('旧 --order-colors 参数必须包含第一轮的三个颜色各一次')
        args.order_colors = [color for color, ring in sorted(args.ring_color_map.items(),
                                                           key=lambda item: item[1])]
    if not integrated and not args.preview_only and not args.dry_run and not args.port:
        p.error('实机运行需要 --port；预演请用 --dry-run')
    args.min_area = args.min_area if args.min_area is not None else (800 if args.res == 640 else 200)
    numbers = (args.conf, args.iou, args.min_area, args.diameter_mm,
               args.timeout, args.duration, *args.depth_range)
    if not all(math.isfinite(v) for v in numbers):
        p.error('数值参数必须有限，不能用 nan/inf')
    if not (0 < args.conf <= 1 and 0 < args.iou <= 1):
        p.error('conf、iou 必须在(0,1]')
    if args.diameter_mm <= 0 or args.min_area <= 0:
        p.error('物料直径、min-area 必须为正')
    if min(args.timeout, args.duration) < 0 or args.baud < 1:
        p.error('timeout/duration 不得为负；baud 必须为正')
    lo, hi = args.depth_range
    if not (0 < lo < hi <= 32767):
        p.error('depth-range 必须满足 0<MIN<MAX<=32767')
    if args.roi and (min(args.roi[:2]) < 0 or min(args.roi[2:]) <= 0):
        p.error('ROI X/Y不得为负，W/H必须为正')
    return args


class RosSerialLogPublisher:
    """可选ROS2日志；独立context/executor，退出时释放，不影响其他节点。"""

    def __init__(self, topic='/stack_place/serial_log'):
        import threading
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._String = String
        self._context = Context()
        self._node = self._executor = self._thread = None
        self._lock = threading.Lock()
        self._started = time.monotonic()
        self._count = 0
        try:
            rclpy.init(args=[], context=self._context)
            self._node = rclpy.create_node('stack_place_serial_log_%d' % os.getpid(),
                                            context=self._context)
            self._pub = self._node.create_publisher(String, topic, 10)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._executor.spin, daemon=True)
            self._thread.start()
        except Exception:
            self.shutdown()
            raise

    def publish(self, text):
        try:
            with self._lock:
                msg = self._String()
                msg.data = '[%7.2fs #%d] %s' % (
                    time.monotonic() - self._started, self._count, text)
                self._pub.publish(msg)
                self._count += 1
        except Exception as error:
            print('[ROS2] log publish failed: %s' % error, file=sys.stderr)

    def shutdown(self):
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=1.0)
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._node is not None:
            self._node.destroy_node()
        if self._context.ok():
            self._rclpy.shutdown(context=self._context)


class DryRunProtocol:
    """只模拟接口，不打开串口，不发机械动作。"""
    is_connected = True
    is_crane_done = False

    def rawdata_send(self, x, y, target_index, yaw_angle=0.0):
        return True

    def disconnect(self):
        pass


class StackPlaceFlow:
    """固定环1→2→3；ALIGN检测当前底块，WAIT_DONE收到0x43后才切下一环。"""

    def __init__(self, args, protocol, emit=print, clock=time.monotonic,
                 serial_log=None):
        from agv_vision.detection_filter import EmaFilterAngle

        self.args = args
        self.protocol = protocol
        self.emit = emit
        self.clock = clock
        self.serial_log = serial_log
        color_to_ring = dict(getattr(args, 'ring_color_map', {}))
        if (len(color_to_ring) != 3 or sorted(color_to_ring.values()) != [1, 2, 3]
                or set(color_to_ring) != set(args.slot_colors)
                or set(color_to_ring) != set(args.first_round_colors)):
            raise ValueError('码垛需要第一轮实际颜色→环号1/2/3的完整对应关系及同色车槽')
        self.ring_colors = tuple(color for color, ring in sorted(color_to_ring.items(),
                                                               key=lambda item: item[1]))
        args.order_colors = list(self.ring_colors)
        self.yaw_filter = EmaFilterAngle(alpha=0.4)
        self.yaw_angle = 0.0
        self.index = 0
        self.phase = 'ALIGN'
        self.xyz = None
        self.point = None
        self.sent_at = None
        self.reason = 'waiting base block on ring 1'
        self.raw_count = 0
        self.place_count = 0
        self.resume_phase = None
        self.disconnected_at = None
        self.next_connect_at = None
        self.pending_done = False
        self.view_search = RingShiftController.from_args(args,zone=4)

    @property
    def placement(self):
        return self.index + 1 if self.index < 3 else None

    @property
    def target_ring(self):
        return self.index + 1 if self.index < 3 else None

    @property
    def slot(self):
        if self.index >= 3:
            return None
        return self.args.slot_colors.index(self.color) + 1

    @property
    def color(self):
        return self.ring_colors[self.index] if self.index < 3 else None

    def reject(self, reason):
        self.xyz = self.point = None
        self.reason = reason

    def fail(self, reason):
        self.reject(reason)
        self.phase = 'ERROR'
        self.emit('[STOP] ' + reason)

    def _log_serial(self, text):
        if self.serial_log is not None:
            prefix = 'DRY ' if self.args.dry_run else ''
            try:
                self.serial_log(prefix + text)
            except Exception as error:
                # 观测日志失败不能中断已发送动作的状态更新。
                print('[ROS2] serial log failed: %s' % error, file=sys.stderr)

    def _wait_for_serial(self, reason):
        if self.phase != 'WAIT_SERIAL':
            self.resume_phase = self.phase
            self.disconnected_at = self.clock()
            self.next_connect_at = self.disconnected_at
            self.pending_done = (self.resume_phase == 'WAIT_DONE'
                                 and bool(self.protocol.is_crane_done))
            self.phase = 'WAIT_SERIAL'
            self.reject(reason)
            self.yaw_filter.reset()
            self.yaw_angle = 0.0
            self._log_serial('SERIAL_DISCONNECTED ' + reason)
            self.emit('[WAIT_SERIAL] %s; retry every 2s' % reason)

    def _try_reconnect(self):
        now = self.clock()
        if now < self.next_connect_at:
            return
        self.next_connect_at = now + 2.0
        self.pending_done = (self.pending_done or
                             (self.resume_phase == 'WAIT_DONE'
                              and bool(self.protocol.is_crane_done)))
        try:
            self.protocol.disconnect()
        except OSError as error:
            self._log_serial('SERIAL_CLOSE_FAILED %s' % error)
        try:
            connected = self.protocol.connect()
        except OSError as error:
            connected = False
            self._log_serial('SERIAL_CONNECT_FAILED %s' % error)
        if not connected or not self.protocol.is_connected:
            return
        if self.resume_phase == 'WAIT_DONE' and self.sent_at is not None:
            self.sent_at += self.clock() - self.disconnected_at
        self.protocol.is_crane_done = bool(self.pending_done or
                                         (self.resume_phase == 'WAIT_DONE'
                                          and self.protocol.is_crane_done))
        self.phase = self.resume_phase
        self.reason = 'serial reconnected; waiting fresh detection'
        self._log_serial('SERIAL_RECONNECTED phase=%s target_index=%d' %
                         (self.phase, self.slot))
        self.emit('[SERIAL] reconnected; resume ' + self.phase)

    def step(self, candidates, ring_result=None):
        """candidates为ROI内物块；ring_result为全图圆环检测，用于车体yaw。"""
        if self.phase in ('DONE', 'ERROR'):
            return
        if self.phase == 'WAIT_SERIAL':
            self._try_reconnect()
            return
        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
            gate_visual(self,self.target_ring,{},self.protocol,True)
            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
                return
        if not self.protocol.is_connected:
            self._wait_for_serial('serial disconnected')
            self._try_reconnect()
            return
        if self.phase == 'WAIT_DONE':
            if self.protocol.is_crane_done:
                self.protocol.is_crane_done = False
                self.view_search.record_completion(self.target_ring)
                self.emit('[RX 0x43] placement=%d color=%s slot=%d ring=%d complete' %
                          (self.placement, COLORS[self.color], self.slot, self.target_ring))
                self.index += 1
                self.place_count += 1
                self.reject('waiting base block on next ring')
                self.yaw_filter.reset()
                self.yaw_angle = 0.0
                self.sent_at = None
                self.phase = 'DONE' if self.index == 3 else 'ALIGN'
                if self.phase == 'DONE':
                    self.emit('[DONE] stacked on rings 1 -> 2 -> 3')
                return  # 下一帧再检测，禁止复用完成反馈所在帧的旧坐标。
            if self.args.timeout and self.clock() - self.sent_at >= self.args.timeout:
                self.fail('0x43 timeout; do not retry automatically')
                return

        waiting = self.phase == 'WAIT_DONE'
        if not waiting:
            self.protocol.is_crane_done = False  # 清除等待阶段以外的旧反馈。
        ring_result = ring_result or {}
        yaw = ring_result.get('yaw_angle')
        if (ring_result.get('ring_count', 0) >= 2
                and yaw is not None and math.isfinite(yaw)):
            self.yaw_angle = self.yaw_filter.update(yaw)
        else:
            self.yaw_filter.reset()
            self.yaw_angle = 0.0
        same_color = [(m, xyz) for m, xyz in candidates if m.get('color_id') == self.color]
        visible = {self.target_ring: True} if len(same_color) else {}
        if gate_visual(self,self.target_ring,visible,self.protocol,waiting):
            return
        if len(same_color) != 1:
            self.reject(('ring=%d: no matching base block' if not same_color else
                         'ring=%d: multiple same-color blocks; restrict --roi') % self.target_ring)
            return
        material, raw = same_color[0]
        point = (material.get('cx'), material.get('cy'))
        if (raw is None or len(raw) != 3 or
                not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (*raw, *point)) or
                not self.args.depth_range[0] <= raw[2] <= self.args.depth_range[1] or
                any(not -32768 <= v <= 32767 for v in raw)):
            self.reject('invalid XYZ/center/depth; no data sent')
            return
        self.point = point
        self.xyz = tuple(raw)
        # Z只用于本地估深/有效性检查，线上第三字段是当前目标槽号。
        payload = (int(round(self.xyz[0])), int(round(self.xyz[1])), self.slot)
        try:
            sent = self.protocol.rawdata_send(*payload, yaw_angle=self.yaw_angle)
        except OSError:
            sent = False
        if not sent:
            self._log_serial('TX_FAILED RAWDATA(0x33) x=%d y=%d mm target_index=%d yaw_angle=%sdeg' %
                             (*payload, self.yaw_angle))
            self._wait_for_serial('RAWDATA write failed')
            return
        self.raw_count += 1
        self._log_serial('TX RAWDATA(0x33) x=%d y=%d mm target_index=%d '
                         'yaw_angle=%sdeg placement=%d color=%s(%d) slot=%d ring=%d' %
                         (*payload, self.yaw_angle, self.placement, COLORS[self.color], self.color,
                          self.slot, self.target_ring))
        self.reason = 'ring=%d RAWDATA XY=%s mm target_index=%d yaw=%.2fdeg; waiting 0x43' % (
            self.target_ring, payload[:2], payload[2], self.yaw_angle)
        if waiting:
            return
        # 不再发送0x44；保留本次0x33发送期间收到的新完成反馈。
        self.phase = 'WAIT_DONE'
        self.sent_at = self.clock()
        self.emit('[%sTX 0x33] placement=%d color=%s target_index=%d ring=%d; place handled by STM32' %
                  ('DRY ' if self.args.dry_run else '', self.placement, COLORS[self.color], self.slot,
                   self.target_ring))

    def simulate_done(self):
        if self.args.dry_run and self.phase == 'WAIT_DONE':
            self.protocol.is_crane_done = True
            self._log_serial('RX crane_done(0x43) simulated')


def detect_candidates(detector, converter, frame, roi):
    """排除边界截断框，避免错误的框宽度导致错误深度。"""
    materials = detector.detect_all(frame)
    height, width = frame.shape[:2]
    rx, ry, rw, rh = roi or (0, 0, width, height)
    candidates = []
    for item in materials:
        box = item.get('box')
        if box is None or len(box) != 4 or not all(math.isfinite(v) for v in box):
            continue
        x1, y1, x2, y2 = box
        # 原始检测框保持全图坐标；截断框仍作为同色候选，阻止错误消歧。
        valid = (rx < x1 < x2 < rx + rw - 1 and ry < y1 < y2 < ry + rh - 1)
        raw = detector.box_width_to_mm(box, converter) if valid else None
        material = dict(item, cx=(x1 + x2) / 2, cy=(y1 + y2) / 2)
        candidates.append((material, raw))
    return materials, candidates


class StackPlaceTask(StackPlaceFlow):
    """供完整状态机调用；检测、坐标换算和码垛步骤均由本文件管理。"""

    def __init__(self, args, protocol, ros_pub=None):
        from agv_vision.coord_converter import CoordConverter
        from agv_vision.yolo_detector import YoloDetector
        from agv_vision.ring_detector import RingDetector

        super().__init__(args, protocol, serial_log=ros_pub.publish if ros_pub else None)
        self.width, self.height = args.res, args.res * 3 // 4
        if args.roi and (min(args.roi[:2]) < 0 or min(args.roi[2:]) <= 0
                         or args.roi[0] + args.roi[2] > self.width
                         or args.roi[1] + args.roi[3] > self.height):
            raise ValueError('码垛 ROI 超出图像范围')
        k = INTRINSICS[args.res]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'], dist_coeffs=k['dist'],
            material_diameter_mm=args.diameter_mm)
        self.detector = YoloDetector(
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.converter.cx, center_y=self.converter.cy,
            roi=args.roi, min_area=args.min_area)
        scale = self.width / 640.0
        hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
        self.ring_detector = RingDetector({
            'center_x': self.width // 2, 'center_y': self.height // 2,
            'min_radius': max(6, int(20 * scale)), 'max_radius': int(180 * scale),
            'min_dist': max(8, int(30 * scale)), 'hough_param1': 100.0,
            'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
            'hough_scale': hough_scale,
            'min_group_circles': 2 if hough_scale < 1.0 else 3,
            'stability_frames': 8,
            'stability_threshold': 5.0, 'color_detect': False})

    def step_frame(self, frame):
        if self.phase in ('ALIGN', 'WAIT_DONE'):
            _, candidates = detect_candidates(self.detector, self.converter, frame, self.args.roi)
            result = self.ring_detector.process_frame(frame)
        else:
            candidates, result = [], None
        self.step(candidates, result)
        if self.phase == 'ERROR':
            raise RuntimeError(self.reason)
        return self.phase == 'DONE'


def run(args):
    import cv2
    from web_view import WebViewer, display_available
    if str(PROJECT_DIR) not in sys.path:
        sys.path.insert(0, str(PROJECT_DIR))
    from material_serial import open_camera, set_camera_resolution
    has_gui = display_available()
    viewer = None
    want_web = (args.web or not has_gui) and args.web_port != 0
    if want_web:
        viewer = WebViewer('Stack place 1 -> 2 -> 3', port=args.web_port)
        print('浏览器画面: http://<本机IP>:%d/ (按钮代替 q/c/空格)' % viewer.port)
    gui = (not args.headless) and has_gui and viewer is None
    cap = protocol = detector = ros_pub = None
    try:
        if (not args.preview_only and not args.no_ros
                and (args.ros or os.environ.get('ROS_DISTRO'))):
            try:
                ros_pub = RosSerialLogPublisher(args.ros_topic)
                print('ROS2 serial log: %s (std_msgs/String)' % args.ros_topic)
                print('查看发送数据: ros2 topic echo %s' % args.ros_topic)
            except Exception as error:
                print('[ROS2] serial log unavailable: %s' % error, file=sys.stderr)
        cap, camera = open_camera(args.camera)
        if cap is None:
            raise RuntimeError('cannot open camera')
        width, height = set_camera_resolution(cap, args.res, args.res * 3 // 4)
        if not args.preview_only and (width, height) != (args.res, args.res * 3 // 4):
            raise RuntimeError('actual camera size differs from calibrated --res')
        if args.roi and (args.roi[0] + args.roi[2] > width or args.roi[1] + args.roi[3] > height):
            raise ValueError('--roi exceeds camera frame')
        flow = None
        if not args.preview_only:
            from agv_vision.coord_converter import CoordConverter
            from agv_vision.yolo_detector import YoloDetector
            from agv_vision.ring_detector import RingDetector
            k = INTRINSICS[args.res]
            converter = CoordConverter(fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
                                       dist_coeffs=k['dist'], material_diameter_mm=args.diameter_mm)
            detector = YoloDetector(model_path=args.model, conf=args.conf, iou=args.iou,
                                    center_x=converter.cx, center_y=converter.cy,
                                    roi=args.roi, min_area=args.min_area)
            scale = width / 640.0
            hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
            ring_detector = RingDetector({
                'center_x': width // 2, 'center_y': height // 2,
                'min_radius': max(6, int(20 * scale)),
                'max_radius': int(180 * scale),
                'min_dist': max(8, int(30 * scale)),
                'hough_param1': 100.0,
                'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
                'hough_scale': hough_scale,
                'min_group_circles': 2 if hough_scale < 1.0 else 3,
                'stability_frames': 8, 'stability_threshold': 5.0,
                'color_detect': False,
            })
            if args.dry_run:
                protocol = DryRunProtocol()
            else:
                from stack_serial_protocol import StackSTM32Protocol
                protocol = StackSTM32Protocol(port=args.port, baud=args.baud)

                def on_serial_rx(name, raw):
                    raw_hex = bytes(raw).hex(' ')
                    if name == 'crane_done':
                        print('[RX 0x43] 收到码垛完成反馈 hex=%s' % raw_hex, flush=True)
                    if ros_pub is not None:
                        ros_pub.publish('RX %s hex=%s' % (name, raw_hex))

                protocol.on_rx_data = on_serial_rx
                # 首次连接和后续重连均由状态机处理，失败时继续相机循环。
            flow = StackPlaceFlow(args, protocol,
                                  serial_log=ros_pub.publish if ros_pub is not None else None)
            print('Stack ring order: 1 -> 2 -> 3; base colors: ' +
                  ' -> '.join(COLORS[c] for c in args.order_colors))
            slot_order = [args.slot_colors.index(c) + 1 for c in args.order_colors]
            print('RAWDATA(0x33) only; turntable rotation/place handled by STM32')
            print('0x33: XY int16 + target_index uint16 + filtered yaw float32, 14 bytes')
            print('Target index order: ' + ' -> '.join(map(str, slot_order)))
            print('No deadzone; advance target on RX 43 FF FF 43')
        print('camera=%s %dx%d GUI=%s mode=%s' %
              (camera, width, height, gui, 'preview' if args.preview_only else
               'dry-run' if args.dry_run else 'serial'))
        print('q: quit; c/space: simulate completion ONLY in dry-run WAIT_DONE')
        started = last_status = time.monotonic()
        while not flow or flow.phase not in ('DONE', 'ERROR'):
            if args.duration and time.monotonic() - started >= args.duration:
                print('[STOP] requested duration reached')
                break
            captured_ns = time.time_ns()
            ok, frame = cap.read()
            if not ok or frame is None:
                raise RuntimeError('camera read failed; stop')
            if frame.shape[:2] != (height, width):
                raise RuntimeError('camera frame size changed; stop')
            materials = []
            if flow:
                # 等待完成时持续检测；重连期间保持相机和界面运行。
                ring_result = None
                if flow.phase in ('ALIGN', 'WAIT_DONE'):
                    materials, candidates = detect_candidates(detector, converter, frame, args.roi)
                    ring_result = ring_detector.process_frame(frame)
                else:
                    candidates = []
                flow.frame_stamp_ns = captured_ns
                flow.step(candidates, ring_result)
                if time.monotonic() - last_status >= 1.0:
                    print('%s placement=%s ring=%s color=%s slot=%s %s' %
                          (flow.phase, flow.placement, flow.target_ring, flow.color, flow.slot, flow.reason))
                    last_status = time.monotonic()
            if gui or viewer is not None:
                display = frame.copy()
                if args.roi:
                    x, y, w, h = args.roi
                    cv2.rectangle(display, (x, y), (x + w, y + h), (0, 200, 200), 1)
                if flow:
                    detector.draw_overlay(display, materials, target_color_id=flow.color)
                    cv2.putText(display, '%s ring=%s color=%s slot=%s' %
                                (flow.phase, flow.target_ring, flow.color, flow.slot),
                                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
                    cv2.putText(display, flow.reason, (10, height - 15),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
                if viewer is not None:
                    viewer.update(display)
                if gui:
                    cv2.imshow('Stack place 1 -> 2 -> 3', display)
                    key = cv2.waitKey(1) & 0xFF
                else:
                    key = 0xFF
                if viewer is not None:
                    web_key = viewer.get_key()
                    if web_key is not None and len(web_key) == 1:
                        key = ord(web_key)
                if key == ord('q'):
                    break
                if flow and key in (ord('c'), ord(' ')):
                    flow.simulate_done()
        return 2 if flow and flow.phase == 'ERROR' else 0
    finally:
        if protocol is not None:
            protocol.disconnect()
        if cap is not None:
            cap.release()
        if gui:
            cv2.destroyAllWindows()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


def main():
    args = parse_args()
    try:
        return run(args)
    except KeyboardInterrupt:
        print('[STOP] interrupted')
        return 130
    except (RuntimeError, ValueError, ImportError, OSError) as error:
        print('[ERROR] %s' % error, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
