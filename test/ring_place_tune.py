#!/usr/bin/env python3
"""
圆环放置+抓回工具 - 对齐旋转 → 升序放置 1/2/3 → 降序抓回车上

流程 (按流程图):
  0) ALIGN  : 锁定2号环对齐 (流式发 CIRCLE_CENTRE 0x31), 三环稳定后按车体偏差
              (yaw_angle, 正=右偏) 发一次旋转指令 ROTATE(0x61);
              |yaw|<=阈值直接跳过旋转; 等 0x40(旋转到位)/0x43 → i=1
  1) PLACE  : i=1→2→3 升序放置: 每帧流式发各环 CIRCLE_CENTRE(0x31),
              进环时发一次 SELECT_RING(i)(0x42), 等 crane_done(0x43) → i++;
              i>3 → i=3 转 GRAB (环3放置时已 SELECT_RING, 不重发)
  2) GRAB   : i=3→2→1 降序抓回车上: 每帧流式发 i 号环 RAWDATA(0x33, x/y/z mm),
              等 crane_done(0x43) → i-- 并发 SELECT_RING(i)(0x42); i<1 → DONE
  3) DONE   : 三个放完+抓完, 结束

移动/对准由下位机根据坐标流自行完成, 上位机只发坐标流 + SELECT_RING + 旋转指令。

用法:
    python test/ring_place_tune.py
    python test/ring_place_tune.py --camera 0 --res 640
    python test/ring_place_tune.py 0 /dev/ttyUSB0

按键:
    q        退出
    s        截图
    r        重新开始 (回对齐阶段)
    c/空格/f 模拟当前阶段等待的事件, 强制推进 (调试用)
"""

import argparse
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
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

# 相机内参预设 (与 ring_detect_node / task_manager 保持一致)
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

SERIAL_RESCAN_INTERVAL = 2.0        # 串口未连接时自动重连扫描间隔 (秒)
SELECT_RING_REPEAT = 10             # SELECT_RING 连发帧数 (防丢包)

PHASE_ALIGN = 'align'              # 锁定2号环对齐 + 旋转指令
PHASE_PLACE = 'place'              # 升序放置 i=1→2→3 (0x31 流 + 0x42)
PHASE_GRAB = 'grab'                # 降序抓回车上 i=3→2→1 (RAWDATA 0x33 流 + 0x42)
PHASE_DONE = 'done'                # 全部完成

SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='圆环放置+抓回: 旋转对齐 + SELECT_RING + CIRCLE_CENTRE/RAWDATA')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='分辨率 (默认640)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--align-thresh', type=float, default=1.5,
                   help='对齐旋转阈值(度), |yaw|<=此值不旋转直接进放置 (默认1.5)')
    p.add_argument('--rotate-sign', type=float, default=1.0,
                   help='旋转方向系数, 发送角度=-yaw*sign (默认1.0, 反了改-1)')
    p.add_argument('--rotate-speed', type=int, default=50,
                   help='旋转速度 0-255 (默认50)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place_tune/serial_log',
                   help='ROS2话题名 (默认 /ring_place_tune/serial_log)')
    args = p.parse_args(argv)
    scale = args.res / 640.0
    if args.min_radius is None:
        args.min_radius = max(6, int(20 * scale))
    if args.max_radius is None:
        args.max_radius = int(180 * scale)
    if args.min_dist is None:
        args.min_dist = max(8, int(30 * scale))
    return args


def ros_available():
    """检测当前 shell 是否已 source ROS2 环境 (rclpy 可导入)"""
    if not os.environ.get('ROS_DISTRO'):
        return False
    try:
        import rclpy  # noqa: F401  (探测性导入, 判断ROS环境)
        return True
    except Exception:
        return False


def usb_serial_devices():
    """列出当前可用的 USB 串口设备 (ttyUSB*/ttyACM*, 已排序去重)"""
    import glob
    ports = set()
    for pattern in ('/dev/ttyUSB[0-9]*', '/dev/ttyACM[0-9]*'):
        ports.update(glob.glob(pattern))
    return sorted(ports)


class RosSerialTxPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place_tune/serial_log (std_msgs/String)
    另开终端查看: ros2 topic echo /ring_place_tune/serial_log
    """

    def __init__(self, topic):
        import threading
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(
            f'ring_place_tune_serial_log_{os.getpid()}')
        self._pub = self._node.create_publisher(String, topic, 10)
        self._executor = SingleThreadedExecutor(
            context=self._node.context)
        self._executor.add_node(self._node)
        self._spin = threading.Thread(
            target=self._executor.spin, daemon=True)
        self._spin.start()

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
        for fn in (self._executor.shutdown, self._node.destroy_node):
            try:
                fn()
            except Exception:
                pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceTuner:
    """对齐旋转 → 升序放置 1/2/3 → 降序抓回车上"""

    def __init__(self, args, ros_pub=None):
        self.args = args
        self.port = args.port or ''
        self.phase = PHASE_ALIGN
        self.i = 1                      # 流程图变量 i: 放置 1→3 / 抓取 3→1
        self.target_ring = 2            # ALIGN 阶段锁定 2 号环
        self.rotate_sent = False        # 旋转指令是否已发
        self.rotate_angle = 0.0         # 已发送的旋转角度 (未乘 sign 的 yaw)
        self.place_count = 0
        self.grab_count = 0
        self.cc_count = 0
        self.raw_count = 0
        self.last_mm = None
        self._stream_reason = ''
        self._last_serial_scan = 0.0

        # 摄像头
        self.cap, self.cam_idx = open_camera(args.camera)
        if self.cap is None:
            raise SystemExit(
                f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
            )
        self.width, self.height = set_camera_resolution(
            self.cap, args.res, int(args.res * 0.75)
        )

        # 像素->mm (按分辨率选内参)
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], ring_diameter_mm=50.0,
        )

        # 圆环检测器 (与 ring_detect_node 相同配置, 半径按分辨率缩放)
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

        # 固定ID槽位跟踪: 给每个检测到的环分配物理环号 1/2/3
        self.slot_tracker = MaterialSlotTracker(
            max_id=3, match_dist=90.0 * self.width / 640.0,
            lost_frames=8, ghost_frames=30,
        )

        # 串口: 手动指定优先, 否则自动搜索 USB 串口
        self.stm32 = None
        tried = []

        def _try_open(port):
            proto = STM32Protocol(port=port, baud=115200)
            return proto if proto.connect() else None

        if args.port:
            tried.append(args.port)
            proto = _try_open(args.port)
            if proto is not None:
                self.stm32 = proto
                self.port = args.port
                print(f'✅ 串口已连接: {self.port}')
            else:
                print(f'⚠️  手动端口 {args.port} 连接失败, 自动搜索...')

        if self.stm32 is None:
            devs = usb_serial_devices()
            if devs:
                print(f'🔍 发现 USB 串口: {", ".join(devs)}')
            for port in devs:
                if port in tried:
                    continue
                proto = _try_open(port)
                if proto is not None:
                    self.stm32 = proto
                    self.port = port
                    print(f'✅ 串口自动搜索成功: {port}')
                    break
            if self.stm32 is None:
                self.port = args.port or (devs[0] if devs else '')
                self.stm32 = STM32Protocol(
                    port=self.port or '/dev/ttyUSB0', baud=115200)
                if devs:
                    print(f'❌ 无法打开串口: {", ".join(devs)}')
                print('⚠️  未连接串口 (可用 c/空格/f 键模拟完成信号调试)')

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        """串口接收事件 → ROS2 RX 日志"""
        if self.ros_pub is None:
            return
        self.stm32.on_rotate_reached = lambda: self._pub_rx(
            'rotate_reached (0x40) 旋转到位')
        self.stm32.on_crane_done = lambda: self._pub_rx(
            'crane_done (0x43) 塔吊动作完成')

    def _auto_reconnect_serial(self):
        """串口未连接时周期性重扫并自动重连"""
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
                    self.port = port
                    self._bind_serial_callbacks()
                    print(f'✅ 串口已自动重连: {port}')
                    break
            except Exception:
                continue

    def _pub_tx(self, cmd, detail, ok):
        if self.ros_pub is None:
            return
        status = 'SENT' if ok else 'SKIP(serial off)'
        self.ros_pub.publish(f'TX {cmd} {detail} -> {status}')

    def _pub_rx(self, text):
        if self.ros_pub is None:
            return
        self.ros_pub.publish(f'RX {text}')

    # ---------------- 发送 ----------------

    def _send_select_ring(self, ring_pos):
        """发 SELECT_RING(0x42) 连发 SELECT_RING_REPEAT 帧防丢包"""
        ok = False
        if self.stm32.is_connected:
            for _ in range(SELECT_RING_REPEAT):
                self.stm32.select_ring(int(ring_pos))
            ok = True
        self._pub_tx('SELECT_RING', f'ring={ring_pos} (0x42)', ok)

    def _send_circle_centre(self, ox, oy, ring_id, yaw_angle):
        """发 CIRCLE_CENTRE(0x31): 圆心偏移(mm) + uint16环号 + float32偏航角"""
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        ok = False
        if self.stm32.is_connected:
            self.stm32.circle_centre_send(ox_i, oy_i, int(ring_id), yaw_angle=yaw_angle)
            self.cc_count += 1
            ok = True
        self._pub_tx('CIRCLE_CENTRE',
                     f'ox={ox_i} oy={oy_i} ring={ring_id} '
                     f'yaw_angle={yaw_angle}deg (0x31)', ok)

    def _send_rawdata(self, x, y, z):
        """发 RAWDATA(0x33): 环心三维坐标(mm), 抓取回车阶段用"""
        xi, yi, zi = clamp_int16(x), clamp_int16(y), clamp_int16(z)
        ok = False
        if self.stm32.is_connected:
            self.stm32.rawdata_send(xi, yi, zi)
            self.raw_count += 1
            ok = True
        self._pub_tx('RAWDATA',
                     f'x={xi} y={yi} z={zi} ring={self.i} (0x33)', ok)

    def _send_rotate(self, angle_deg):
        """发 ROTATE(0x61): 车体旋转 angle_deg 度"""
        ok = False
        if self.stm32.is_connected:
            self.stm32.car_rotate(int(angle_deg), self.args.rotate_speed)
            ok = True
        self._pub_tx('ROTATE', f'angle={angle_deg:.1f}° (0x61)', ok)

    # ---------------- 视觉 ----------------

    def _detect_slots(self, result):
        """检测结果 → 固定ID跟踪 → 每环 (x,y,z)mm; 返回 slot_mm"""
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
        for t in tracked:
            mm = self.converter.ring_offset_to_mm(
                t['cx'] - self.detector.center_x,
                t['cy'] - self.detector.center_y,
                result.get('min_radius', self.args.min_radius),
            )
            if mm is not None:
                slot_mm[t['slot_id']] = (mm[0], mm[1], mm[2])
        return slot_mm

    def _target_xy(self, slot_mm):
        """取目标环坐标(x,y), 缺失退回 2 号环; 都缺失返回 (None, None)"""
        for rid in (self.target_ring, 2):
            if rid in slot_mm:
                x, y, _ = slot_mm[rid]
                return x, y
        return None, None

    # ---------------- 阶段 ----------------

    def step_align(self, result):
        """ALIGN: 锁定2号环流式发 CIRCLE_CENTRE; 稳定后按车体偏差(yaw)发旋转"""
        slot_mm = self._detect_slots(result)
        stable = 1 if result.get('stable') else 0
        yaw = result.get('yaw_angle', 0.0) or 0.0

        valid = [r for r in (1, 2, 3) if r in slot_mm]
        for rid in valid:
            rx, ry, _ = slot_mm[rid]
            self._send_circle_centre(rx, ry, rid, result.get('yaw_angle') or 0.0)
        # 2号环缺失 → 退回可用坐标以 ring_id=2 发送 (对齐参考)
        if 2 not in valid:
            rx, ry = self._target_xy(slot_mm)
            if rx is not None:
                self._send_circle_centre(rx, ry, 2, result.get('yaw_angle') or 0.0)

        tx, ty = self._target_xy(slot_mm)
        if tx is not None:
            self.last_mm = (tx, ty)

        if not self.rotate_sent:
            self._stream_reason = (f'align ring2: vis={valid} '
                                   f'stable={stable} yaw={yaw:.1f}°')
            if not result.get('stable') or len(valid) < 2:
                return
            if abs(yaw) <= self.args.align_thresh:
                print(f'✅ 车体偏差 {yaw:.1f}° ≤ {self.args.align_thresh}°, '
                      f'无需旋转, 直接放置')
                self._enter_place()
                return
            cmd = -yaw * self.args.rotate_sign
            print(f'🔄 车体偏差 {yaw:.1f}° (正=右偏), '
                  f'发旋转指令 {cmd:.1f}°')
            self._send_rotate(cmd)
            self.rotate_sent = True
            self.rotate_angle = yaw
            return

        # 已发旋转: 等 0x40(旋转到位) 或 0x43(流程图约定) 任一到达
        self._stream_reason = (f'rotate {self.rotate_angle:.1f}° sent, '
                               'waiting 0x40/0x43...')
        if self.stm32.is_rotate_reached or self.stm32.is_crane_done:
            src = ('0x40 rotate_reached' if self.stm32.is_rotate_reached
                   else '0x43 crane_done')
            print(f'✅ 收到 {src}, 对齐完成')
            self._enter_place()

    def _enter_place(self):
        """对齐完成 → 放置阶段, i=1"""
        self.stm32.is_rotate_reached = False
        self.stm32.is_crane_done = False
        self.phase = PHASE_PLACE
        self.i = 1
        self._switch_ring(1)
        self._stream_reason = 'place ring1: CC stream'
        print('➡️  开始放置: 环1, 发 SELECT_RING(1)')

    def step_place(self, result):
        """PLACE: 放置 i 号环 (升序), 流式发 CIRCLE_CENTRE, 等 crane_done"""
        slot_mm = self._detect_slots(result)
        stable = 1 if result.get('stable') else 0

        valid = [r for r in (1, 2, 3) if r in slot_mm]
        for rid in valid:
            rx, ry, _ = slot_mm[rid]
            self._send_circle_centre(rx, ry, rid, result.get('yaw_angle') or 0.0)
        # 目标环缺失 → 退回2号环坐标, 以目标环号发送 (与 task_manager 一致)
        if self.i not in valid:
            rx, ry = self._target_xy(slot_mm)
            if rx is not None:
                self._send_circle_centre(rx, ry, self.i, result.get('yaw_angle') or 0.0)
                self._stream_reason = (f'ring{self.i} 缺失, 退回2号环 '
                                       f'vis={valid} stable={stable}')
            else:
                self._stream_reason = f'waiting ring{self.i} visible...'
        else:
            self._stream_reason = (f'place ring{self.i}: CC '
                                   f'vis={valid} stable={stable}')

        tx, ty = self._target_xy(slot_mm)
        if tx is not None:
            self.last_mm = (tx, ty)

        if self.stm32.is_crane_done:
            self._on_place_done()

    def _on_place_done(self):
        """收到 crane_done: 环{i}放置完成 → i++; i>3 转 GRAB(i=3)"""
        self.stm32.is_crane_done = False
        self.place_count += 1
        print(f'✅ 环{self.i} 放置完成 (#{self.place_count})')

        self.i += 1
        if self.i > 3:
            # 三个环放完 → 抓回车上, 从环3开始 (放置时已 SELECT_RING(3), 不重发)
            self.i = 3
            self.phase = PHASE_GRAB
            self._switch_ring(self.i, send_select=False)
            self._stream_reason = f'grab ring{self.i}: RAWDATA stream'
            print(f'➡️  三环放完, 抓取回车: 环{self.i} (继续发 RAWDATA 坐标)')
            return

        self._switch_ring(self.i)
        self._stream_reason = f'place ring{self.i}: CC stream'
        print(f'➡️  放置环{self.i}: 发 SELECT_RING({self.i})')

    def step_grab(self, result):
        """GRAB: 抓取 i 号环回车上 (降序), 流式发 RAWDATA, 等 crane_done"""
        slot_mm = self._detect_slots(result)

        if self.i in slot_mm:
            x, y, z = slot_mm[self.i]
            self._send_rawdata(x, y, z)
            self.last_mm = (x, y)
            self._stream_reason = (f'grab ring{self.i}: RAWDATA '
                                   f'({x:.0f},{y:.0f},{z:.0f})mm')
        else:
            # 抓取阶段不退回其他环坐标, 防止抓错
            self._stream_reason = f'waiting ring{self.i} visible...'

        if self.stm32.is_crane_done:
            self._on_grab_done()

    def _on_grab_done(self):
        """收到 crane_done: 环{i}抓回完成 → i-- 并发 SELECT_RING(i); i<1 结束"""
        self.stm32.is_crane_done = False
        self.grab_count += 1
        print(f'✅ 环{self.i} 抓取回车完成 (#{self.grab_count})')

        self.i -= 1
        if self.i < 1:
            self.phase = PHASE_DONE
            self._stream_reason = 'all rings done'
            print('🎉 三个环放置 + 抓取回车全部完成')
            return

        self._switch_ring(self.i)
        self._stream_reason = f'grab ring{self.i}: RAWDATA stream'
        print(f'➡️  抓取环{self.i}: 发 SELECT_RING({self.i})')

    def _switch_ring(self, ring, send_select=True):
        """切换目标环: 重置稳定/跟踪状态, 可选发 SELECT_RING"""
        self.target_ring = ring
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.slot_tracker.reset()
        if send_select:
            self._send_select_ring(ring)

    def restart(self):
        """重新开始: 回对齐阶段"""
        self.phase = PHASE_ALIGN
        self.i = 1
        self.target_ring = 2
        self.rotate_sent = False
        self.rotate_angle = 0.0
        self.place_count = 0
        self.grab_count = 0
        self.stm32.is_crane_done = False
        self.stm32.is_rotate_reached = False
        self.detector.reset_stability()
        self.slot_tracker.reset()
        self._stream_reason = 'restart: align ring2'
        print('🔄 重新开始: 对齐2号环')

    def _force_step(self):
        """c/空格/f: 模拟当前阶段等待的事件, 强制推进 (调试用)"""
        if self.phase == PHASE_ALIGN:
            if self.rotate_sent:
                print('🔧 模拟收到旋转完成 (0x40/0x43)')
                self._pub_rx('rotate done [按键模拟]')
            else:
                print('🔧 跳过旋转对齐')
            self._enter_place()
        elif self.phase == PHASE_PLACE:
            print('🔧 模拟收到 crane_done (放置完成)')
            self._pub_rx('crane_done (0x43) [按键模拟]')
            self._on_place_done()
        elif self.phase == PHASE_GRAB:
            print('🔧 模拟收到 crane_done (抓取完成)')
            self._pub_rx('crane_done (0x43) [按键模拟]')
            self._on_grab_done()
        else:
            print('⚠️  已全部完成, 按 r 重新开始')

    # ---------------- 绘制 ----------------

    def draw(self, frame, result):
        display = frame.copy()
        self.detector.draw_overlay(display, result)

        cv2.putText(display,
                    f'[{self.phase.upper()}] i={self.i}/3 '
                    f'placed={self.place_count} grabbed={self.grab_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    SLOT_COLORS.get(self.i, (255, 255, 255)), 2)

        if self._stream_reason:
            cv2.putText(display, self._stream_reason, (10, 46),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if self.last_mm is not None:
            cv2.putText(display,
                        f'ring{self.target_ring}=('
                        f'{self.last_mm[0]:.1f},{self.last_mm[1]:.1f})mm',
                        (10, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display,
                    f'{ser} CC={self.cc_count} RAW={self.raw_count}',
                    (self.width - 280, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print('✅ 流程: 对齐2号环+旋转(0x61) → 升序放置1/2/3 (0x31流+0x42)')
        print('        → 降序抓回车3/2/1 (RAWDATA 0x33流+0x42) → 结束')
        print('按 q 退出, c/空格/f 强制推进, r 重新开始')
        print('-' * 60)

        self._stream_reason = 'align ring2'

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

            result = self.detector.process_frame(frame)
            if self.phase == PHASE_ALIGN:
                self.step_align(result)
            elif self.phase == PHASE_PLACE:
                self.step_place(result)
            elif self.phase == PHASE_GRAB:
                self.step_grab(result)
            # PHASE_DONE: 不动作, 等按键/退出

            display = self.draw(frame, result)
            cv2.imshow('Ring Place + Grab (SELECT_RING + CC/RAWDATA)', display)

            key = cv2.waitKey(1) & 0xFF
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
            elif key in (ord('c'), ord(' '), ord('f')):
                self._force_step()

        self.cap.release()
        cv2.destroyAllWindows()
        self.stm32.disconnect()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])

    ros_pub = None
    if (not args.no_ros) and (args.ros or ros_available()):
        try:
            ros_pub = RosSerialTxPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e} (忽略, 继续运行)')
            ros_pub = None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')

    try:
        RingPlaceTuner(args, ros_pub=ros_pub).run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
