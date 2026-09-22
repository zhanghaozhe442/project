#!/usr/bin/env python3
"""
微调 + 抓取 合并状态机 (turntable_tune + turntable2 合并版)

物块识别: YOLO (best.onnx, agv_vision/yolo_detector.py) 替代原 HSV 识别

两段状态机靠 crane_done(0x43) 连接:

  1) WAIT    : 等转盘由动到静 settle, 且当前目标色物块可见
  2) TUNE    : 微调阶段 (车在动, 无法判断转盘动没动)
               持续发送目标色 RAWDATA(0x33) 坐标, 动也一直发;
               目标 (x,y) 进入预设死区 (--target-xy, 默认 -2 -50 mm,
               容差 --deadzone) 并连续确认 --dz-frames 帧后进入抓取
  3) SETTLE  : 抓取阶段 (微调完成车已停, 可以判断转盘动静)
               等转盘由动到静 settle 后, 按 颜色->环位 映射
               连发 SELECT_RING(0x42) xN 次 (防丢包), 进 CRANE_WAIT
  4) CRANE_WAIT : 等 crane_done(0x43)。收到后推进下一个目标色, 并检查
               新目标是否还在原预设像素点(死区)内:
                 - 不在 -> 回 TUNE 一直发坐标, 直到回到死区再抓取
                 - 在   -> 直接继续抓取, 立即再发 SELECT_RING
               顺序里所有颜色抓完 -> DONE
  5) DONE    : 一轮结束, 按 n 开始下一轮 (同一顺序)

手动模式 (不指定 --order):
  WAIT -> TUNE 持续发 RAWDATA (全部可见物块或 --only-target),
  g 手动抓取 (crane_execute), r 重置等下一轮停稳。

用法:
  python merge_turntable.py                     # 手动模式, 摄像头自动
  python merge_turntable.py --order "3 1 2"     # 自动: 按 蓝->红->黄 顺序各抓一块
  python merge_turntable.py 3 /dev/ttyUSB0 --order "2 4"

常用选项:
  --res 320|640      分辨率 (默认320, 自动选对应相机内参)
  --model PATH       YOLO onnx 模型路径 (默认项目根目录 best.onnx)
  --conf 0.25        YOLO 置信度阈值
  --iou 0.45         YOLO NMS IoU 阈值
  --min-area N       物块检测框等效面积过滤 (默认: 320=200, 640=800)
  --order "3 1 2"    自动抓取顺序 (颜色编号 1-6)
  --task "123+321"   任务码, 决定 颜色->环位 映射 (默认 123+321)
  --target-xy "-2 -50"  预设抓取点 (mm, 相机主点为原点)
  --deadzone 10      死区容差 (mm)
  --dz-frames 5      目标需连续停留在死区内的帧数才触发抓取
  --force-settle 2.0 从未观察到转盘运动时的兜底settle秒数
  --ros / --no-ros   启用/禁用ROS2串口收发记录话题

按键:
  1-6  切换目标颜色 (手动模式)   r  重置回 WAIT
  空格 强制跳过 WAIT 进 TUNE     g  手动抓取 (仅手动模式)
  n    开始下一轮 (自动模式)     c  串口未连接时模拟 crane_done
  s 截图   q 退出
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

from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.material_detector import COLOR_NAMES
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol

from material_serial import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)

# 相机内参预设 (与 task_manager_node / material_serial 保持一致)
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

COLOR_BGR = {
    1: (0, 0, 255),
    2: (0, 255, 255),
    3: (255, 0, 0),
    4: (0, 255, 0),
    5: (50, 50, 50),
    6: (255, 200, 0),
}

# 颜色编号 -> 目标环位 (123 对应 321): 1红->3, 2黄->2, 3蓝->1
COLOR_TO_RING = {1: 3, 4: 2, 3: 1}

# 停稳/继续抓取时 SELECT_RING 连发帧数 (防丢包)
SELECT_RING_REPEAT = 10

ROI_RATIO = 3 / 5          # 保留画面上方 3/5

SERIAL_RESCAN_INTERVAL = 2.0  # 串口未连接时自动重连的扫描间隔 (秒)

# 阶段名
PHASE_WAIT = 'wait_turntable'   # 等转盘停稳 (及目标色可见)
PHASE_TUNE = 'tune'             # 微调: 持续发 RAWDATA, 动也一直发
PHASE_SETTLE = 'settle'         # 到位后等转盘由动到静 -> 发 SELECT_RING
PHASE_CRANE = 'crane_wait'      # 已发 SELECT_RING, 等 crane_done
PHASE_GRAB = 'grab'             # (手动模式) 等 crane_done 确认抓取完成
PHASE_DONE = 'round_done'       # 一轮完成, 等 n 开始下一轮

# 状态机阶段 -> 画面上状态文字颜色 (BGR)
PHASE_COLORS = {
    PHASE_WAIT: (0, 200, 255),
    PHASE_TUNE: (0, 255, 0),
    PHASE_SETTLE: (255, 255, 0),
    PHASE_CRANE: (255, 0, 255),
    PHASE_GRAB: (0, 165, 255),
    PHASE_DONE: (0, 255, 0),
}


def parse_args(argv):
    p = argparse.ArgumentParser(description='微调+抓取合并状态机')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 640), default=320)
    p.add_argument('--model', default=os.path.join(PROJECT_DIR, 'best.onnx'),
                   help='YOLO onnx 模型路径 (默认项目根目录 best.onnx)')
    p.add_argument('--conf', type=float, default=0.55,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--min-area', type=int, default=None,
                   help='物块检测框等效面积过滤 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true',
                   help='只发送目标颜色物料坐标 (手动模式)')
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='转盘停稳检测ROI "x y w h" (默认画面上方3/5)')
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--task', default=None,
                   help='任务码, 决定 颜色->环位 映射, 如 "123+321" 或 '
                        '"452+321+254+312" (前一组颜色, 后一组环位)')
    p.add_argument('--target-xy', type=float, nargs=2, default=[-2.0, -50.0],
                   metavar=('X', 'Y'),
                   help='预设抓取点 mm (默认 -2 -50, 相机主点为原点)')
    p.add_argument('--deadzone', type=float, default=10.0,
                   help='死区容差 mm (默认10)')
    p.add_argument('--dz-frames', type=int, default=5,
                   help='目标连续停留在死区内多少帧才触发抓取 (默认5)')
    p.add_argument('--force-settle', type=float, default=2.0,
                   help='从未观察到转盘运动时的兜底settle秒数 (默认2.0)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/turntable_tune/serial_log',
                   help='ROS2话题名 (默认 /turntable_tune/serial_log)')
    args = p.parse_args(argv)
    if args.color is not None:
        args.color_opt = args.color
    if args.color_opt not in COLOR_NAMES:
        print(f'⚠️  无效颜色编号: {args.color_opt}, 使用 1(red)')
        args.color_opt = 1
    if args.min_area is None:
        args.min_area = 200 if args.res == 320 else 800
    args.order = parse_order(args.order)
    args.task_map = parse_task(args.task)
    return args


def parse_order(order_str):
    """解析 "--order 3 1 2" 为颜色编号列表, 非法输入返回 None"""
    if not order_str:
        return None
    parts = [s for s in str(order_str).replace(',', ' ').split() if s]
    colors = []
    for s in parts:
        if not s.isdigit():
            print(f'⚠️  --order 含非数字: "{s}", 忽略自动顺序')
            return None
        c = int(s)
        if c not in COLOR_NAMES:
            print(f'⚠️  无效颜色编号 {c}, 忽略自动顺序')
            return None
        colors.append(c)
    if not colors:
        return None
    print(f'✅ 自动抓取顺序: '
          f'{" -> ".join(f"{COLOR_NAMES[c]}({c})" for c in colors)}')
    return colors


def parse_task(task_str):
    """解析 --task 任务码为 {颜色编号: 环位} 映射

    支持 "123+321" (2组) 或 "452+321+254+312" (4组, 同二维码格式):
    每组三位数字, 颜色组在前、环位组在后。颜色 1-6, 环位 1-3。
    非法输入返回 None。
    """
    if not task_str:
        return None
    cleaned = ''.join(c for c in str(task_str) if c.isdigit() or c == '+')
    parts = [p for p in cleaned.split('+') if p]
    if len(parts) == 2:
        pairs = [(parts[0], parts[1])]
    elif len(parts) == 4:
        pairs = [(parts[0], parts[1]), (parts[2], parts[3])]
    else:
        print(f'⚠️  --task 格式错误: "{task_str}" (需2组或4组数字)')
        return None

    mapping = {}
    for colors, rings in pairs:
        for c, r in zip(colors[:3], rings[:3]):
            ci, ri = int(c), int(r)
            if ci in COLOR_NAMES and 1 <= ri <= 3:
                mapping.setdefault(ci, ri)
            else:
                print(f'⚠️  --task 忽略无效项: 颜色{ci} 环位{ri}')
    if not mapping:
        print(f'⚠️  --task 未解析出有效映射: "{task_str}"')
        return None
    print('✅ 任务映射 (颜色->环位): '
          + ', '.join(f'{COLOR_NAMES[c]}({c})->{r}'
                      for c, r in mapping.items()))
    return mapping


def ros_available():
    """检测当前 shell 是否已 source ROS2 环境 (rclpy 可导入)"""
    if not os.environ.get('ROS_DISTRO'):
        return False
    try:
        import rclpy  # noqa: F401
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

    默认话题: /turntable_tune/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (RAWDATA坐标 / SELECT_RING / CRANE_EXECUTE)
      RX ...  STM32→上位机 (car_reached / rotate_reached / crane_done)
    """

    def __init__(self, topic='/turntable_tune/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'merge_turntable_serial_log_{os.getpid()}')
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


class MergeTurntable:
    """微调(RAWDATA流) + 抓取(停稳SELECT_RING) 合并状态机"""

    def __init__(self, args, ros_pub=None):
        self.args = args
        self.camera_index = args.camera
        self.port = args.port or ''
        self.target_color = args.color_opt
        self.order = args.order              # None=手动, list=自动顺序
        self.order_idx = 0
        self.round_no = 1
        self.color_to_ring = args.task_map or COLOR_TO_RING

        # 预设抓取点 / 死区
        self.target_xy = tuple(args.target_xy)   # (-2, -50) mm
        self.deadzone = args.deadzone
        self.dz_frames_required = max(1, args.dz_frames)

        # 摄像头 + 分辨率
        self.cap, self.cam_idx = open_camera(self.camera_index)
        if self.cap is None:
            raise SystemExit(
                f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
            )
        self.width, self.height = set_camera_resolution(
            self.cap, args.res, int(args.res * 0.75)
        )

        # 上 3/5 ROI (检测 + 转盘停稳统计都用同一区域)
        self.roi_h = int(self.height * ROI_RATIO)
        self.detect_roi = [0, 0, self.width, self.roi_h]

        # 像素->mm (按分辨率选内参)
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], material_diameter_mm=50.0,
        )

        self.detector = YoloDetector(
            model_path=args.model,
            conf=args.conf,
            iou=args.iou,
            center_x=self.converter.cx,
            center_y=self.converter.cy,
            roi=self.detect_roi,
            min_area=args.min_area,
        )
        print(f'✅ YOLO 模型已加载: {args.model} '
              f'(conf={args.conf}, iou={args.iou})')

        # 转盘停稳检测器 (默认统计上3/5区域)
        self.tt = TurntableMonitor(config={
            'stable_frames_required': 10,
            'settle_delay': 0.3,
            'force_settle_timeout': args.force_settle,
            'roi': list(args.roi) if args.roi else self.detect_roi,
        })

        # ---- 串口: 手动指定优先; 未指定 / 打开失败时自动搜索 ----
        self.stm32 = None
        tried = []

        def _try_open(port):
            proto = STM32Protocol(port=port, baud=115200)
            if proto.connect():
                return proto
            return None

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
                print('⚠️  未连接串口 (自动模式可用 c 键模拟 crane_done 调试)')

        # 状态
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self.last_mm = None
        self.last_dist = 0.0
        self.send_count = 0
        self.select_count = 0
        self.grab_count = 0
        self.start_time = time.time()
        self._stream_reason = ''
        self._cur_target_color = self.target_color
        self._last_serial_scan = 0.0
        self._dz_count = 0              # 目标连续处于死区内的帧数
        self._last_select_ring = None   # 最近一次发的环位 (显示用)

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     self._cur_target_color = self.order[self.order_idx]

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        self.stm32.on_car_reached = lambda: self._on_serial_feedback(
            'car_reached', 0x39, '车体移动到位')
        self.stm32.on_rotate_reached = lambda: self._on_serial_feedback(
            'rotate_reached', 0x40, '旋转到位')
        self.stm32.on_crane_done = lambda: self._on_serial_feedback(
            'crane_done', 0x43, '塔吊动作完成')

    def _on_serial_feedback(self, name, code, detail):
        text = f'{name} (0x{code:02X}) {detail}'
        print(f'📥 收到下位机反馈: {text}')
        self._pub_rx(text)

    def _auto_reconnect_serial(self):
        if self.stm32.is_connected:
            return
        now = time.time()
        if now - self._last_serial_scan < SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan = now

        candidates = usb_serial_devices()
        if not candidates:
            candidates = ['/dev/ttyUSB0', '/dev/ttyUSB1',
                          '/dev/ttyACM0', '/dev/ttyACM1']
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
        pub = getattr(self, 'ros_pub', None)
        if pub is None:
            return
        status = 'SENT' if ok else 'SKIP(serial off)'
        pub.publish(f'TX {cmd} {detail} -> {status}')

    def _pub_rx(self, text):
        pub = getattr(self, 'ros_pub', None)
        if pub is None:
            return
        pub.publish(f'RX {text}')

    # ---------------- 发送 ----------------

    def _send_rawdata(self, x, y, z):
        """发送 RAWDATA(0x33) 三维坐标帧"""
        x_i, y_i, z_i = clamp_int16(x), clamp_int16(y), clamp_int16(z)
        ok = False
        if self.stm32.is_connected:
            self.stm32.rawdata_send(x_i, y_i, z_i)
            self.send_count += 1
            ok = True
        self._pub_tx('RAWDATA', f'x={x_i} y={y_i} z={z_i}mm (0x33)', ok)

    def _send_select_ring(self, ring_pos):
        """发送 SELECT_RING(0x42) 选环指令"""
        ok = False
        if self.stm32.is_connected:
            self.stm32.select_ring(ring_pos)
            self.select_count += 1
            ok = True
        print(f'📤 SELECT_RING (0x42) ring={ring_pos} '
              f'{"SENT" if ok else "SKIP(serial off)"}')
        self._pub_tx('SELECT_RING', f'ring={ring_pos} (0x42)', ok)

    def _send_select_ring_repeat(self, ring_pos):
        """连发 SELECT_RING_REPEAT 次 (防丢包)"""
        for _ in range(SELECT_RING_REPEAT):
            self._send_select_ring(ring_pos)
        self._last_select_ring = ring_pos

    def _ring_for_color(self, color_id):
        ring = self.color_to_ring.get(color_id)
        if ring is None:
            print(f'⚠️  颜色 {color_id} 无环位映射 '
                  f'(color_to_ring={self.color_to_ring}), 不发 SELECT_RING')
        return ring

    # ---------------- 视觉 ----------------

    def _mat_xyz(self, mat):
        """检测框 -> (x,y,z)mm, 无有效框返回 None"""
        if mat is None or mat.get('box') is None:
            return None
        return self.detector.box_width_to_mm(mat['box'], self.converter)

    def _find_color(self, frame, color_id):
        if color_id not in COLOR_NAMES:
            return None
        return self.detector.find_target(frame, color_id)

    def _in_deadzone(self, x, y):
        """目标 (x,y)mm 是否在预设抓取点死区内"""
        tx, ty = self.target_xy
        return (abs(x - tx) <= self.deadzone
                and abs(y - ty) <= self.deadzone)

    def _target_xyz(self, frame):
        """当前目标色的 (x,y,z)mm, 不可见返回 None"""
        mat = self._find_color(frame, self._cur_target_color)
        if mat is None:
            return None
        return self._mat_xyz(mat)

    # ---------------- 各阶段 ----------------

    def step_wait(self, frame):
        """WAIT: 等转盘由动到静 settle -> 进 TUNE"""
        stopped = self.tt.update(frame)
        if not stopped:
            self._stream_reason = 'turntable still moving...'
            return

        self.settled = True

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     color = self._cur_target_color
        #     if self._find_color(frame, color) is None:
        #         self._stream_reason = (
        #             f'settled, waiting {COLOR_NAMES[color]}({color}) visible...'
        #         )
        #         return
        #     print(f'✅ 转盘停稳且 {COLOR_NAMES[color]}({color}) 可见, '
        #           f'进入微调 (持续 RAWDATA)')
        # else:
        print('✅ 转盘已停稳, 进入微调 (持续 RAWDATA)')

        self.stm32.is_crane_done = False
        self._dz_count = 0
        self.phase = PHASE_TUNE

    def step_tune(self, frame):
        """TUNE: 微调阶段, 持续发 RAWDATA, 任意物料进死区即自动抓取

        不分顺序: 不指定目标色/抓取顺序, 画面中任一物料 (x,y) 连续
        dz_frames 帧处于预设死区 -> 进 SETTLE 抓取 (取离预设点最近者)。
        """
        # 微调期间车在动, 转盘检测结果不可信, 只更新显示不参与判断
        self.tt.update(frame)

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     color = self._cur_target_color
        #     mat = self._find_color(frame, color)
        #     mats = [mat] if mat is not None else []
        # else:
        #     mats = self.detector.detect_all(frame)
        #     if self.args.only_target:
        #         mats = [m for m in mats
        #                 if m['color_id'] == self.target_color]

        mats = self.detector.detect_all(frame)
        if self.args.only_target:
            mats = [m for m in mats
                    if m['color_id'] == self.target_color]

        # 不分顺序: 选离预设抓取点最近的物料作为当前目标, 只发它的坐标
        best = None
        best_xyz = None
        best_d = None
        for m in mats:
            xyz = self._mat_xyz(m)
            if xyz is None:
                continue
            d = xyz[0] ** 2 + xyz[1] ** 2
            if best_d is None or d < best_d:
                best = m
                best_xyz = xyz
                best_d = d

        if best is None:
            if self._dz_count:
                print(f'↺ 目标丢失/离开死区, 重新计数 '
                      f'(last={self.last_mm})')
            self._dz_count = 0
            tx, ty = self.target_xy
            self._stream_reason = (
                f'tuning... goal=({tx:.0f},{ty:.0f})mm '
                '(waiting material)'
            )
            return

        x, y, z = best_xyz
        self._send_rawdata(x, y, z)
        self.last_mm = best_xyz
        self.last_dist = (x ** 2 + y ** 2) ** 0.5
        self._cur_target_color = best['color_id']

        # TUNE -> SETTLE: 收到下位机 crane_done(0x43) 即认为目标已就位
        if self.stm32.is_crane_done:
            self.stm32.is_crane_done = False
            print(f'📥 收到 crane_done, 目标就位 ({x:.0f},{y:.0f})mm, '
                  f'进入 SETTLE')
            self._enter_settle()
        else:
            tx, ty = self.target_xy
            self._stream_reason = (
                f'tuning... target=({x:.0f},{y:.0f})mm '
                f'goal=({tx:.0f},{ty:.0f})mm, waiting crane_done'
            )

        # ---- 原死区判定 (已停用) ----
        # if self._in_deadzone(x, y):
        #     self._dz_count += 1
        #     self._stream_reason = (
        #         f'in deadzone ({x:.0f},{y:.0f})mm '
        #         f'{self._dz_count}/{self.dz_frames_required}'
        #     )
        #     if self._dz_count >= self.dz_frames_required:
        #         self._enter_settle()
        # else:
        #     if self._dz_count:
        #         print(f'↺ 目标离开死区, 重新计数 '
        #               f'(last={self.last_mm})')
        #     self._dz_count = 0
        #     tx, ty = self.target_xy
        #     self._stream_reason = (
        #         f'tuning... target=({x:.0f},{y:.0f})mm '
        #         f'goal=({tx:.0f},{ty:.0f})mm'
        #     )

    def _enter_settle(self):
        """收到 crane_done 就位 -> 抓取阶段: 重置转盘检测, 等由动到静后发 SELECT_RING"""
        print('🎯 收到 crane_done 目标已就位, '
              '等转盘由动到静后发 SELECT_RING')
        self.tt.reset()
        self.settled = False
        self._force_settle = False
        self._dz_count = 0
        self.phase = PHASE_SETTLE
        self._stream_reason = 'at target, waiting turntable settle...'

    def step_settle(self, frame):
        """SETTLE: 微调完成车已停, 等转盘由动到静 -> 连发 SELECT_RING"""
        stopped = self.tt.update(frame)
        if not stopped:
            self._stream_reason = 'at target, turntable still moving...'
            return

        self.settled = True
        color = self._cur_target_color

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     if self._find_color(frame, color) is None:
        #         self._stream_reason = (
        #             f'settled, waiting {COLOR_NAMES[color]}({color}) visible...'
        #         )
        #         return
        #     ring = self._ring_for_color(color)
        #     if ring is None:
        #         return
        #     self._send_select_ring_repeat(ring)
        #     print(f'✅ 转盘停稳 -> SELECT_RING ring={ring} '
        #           f'x{SELECT_RING_REPEAT} ({COLOR_NAMES[color]}({color}))')
        # else:
        #     # 手动模式: 对画面中每种可见颜色各发一次
        #     rings = []
        #     for m in self.detector.detect_all(frame):
        #         c = m.get('color_id')
        #         if self.args.only_target and c != self.target_color:
        #             continue
        #         ring = self.color_to_ring.get(c)
        #         if ring is not None and ring not in rings:
        #             rings.append(ring)
        #     if not rings:
        #         self._stream_reason = 'settled, no material visible...'
        #         return
        #     for ring in rings:
        #         self._send_select_ring_repeat(ring)
        #     print(f'✅ 转盘停稳 -> SELECT_RING {rings} x{SELECT_RING_REPEAT}')

        if self._find_color(frame, color) is None:
            self._stream_reason = (
                f'settled, waiting {COLOR_NAMES[color]}({color}) visible...'
            )
            return
        ring = self._ring_for_color(color)
        if ring is None:
            return
        self._send_select_ring_repeat(ring)
        print(f'✅ 转盘停稳 -> SELECT_RING ring={ring} '
              f'x{SELECT_RING_REPEAT} ({COLOR_NAMES[color]}({color}))')

        self.stm32.is_crane_done = False
        self.phase = PHASE_CRANE
        self._stream_reason = 'select_ring sent, waiting crane_done...'

    def step_crane(self, frame):
        """CRANE_WAIT: 等 crane_done -> 复位回 WAIT 等下一轮"""
        if not self.stm32.is_crane_done:
            return
        self._on_crane_done(frame)

    def step_grab(self, frame):
        """GRAB(手动模式): 等 crane_done -> 复位回 WAIT"""
        if not self.stm32.is_crane_done:
            self._stream_reason = 'waiting crane_done...'
            return
        self._on_crane_done(frame)

    def _on_crane_done(self, frame):
        """收到 crane_done: 抓取完成, 复位等转盘下一轮停稳 (不分顺序)"""
        self.stm32.is_crane_done = False
        self.grab_count += 1

        grabbed = self._cur_target_color
        print(f'🤏 抓取完成 #{self.grab_count}: '
              f'{COLOR_NAMES.get(grabbed, "?")}({grabbed}), '
              f'复位等待转盘下一轮停稳')
        self.tt.reset()
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self._dz_count = 0
        self._stream_reason = 'crane_done -> reset, waiting stop...'

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is None:
        #     print(f'🤏 抓取完成 #{self.grab_count}, 复位等待转盘下一轮停稳')
        #     self.tt.reset()
        #     self.phase = PHASE_WAIT
        #     self.settled = False
        #     self._force_settle = False
        #     self._stream_reason = 'crane_done -> reset, waiting stop...'
        #     return
        #
        # grabbed = self._cur_target_color
        # print(f'🤏 抓取完成 #{self.grab_count}: '
        #       f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')
        #
        # self.order_idx += 1
        # if self.order_idx >= len(self.order):
        #     self._stream_reason = f'round {self.round_no} complete'
        #     print(f'🎉 第 {self.round_no} 轮抓取完成, 按 n 开始下一轮')
        #     self.phase = PHASE_DONE
        #     self.settled = False
        #     return
        #
        # self._cur_target_color = self.order[self.order_idx]
        # color = self._cur_target_color
        # print(f'➡️  下一目标: {COLOR_NAMES[color]}({color})')
        #
        # # 检查新目标是否还在原预设抓取点 (死区) 内
        # xyz = self._target_xyz(frame)
        # if xyz is not None and self._in_deadzone(xyz[0], xyz[1]):
        #     ring = self._ring_for_color(color)
        #     if ring is not None:
        #         print(f'✅ {COLOR_NAMES[color]}({color}) 仍在预设点 '
        #               f'({xyz[0]:.0f},{xyz[1]:.0f})mm, 直接继续抓取')
        #         self._send_select_ring_repeat(ring)
        #         self.stm32.is_crane_done = False
        #         self.phase = PHASE_CRANE
        #         self._stream_reason = (
        #             'target still at preset point -> SELECT_RING, '
        #             'waiting crane_done...')
        #         return
        #
        # # 目标不在预设点: 回微调, 一直发坐标直到回到死区
        # if xyz is None:
        #     print(f'⚠️  {COLOR_NAMES[color]}({color}) 不可见, '
        #           f'回微调持续发坐标')
        # else:
        #     tx, ty = self.target_xy
        #     print(f'⚠️  {COLOR_NAMES[color]}({color}) 偏离预设点 '
        #           f'({xyz[0]:.0f},{xyz[1]:.0f})mm '
        #           f'(goal {tx:.0f},{ty:.0f}), 回微调持续发坐标')
        # self._dz_count = 0
        # self.phase = PHASE_TUNE
        # self._stream_reason = 'crane_done -> re-tune (streaming RAWDATA)...'

    def _do_grab(self, connected):
        """手动模式: 发 crane_execute(1) 抓取指令并进入 GRAB 状态"""
        self.stm32.is_car_reached = False
        self.stm32.is_crane_done = False
        if connected:
            print(f'🔄 发送塔吊抓取 (crane_execute 1), 原因: {self._stream_reason}')
            self.stm32.crane_execute(1)
        else:
            print(f'⚠️  串口未连接, 跳过 crane_execute(1) '
                  f'(原因: {self._stream_reason})')
        self.phase = PHASE_GRAB
        self._stream_reason = 'grab sent, waiting crane_done'
        self._pub_tx('CRANE_EXECUTE', 'action=1 (0x44)', connected)

    # ---------------- 绘制 ----------------

    def draw(self, frame):
        display = frame.copy()

        mats = self.detector.detect_all(frame)
        if mats:
            # ---- 原按顺序逻辑 (已停用) ----
            # highlight = None
            # if self.order is not None:
            #     highlight = self._cur_target_color
            # elif not self.args.only_target:
            #     highlight = self.target_color
            highlight = self._cur_target_color
            self.detector.draw_overlay(display, mats, highlight)

        text = f'STATE: {self.phase}'
        state_color = PHASE_COLORS.get(self.phase, (255, 255, 255))
        cv2.putText(display, text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(display, text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, state_color, 2)
        return display

    # ---------------- 主循环 ----------------

    def reset_wait(self):
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self._dz_count = 0
        self._stream_reason = 'waiting turntable stop...'
        self.tt.reset()
        print('↺ 已重置, 回到 wait_turntable (等待转盘重新停稳)')

    # ---- 原按顺序逻辑 (已停用) ----
    # def start_next_round(self):
    #     self.order_idx = 0
    #     self.round_no += 1
    #     self._cur_target_color = self.order[0]
    #     self.tt.reset()
    #     self.phase = PHASE_WAIT
    #     self.settled = False
    #     self._force_settle = False
    #     self._dz_count = 0
    #     self._stream_reason = f'round {self.round_no} start, waiting stop...'
    #     print(f'🔄 开始第 {self.round_no} 轮: '
    #           f'{" -> ".join(f"{COLOR_NAMES[c]}({c})" for c in self.order)}')

    def run(self):
        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     mode_desc = ('自动顺序: ' + ' -> '.join(
        #         f'{COLOR_NAMES[c]}({c})' for c in self.order))
        # else:
        #     mode_desc = (f'手动模式, 目标色: '
        #                  f'{COLOR_NAMES[self.target_color]}'
        #                  f'({self.target_color})')
        mode_desc = (f'自动抓取(不分顺序), 目标色: '
                     f'{COLOR_NAMES[self.target_color]}'
                     f'({self.target_color})')
        tx, ty = self.target_xy
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ ROI: 上方 {self.roi_h}px (3/5), {mode_desc}')
        print(f'✅ 坐标原点: 相机主点 '
              f'({self.converter.cx:.1f},{self.converter.cy:.1f})px')
        print(f'✅ 预设抓取点: ({tx:.0f},{ty:.0f})mm '
              f'死区±{self.deadzone:.0f}mm '
              f'连续{self.dz_frames_required}帧触发抓取')
        print('流程: WAIT -> TUNE(RAWDATA流) -> 物料进死区 -> SETTLE -> '
              'SELECT_RING -> crane_done -> 复位循环, 按 q 退出')
        print('-' * 60)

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

            if self.phase == PHASE_WAIT:
                self.step_wait(frame)
            elif self.phase == PHASE_TUNE:
                self.step_tune(frame)
            elif self.phase == PHASE_SETTLE:
                self.step_settle(frame)
            elif self.phase == PHASE_CRANE:
                self.step_crane(frame)
            elif self.phase == PHASE_GRAB:
                self.step_grab(frame)
            # PHASE_DONE: 不动作, 等按键

            display = self.draw(frame)
            cv2.imshow('Merge Turntable: TUNE -> GRAB', display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(
                    SCRIPT_DIR,
                    f'tt_snapshot_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif key == ord('r'):
                # ---- 原按顺序逻辑 (已停用) ----
                # if self.phase == PHASE_DONE and self.order is not None:
                #     self.start_next_round()
                # else:
                self.reset_wait()
            elif key == ord(' '):
                if self.phase == PHASE_WAIT:
                    self.settled = True
                    self._force_settle = True
                    self.stm32.is_crane_done = False
                    self._dz_count = 0
                    self.phase = PHASE_TUNE
                    print('→ 强制跳过 WAIT, 直接进入微调 (持续 RAWDATA)')
            elif key == ord('g'):
                connected = self.stm32.is_connected
                # ---- 原按顺序逻辑 (已停用) ----
                # if self.order is not None:
                #     if self.phase in (PHASE_TUNE, PHASE_SETTLE,
                #                       PHASE_CRANE):
                #         if connected:
                #             print('ℹ️  自动模式由下位机自行抓取, '
                #                   '等待其回传 crane_done...')
                #         else:
                #             print('🔧 模拟本块抓取完成 (串口未连接, '
                #                   '同 c 键: 置位 crane_done)')
                #             self.stm32.is_crane_done = True
                #     elif self.phase == PHASE_WAIT:
                #         print('⚠️  尚未进入微调, 无法抓取 (先等转盘停稳)')
                if self.phase == PHASE_TUNE:
                    self._do_grab(connected)
                elif self.phase == PHASE_GRAB:
                    print('⏳ 已在等待 crane_done (未连串口按 c 模拟)')
                else:
                    print('⚠️  尚未进入微调, 无法抓取 (先等转盘停稳)')
            # ---- 原按顺序逻辑 (已停用): 按 n 开始下一轮 ----
            # elif key == ord('n') and self.order is not None:
            #     self.start_next_round()
            elif key == ord('c') and not self.stm32.is_connected:
                if self.phase in (PHASE_GRAB, PHASE_CRANE):
                    print('🔧 模拟收到 crane_done (串口未连接)')
                    self._pub_rx('crane_done (0x43) [c键模拟, 串口未连接]')
                    self.stm32.is_crane_done = True
            elif ord('1') <= key <= ord('6'):
                self.target_color = key - ord('0')
                print(f'🎯 切换目标颜色: '
                      f'{COLOR_NAMES[self.target_color]}'
                      f'({self.target_color})')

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
            ros_pub = RosSerialTxPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e} (忽略, 继续运行)')
            ros_pub = None
    else:
        if args.ros:
            print('⚠️  未检测到 ROS2 环境, 无法发布话题。')
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')

    try:
        tuner = MergeTurntable(args, ros_pub=ros_pub)
        tuner.run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
