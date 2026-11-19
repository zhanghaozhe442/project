#!/usr/bin/env python3
"""
微调 + 抓取 闭环顺序版 (seq) 循环状态机 (merge_turntable.py 的闭环版)

物块识别: YOLO (best.onnx, agv_vision/yolo_detector.py)

YOLO 只处理固定 ROI 区域，不做圆检测。

闭环流程 (--seq "1 2 3+321"):
  按任务顺序逐个抓取, 只发送当前目标物(同色中取最下方), 不发送其它物块:
  1) WAIT    : 等转盘由动到静连续稳定3帧且当前目标色可见 -> 进 TUNE
  2) TUNE    : 持续发当前目标物 RAWDATA(0x33) 微调; 目标 (x,y) 连续
               dz_frames 帧落在死区 (--target-xy ± --deadzone) 内 -> 进 SETTLE
  3) SETTLE  : 车已停, 继续发坐标; 0x42已停用 -> 进入 CRANE_WAIT
  4) CRANE_WAIT : 继续每帧发 RAWDATA, 等 crane_done(0x43) 抓取完成
       当前目标成功发送0x33后，TUNE/SETTLE/CRANE_WAIT收到0x43推进一个目标；
       回调和轮询共用消费入口，WAIT/DONE忽略反馈，完成数不超过目标数。
       一次抓取连发的多帧0x43在3s内只推进一次
  5) 第 i 个抓完后:
       - 未抓完: 按任务顺序回 WAIT, 等转盘停稳后再进 TUNE 抓下一个目标色
       - 已抓完: 进 DONE 结束

  --seq 格式: "颜色序列+车上槽位序列", 例:
    "1 2 3+321"  先抓1->环3, 再抓2->环2, 最后抓3->环1
    "123+321"    等价 (颜色/车上槽位逐位解析)
  不给 --seq 时退回"抓画面最靠下物块"的非顺序闭环 (同 merge_turntable_loop)。

用法:
  python merge_turntable_loop_seq.py --seq "1 2 3+321"
  python merge_turntable_loop_seq.py --order "1 2 3" --task "123+321"
  python merge_turntable_loop_seq.py 3 /dev/ttyUSB0 --seq "1 2 3+321"
  python merge_turntable_loop_seq.py --web   # 无桌面/SSH: 浏览器看画面并点按钮

常用选项:
  --seq "1 2 3+321"  顺序抓取: 颜色序列 + 车上槽位序列 (推荐)
  --order "1 2 3"    只给颜色序列 (车上槽位用 --task / 默认映射)
  --count N          闭环抓取物块个数 (默认3; 给 --seq/--order 时=序列长度)
  --res 320|640      分辨率 (默认640, 自动选对应相机内参)
  --model PATH       YOLO onnx 模型路径 (默认项目根目录 best.onnx)
  --conf 0.25        YOLO 置信度阈值
  --iou 0.45         YOLO NMS IoU 阈值
  --min-area N       物块检测框等效面积过滤 (默认: 320=200, 640=800)
  --task "123+321"   任务码, 决定 颜色->车上槽位 映射 (默认 123+321)
  --target-xy "-2 -50"  预设抓取点 (mm, 相机主点为原点)
  --deadzone 10      死区容差 (mm)
  --dz-frames 5      目标需连续停留在死区内的帧数才触发 SETTLE
  --smooth-alpha 0.4 RAWDATA坐标一阶EMA平滑系数 (1.0=关闭滤波)
  --force-settle 2.0 从未观察到转盘运动时的兜底settle秒数
  --ros / --no-ros   启用/禁用ROS2串口收发记录话题

画面标注 (TUNE 阶段, 滤波开启时):
  洋红十字 = 滤波后坐标 (= 实际发送值)   黄点 = 检测框原始坐标
  黄箭头   = 两者偏差, 越长说明滤波滞后越大

按键:
  空格 强制跳过 WAIT 进 TUNE     g  手动抓取
  f    强制推状态 (跳过当前等待进下一阶段)
  c    串口未连接时模拟 crane_done
  s 截图   q 退出
"""

import argparse
import os
import sys
import time
import threading

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR in sys.path:
    sys.path.remove(PROJECT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.material_detector import COLOR_NAMES
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.task_code import parse_task_code, turntable_task_slots

from material_serial import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)
from web_view import WebViewer, display_available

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

# 颜色编号 -> 目标车上槽位 (123 对应 321): 1红->3, 2黄->2, 3蓝->1
COLOR_TO_RING = {1: 3, 2: 2, 3: 1}

# 0x42 SELECT_RING 已停用；保留常量仅为方便恢复。
SELECT_RING_REPEAT = 10

# 一次抓取下位机会连发多帧 0x43, 该时间窗内的重复帧只推进一次 (秒)
CRANE_DONE_DEBOUNCE = 3.0

# 下位机回传帧 -> 日志文字
RX_LABELS = {
    'car_reached': '车体移动到位 (0x39)',
    'rotate_reached': '旋转到位 (0x40)',
    'crane_done': '塔吊动作完成 (0x43)',
    'unknown': '未知数据',
}

ROI_TOP_RATIO = 1 / 5      # YOLO/停稳检测ROI：切掉画面上方1/5

SERIAL_RESCAN_INTERVAL = 2.0  # 串口未连接时自动重连的扫描间隔 (秒)

# 阶段名
PHASE_WAIT = 'wait_turntable'   # 等转盘停稳 (及目标色可见)
PHASE_TUNE = 'tune'             # 微调: 持续发 RAWDATA, 动也一直发
PHASE_SETTLE = 'settle'         # 到位后等下车/进入抓取等待
PHASE_CRANE = 'crane_wait'      # 0x42已停用, 等 crane_done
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
    p = argparse.ArgumentParser(description='微调+抓取闭环循环状态机')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640)
    p.add_argument('--model', default=os.environ.get('AGV_YOLO_MODEL', os.path.join(PROJECT_DIR, 'best.onnx')),
                   help='YOLO onnx 模型路径 (默认项目根目录 best.onnx)')
    p.add_argument('--conf', type=float, default=0.35,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--min-area', type=int, default=None,
                   help='物块检测框等效面积过滤 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true',
                   help='只发送目标颜色物料坐标 (手动模式)')
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='YOLO和转盘停稳检测ROI "x y w h" (默认: 切掉上方1/5)')
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--seq', default=None,
                   help='顺序抓取 "颜色序列+车上槽位序列", 如 "1 2 3+321" '
                        '(先抓1->环3, 再抓2->环2, 最后抓3->环1)')
    p.add_argument('--count', type=int, default=3,
                   help='闭环抓取物块个数 (默认3)')
    p.add_argument('--task', default=None,
                   help='四组比赛任务码；两组只用于独立调试的颜色+车槽映射')
    p.add_argument('--batch', type=int, choices=(1, 2), default=1,
                   help='四组任务码选择批次；车槽按该批颜色顺序编号1/2/3')
    p.add_argument('--target-xy', type=float, nargs=2, default=[12, -50.0],
                   metavar=('X', 'Y'),
                   help='预设抓取点 mm (默认 -2 -50, 相机主点为原点)')
    p.add_argument('--deadzone', type=float, default=3,
                   help='死区容差 mm (默认10)')
    p.add_argument('--dz-frames', type=int, default=5,
                   help='目标连续停留在死区内多少帧才触发抓取 (默认5)')
    p.add_argument('--smooth-alpha', type=float, default=0.4,
                   help='RAWDATA坐标一阶EMA平滑系数 (0~1, 越小越平滑; '
                        '1.0=关闭滤波, 默认0.4)')
    p.add_argument('--force-settle', type=float, default=20.0,
                   help='从未观察到转盘运动时的兜底settle秒数 (默认2.0)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/turntable_tune/serial_log',
                   help='ROS2话题名 (默认 /turntable_tune/serial_log)')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--no-window', action='store_true',
                   help='禁用本地窗口, 只保留浏览器画面')
    args = p.parse_args(argv)
    if args.color is not None:
        args.color_opt = args.color
    if args.color_opt not in COLOR_NAMES:
        print(f'⚠️  无效颜色编号: {args.color_opt}, 使用 1(red)')
        args.color_opt = 1
    if args.min_area is None:
        args.min_area = 200 if args.res == 320 else 800
    if args.count < 1:
        print(f'⚠️  无效 --count {args.count} (需>=1), 使用 3')
        args.count = 3
    args.order = parse_order(args.order)
    args.task_map = parse_task(args.task, batch=args.batch)
    if args.task is not None:
        if args.task_map is None:
            p.error('--task 必须是有效四组比赛码或两组独立调试槽位表')
        parsed_task = parse_task_code(args.task)
        if parsed_task is not None and args.order is None:
            args.order = list(parsed_task[f'batch{args.batch}_colors'])
    if args.seq:
        seq_order, seq_map = parse_seq(args.seq)
        if seq_order:
            args.order = seq_order
            args.count = len(seq_order)
            if seq_map:
                args.task_map = seq_map
    args.smooth_alpha = check_smooth_alpha(args.smooth_alpha)
    return args


def parse_seq(seq_str):
    """解析 "--seq 1 2 3+321" 为 (颜色序列, {颜色:车上槽位})

    格式: "颜色序列+车上槽位序列", 两段都逐位/逐项取 1 位数字:
      "1 2 3+321" -> ([1,2,3], {1:3, 2:2, 3:1})
      "123+321"   -> 同上
    只给颜色段 (无 '+') 时映射为空, 由默认映射/--task 决定。
    非法输入返回 (None, None)。
    """
    cleaned = ''.join(c for c in str(seq_str) if c.isdigit() or c in '+ ')
    parts = [p for p in cleaned.split('+') if p.strip()]
    if not parts:
        print(f'⚠️  --seq 格式错误: "{seq_str}"')
        return None, None

    def _digits(s):
        return [int(ch) for ch in s if ch.isdigit()]

    colors = _digits(parts[0])
    colors = [c for c in colors if c in COLOR_NAMES]
    if not colors:
        print(f'⚠️  --seq 未解析出有效颜色: "{seq_str}"')
        return None, None

    mapping = {}
    if len(parts) >= 2:
        rings = _digits(parts[1])
        for c, r in zip(colors, rings):
            if 1 <= r <= 3:
                mapping[c] = r
            else:
                print(f'⚠️  --seq 忽略无效车上槽位: 颜色{c} 车上槽位{r}')

    desc = ' -> '.join(
        f'{COLOR_NAMES[c]}({c})'
        + (f'[环{mapping[c]}]' if c in mapping else '')
        for c in colors)
    print(f'✅ 顺序抓取: {desc}')
    return colors, mapping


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


def check_smooth_alpha(alpha):
    """校验 --smooth-alpha, 非法值回退为默认 0.4"""
    if not 0.0 < alpha <= 1.0:
        print(f'⚠️  无效平滑系数 {alpha} (需 0<alpha<=1), 使用 0.4')
        return 0.4
    if alpha >= 1.0:
        print('ℹ️  平滑系数=1.0, RAWDATA 不做滤波 (发送原始坐标)')
    else:
        print(f'✅ RAWDATA 坐标一阶EMA平滑: alpha={alpha}')
    return alpha


def parse_task(task_str, batch=1):
    """比赛四组码：车槽按所选批次颜色顺序；两组码：独立调试的显式车槽。"""
    if task_str is None:
        return None
    mapping = turntable_task_slots(task_str, batch)
    if mapping is None:
        print(f'⚠️  --task 格式或规则错误: "{task_str}"')
    else:
        print('✅ 任务映射 (颜色->车上槽位): ' + str(mapping))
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


class MergeTurntableLoop:
    """微调(RAWDATA流) + 抓取(0x42停用, 等下位机抓取) 闭环循环状态机

    第 1 个物块: WAIT -> TUNE -> 死区 -> SETTLE -> CRANE
    其后每个:    (抓完) -> TUNE -> 死区 -> SETTLE -> ... -> CRANE
    抓满 --count 个后进 DONE 结束。
    """

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None,
                 detector=None):
        self.args = args
        self.web = None
        self.show_window = True
        self._state_lock = threading.RLock()
        self._closed = False
        self._awaiting_grab_feedback = False
        self.camera_index = args.camera
        self.port = args.port or ''
        self.target_color = args.color_opt
        self.order = args.order              # None=非顺序, list=顺序颜色
        self.order_idx = 0
        self.round_no = 1
        self.seq_mode = self.order is not None   # 顺序抓取: 固定目标色
        self.total_count = (len(self.order) if self.seq_mode
                            else args.count)     # 闭环抓取目标个数
        self.done_count = 0                  # 已抓取个数 (=当前顺序下标)
        self.color_to_ring = args.task_map or COLOR_TO_RING

        # 预设抓取点 / 死区
        self.target_xy = tuple(args.target_xy)   # (-2, -50) mm
        self.deadzone = args.deadzone
        self.dz_frames_required = max(1, args.dz_frames)

        # 摄像头 + 分辨率
        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or (args.res, args.res * 3 // 4)
            if (self.width, self.height) != (args.res, args.res * 3 // 4):
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        else:
            self.cap, self.cam_idx = open_camera(self.camera_index)
            if self.cap is None:
                raise SystemExit(
                    f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
                )
            self.width, self.height = set_camera_resolution(
                self.cap, args.res, int(args.res * 0.75)
            )

        # 固定 ROI：YOLO 和转盘停稳检测只处理该区域
        self.roi_y = int(self.height * ROI_TOP_RATIO)
        self.roi_h = self.height - self.roi_y
        self.detect_roi = [0, self.roi_y, self.width, self.roi_h]
        if args.roi:
            x, y, w, h = args.roi
            if (x >= 0 and y >= 0 and w > 0 and h > 0
                    and x + w <= self.width and y + h <= self.height):
                self.roi_y, self.roi_h = y, h
                self.detect_roi = [x, y, w, h]
            else:
                print(f'⚠️  --roi {args.roi} 超出画面 '
                      f'{self.width}x{self.height}, 使用默认ROI '
                      f'{self.detect_roi}')

        # 像素->mm (按分辨率选内参)
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], material_diameter_mm=50.0,
        )

        if detector is None:
            self.detector = YoloDetector(
                model_path=args.model,
                conf=args.conf,
                iou=args.iou,
                center_x=self.converter.cx,
                center_y=self.converter.cy,
                roi=self.detect_roi,
                min_area=args.min_area,
            )
        else:
            # 任务节点注入已预热模型；独立测试仍自行加载。
            self.detector = detector
            self.detector.conf, self.detector.iou = args.conf, args.iou
            self.detector.min_area = args.min_area
            self.detector.set_center(self.converter.cx, self.converter.cy)
            self.detector.set_roi(self.detect_roi)
        print(f'✅ YOLO 模型已加载: {args.model} '
              f'(conf={args.conf}, iou={args.iou})')

        # 转盘停稳检测器: 由动到静后连续3帧静止即判定, 不再额外等 settle_delay
        self.tt = TurntableMonitor(config={
            'stable_frames_required': 3,
            'settle_delay': 0.0,
            'force_settle_timeout': args.force_settle,
            'roi': list(self.detect_roi),
        })

        # ---- 串口: 手动指定优先; 未指定 / 打开失败时自动搜索 ----
        if protocol is not None:
            self.stm32 = protocol
        else:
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
        self._cur_target_color = (self.order[0] if self.seq_mode
                                  else self.target_color)
        self._last_serial_scan = 0.0
        self._dz_count = 5              # 目标连续处于死区内的帧数
        self._last_select_ring = None   # 最近一次发的车上槽位 (显示用)
        self._xyz_smooth = None         # EMA 平滑后的 (x,y,z)mm
        self._smooth_color = None       # _xyz_smooth 对应的颜色 (换目标需清零)
        self._last_crane_rx_t = 0.0     # 上次接受 0x43 的时刻 (重复帧抑制)

        # ---- 原按顺序逻辑 (已停用) ----
        # if self.order is not None:
        #     self._cur_target_color = self.order[self.order_idx]

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        # 每收到一帧下位机数据都记录 (终端 + ROS 话题), 含未知数据
        self.stm32.on_rx_data = self._on_rx_data

    def step_frame(self, frame):
        """每帧作业与串口完成回调串行，避免换色期间重用旧目标。"""
        with self._state_lock:
            if self._closed:
                return False
            steps = {PHASE_WAIT: self.step_wait, PHASE_TUNE: self.step_tune,
                     PHASE_SETTLE: self.step_settle, PHASE_CRANE: self.step_crane,
                     PHASE_GRAB: self.step_grab}
            if self.phase in steps:
                steps[self.phase](frame)
            return self.phase == PHASE_DONE and self.done_count == self.total_count

    def _on_rx_data(self, name, raw):
        """收到一帧串口数据 -> 打印并发布到 ROS 话题"""
        hexs = ' '.join(f'{b:02X}' for b in raw)
        text = f'{RX_LABELS.get(name, name)} [{hexs}]'
        print(f'📥 {text}')
        self._pub_rx(text)
        if name == 'crane_done':
            self._on_crane_done_rx()

    def _on_crane_done_rx(self):
        """回调和标志轮询共用一次消费；只确认已经发送坐标的当前目标。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase not in (PHASE_TUNE, PHASE_SETTLE, PHASE_CRANE, PHASE_GRAB)
                    or not self._awaiting_grab_feedback):
                return False
            now = time.time()
            if now - self._last_crane_rx_t < CRANE_DONE_DEBOUNCE:
                return False
            self._last_crane_rx_t = now
            self._on_crane_done(None)
            return True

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

    def _send_rawdata(self, x, y, z, target_index=0):
        """发送RAWDATA(0x33)平面坐标与转盘索引，Z仅在上位机使用"""
        x_i, y_i = clamp_int16(x), clamp_int16(y)
        ok = False
        if self.stm32.is_connected:
            ok = bool(self.stm32.rawdata_send(x_i, y_i, target_index))
            if ok:
                self.send_count += 1
                self._awaiting_grab_feedback = True
        self._pub_tx('RAWDATA', f'x={x_i} y={y_i} target_index={target_index} (0x33)', ok)
        return ok

    def _smooth_xyz(self, color_id, x, y, z):
        """RAWDATA 坐标一阶 EMA 平滑 (抑制检测框抖动)

        s = s + alpha * (raw - s), alpha=1.0 时等价于不滤波。
        目标色变化 (换物块) 时丢弃旧状态, 从当前值重新起算, 避免跨目标串味;
        目标丢失时由调用方调 _reset_smooth()。
        """
        alpha = self.args.smooth_alpha
        if alpha >= 1.0:
            return x, y, z
        if self._xyz_smooth is None or self._smooth_color != color_id:
            self._xyz_smooth = (x, y, z)
            self._smooth_color = color_id
            return self._xyz_smooth
        sx, sy, sz = self._xyz_smooth
        self._xyz_smooth = (sx + alpha * (x - sx),
                            sy + alpha * (y - sy),
                            sz + alpha * (z - sz))
        return self._xyz_smooth

    def _reset_smooth(self):
        """清空 EMA 平滑状态 (目标丢失 / 换轮次)"""
        self._xyz_smooth = None
        self._smooth_color = None

    def _mm_to_pixel(self, x, y, z):
        """mm 坐标 -> 畸变图像像素坐标 (可视化用)

        与 CoordConverter.material_pixel_to_mm 严格互逆: 用针孔+畸变模型
        正投影 (X/Z, Y/Z, 1), 使平滑坐标落在检测框中心时 marker 重合。
        """
        if z <= 1e-6:
            return None
        obj = np.array([[[x / z, y / z, 1.0]]], dtype=np.float64)
        pt, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3),
                                  self.converter.K, self.converter.dist_coeffs)
        return int(round(pt[0, 0, 0])), int(round(pt[0, 0, 1]))

    # 0x42 SELECT_RING 已停用；抓取由下位机根据 RAWDATA 坐标流自行处理。
    # 恢复时取消下面两个方法的注释，并恢复 step_settle / _force_advance 中的发送调用。
    # def _send_select_ring(self, ring_pos):
    #     """发送 SELECT_RING(0x42) 选环指令"""
    #     ok = False
    #     if self.stm32.is_connected:
    #         self.stm32.select_ring(ring_pos)
    #         self.select_count += 1
    #         ok = True
    #     print(f'📤 SELECT_RING (0x42) ring={ring_pos} '
    #           f'{"SENT" if ok else "SKIP(serial off)"}')
    #     self._pub_tx('SELECT_RING', f'ring={ring_pos} (0x42)', ok)
    #
    # def _send_select_ring_repeat(self, ring_pos):
    #     """连发 SELECT_RING_REPEAT 次 (防丢包)"""
    #     for _ in range(SELECT_RING_REPEAT):
    #         self._send_select_ring(ring_pos)
    #     self._last_select_ring = ring_pos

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

    def _pick_bottom_from(self, mats):
        """从检测结果列表中取位置最靠下(v 最大)者

        :return: (mat, xyz) 或 (None, None)
        """
        best = None
        best_xyz = None
        best_v = None
        for m in mats:
            xyz = self._mat_xyz(m)
            if xyz is None:
                continue
            v = m['cy']
            if best_v is None or v > best_v:
                best = m
                best_xyz = xyz
                best_v = v
        return best, best_xyz

    def _pick_bottom_mat(self, frame, any_color=False, color=None):
        """取画面中位置最靠下(v 最大)的物料

        "最靠下" 用检测框中心的像素 v 坐标 (mat['cy']) 度量: v 越大越靠近
        画面下方, 即取 v 最大者。
        :param any_color: True=不区分颜色, 始终选画面最下面的物块
        :param color: 指定颜色时只在该颜色内选最下面
        :return: (mat, xyz) 或 (None, None)
        """
        mats = self.detector.detect_all(frame)
        if color is not None:
            mats = [m for m in mats if m['color_id'] == color]
        elif not any_color and self.args.only_target:
            mats = [m for m in mats
                    if m['color_id'] == self.target_color]
        return self._pick_bottom_from(mats)

    def _pick_bottom_mapped(self, frame):
        """选画面最下面且存在车上槽位映射的物块"""
        mats = [m for m in self.detector.detect_all(frame)
                if self.color_to_ring.get(m['color_id']) is not None]
        return self._pick_bottom_from(mats)

    def _stream_target(self, frame):
        """持续发送当前目标物坐标；目标不可见时返回 None。"""
        if self.seq_mode:
            best, best_xyz = self._pick_bottom_mat(
                frame, color=self._cur_target_color)
        else:
            best, best_xyz = self._pick_bottom_mat(frame, any_color=True)
        if best is None or best_xyz is None:
            return None

        raw_x, raw_y, raw_z = best_xyz
        x, y, z = self._smooth_xyz(best['color_id'], raw_x, raw_y, raw_z)
        self._send_rawdata(
            x, y, z, target_index=self.color_to_ring.get(best['color_id'], 0))
        self.last_mm = (x, y, z)
        self.last_dist = (x ** 2 + y ** 2) ** 0.5
        self._cur_target_color = best['color_id']
        return x, y, z

    # ---------------- 各阶段 ----------------

    def step_wait(self, frame):
        """WAIT: 等转盘由动到静连续静止3帧 -> 进 TUNE

        顺序模式只等当前任务目标色; 非顺序模式选画面最下方物块。
        不再自动前进/后退搜索, 看不到目标时原地等待。
        """
        stopped = self.tt.update(frame)

        if self.seq_mode:
            best, _ = self._pick_bottom_mat(frame,
                                            color=self._cur_target_color)
        else:
            best, _ = self._pick_bottom_mat(frame, any_color=True)
        if best is None:
            self._stream_reason = 'waiting target visible...'
            return

        if not stopped:
            self._stream_reason = 'turntable still moving...'
            return

        self.settled = True
        print(f'✅ 转盘静止连续3帧且当前目标可见 '
              f'({COLOR_NAMES.get(best["color_id"], "?")}'
              f'({best["color_id"]})), 进入微调 (持续 RAWDATA)')

        self.stm32.is_crane_done = False
        self._dz_count = 0
        self.phase = PHASE_TUNE

    def step_tune(self, frame):
        """TUNE: 微调阶段, 按任务顺序持续发当前目标物的 RAWDATA

        顺序模式只检测当前任务目标色; 非顺序模式选画面最下方物块。
        目标 (x,y) 连续 dz_frames 帧处于预设死区 -> 进 SETTLE 抓取。
        """
        # 微调期间车在动, 转盘检测结果不可信, 只更新显示不参与判断
        self.tt.update(frame)

        streamed = self._stream_target(frame)
        if streamed is None:
            if self._dz_count:
                print(f'↺ 目标丢失/离开死区, 重新计数 '
                      f'(last={self.last_mm})')
            self._dz_count = 0
            self._reset_smooth()
            tx, ty = self.target_xy
            if self.seq_mode:
                c = self._cur_target_color
                wait_txt = (f'waiting {COLOR_NAMES[c]}({c}) visible')
            else:
                wait_txt = 'waiting material'
            self._stream_reason = (
                f'tuning... goal=({tx:.0f},{ty:.0f})mm '
                f'({wait_txt}) '
                f'[{self.done_count + 1}/{self.total_count}]'
            )
            return

        x, y, z = streamed

        # 闭环: 目标连续停在死区内 -> 认为微调到位, 进 SETTLE
        if self._in_deadzone(x, y):
            self._dz_count += 1
            self._stream_reason = (
                f'in deadzone ({x:.0f},{y:.0f})mm '
                f'{self._dz_count}/{self.dz_frames_required}'
            )
            if self._dz_count >= self.dz_frames_required:
                print(f'🎯 目标 ({x:.0f},{y:.0f})mm 连续 '
                      f'{self._dz_count} 帧在死区内, 进入 SETTLE '
                      f'(目标 {self.done_count + 1}/{self.total_count})')
                self._enter_settle()
        else:
            if self._dz_count:
                print(f'↺ 目标离开死区, 重新计数 '
                      f'(last={self.last_mm})')
            self._dz_count = 0
            tx, ty = self.target_xy
            self._stream_reason = (
                f'tuning... target=({x:.0f},{y:.0f})mm '
                f'goal=({tx:.0f},{ty:.0f})mm '
                f'[{self.done_count + 1}/{self.total_count}]'
            )

    def _enter_settle(self):
        """微调到位 -> 抓取阶段: 0x42停用, 直接等 crane_done"""
        print('🎯 微调到位, 0x42停用, 等待下位机抓取')
        self._dz_count = 0
        self.phase = PHASE_SETTLE
        self._stream_reason = 'at target, waiting crane_done (0x42 disabled)'

    def step_settle(self, frame):
        """SETTLE: 微调完成车已停; 继续发坐标, 0x42已停用"""
        self.settled = True
        self._stream_target(frame)
        color = self._cur_target_color
        # 0x42 SELECT_RING 已停用，不再发送选环指令。
        # self._send_select_ring_repeat(ring)
        print(f'✅ 转盘停稳 -> 0x42已停用, 继续发坐标等待下位机抓取 '
              f'({COLOR_NAMES.get(color, "?")}({color}))')

        self.stm32.is_crane_done = False
        self.phase = PHASE_CRANE
        self._stream_reason = '0x42 disabled, streaming RAWDATA, waiting crane_done...'

    def step_crane(self, frame):
        """CRANE_WAIT: 继续发坐标, 等 crane_done -> 未抓满回 WAIT, 抓满结束"""
        self._stream_target(frame)
        self._stream_reason = (
            'crane_wait: streaming RAWDATA, waiting crane_done...')
        if not self.stm32.is_crane_done:
            return
        self._on_crane_done_rx()

    def step_grab(self, frame):
        """GRAB(手动模式): 继续发坐标, 等 crane_done -> 复位回 WAIT"""
        self._stream_target(frame)
        if not self.stm32.is_crane_done:
            self._stream_reason = 'grab: streaming RAWDATA, waiting crane_done...'
            return
        self._on_crane_done_rx()

    def _on_crane_done(self, frame):
        """收到 crane_done: 抓取完成

        CRANE_WAIT(闭环): 未抓满 self.total_count -> 回 WAIT 等转盘停稳后再抓下一个;
                          抓满 -> 进 DONE 结束
        GRAB(手动模式):   复位回 WAIT 等下一轮停稳
        """
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase not in (PHASE_TUNE, PHASE_SETTLE, PHASE_CRANE, PHASE_GRAB)):
                return False
            self._awaiting_grab_feedback = False
            self.grab_count += 1

            grabbed = self._cur_target_color
            print(f'🤏 抓取完成 #{self.grab_count}: '
                  f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')

            self.tt.reset()
            self.settled = False
            self._force_settle = False
            self._dz_count = 0

            if self.phase == PHASE_GRAB:
                self.phase = PHASE_WAIT
                self._stream_reason = 'crane_done -> reset, waiting stop...'
                print('复位等待转盘下一轮停稳')
                return

            # 闭环: 计数并回 WAIT, 等转盘停稳/目标可见后再进 TUNE
            self.done_count += 1
            if self.done_count >= self.total_count:
                self.phase = PHASE_DONE
                self._stream_reason = (
                    f'all {self.total_count} objects done')
                print(f'🎉 闭环完成: 已抓取 {self.done_count}/{self.total_count} '
                      f'个物块, 流程 DONE')
                return

            if self.seq_mode:
                self._cur_target_color = self.order[self.done_count]
                nxt = (f'{COLOR_NAMES[self._cur_target_color]}'
                       f'({self._cur_target_color})')
            else:
                self._cur_target_color = self.target_color
                nxt = '画面最靠下物块'
            self.phase = PHASE_WAIT
            self._reset_smooth()
            self._stream_reason = (
                f'crane_done -> wait next ({nxt}) '
                f'[{self.done_count + 1}/{self.total_count}]')
            print(f'➡️  第 {self.done_count + 1}/{self.total_count} 个: '
                  f'回 WAIT 等转盘停稳, 目标 {nxt}')

    def _do_grab(self, connected):
        """手动模式: 发 crane_execute(1) 抓取指令并进入 GRAB 状态"""
        with self._state_lock:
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

    def _draw_smooth_overlay(self, display, mats):
        """绘制 RAWDATA 坐标可视化

        TUNE (有平滑值):
          洋红十字 = 平滑后坐标反投影 (= 实际发给下位机的点)
          黄点     = 当前检测框中心的原始坐标投影
          黄箭头   = 两者偏差, 越长说明滤波滞后越大
        WAIT (无平滑值, 尚未发送):
          黄点 + 数值 = 最靠下物块的原始坐标预览 (提示将追哪个块)
        """
        WAIT_BGR = (0, 255, 255)        # 黄
        SMOOTH_BGR = (255, 0, 255)      # 洋红: 滤波后 (发送值)
        RAW_BGR = (0, 255, 255)         # 黄: 原始 (检测值)

        # ---- WAIT 预览: 尚未发送, 显示最靠下物块的原始坐标 ----
        if self._xyz_smooth is None:
            if self.args.smooth_alpha >= 1.0 or not mats:
                return
            # 取画面最靠下的物块作为预览 (与 TUNE/SETTLE 选目标逻辑一致)
            m, xyz = self._pick_bottom_from(mats)
            if m is None or xyz is None:
                return
            px, py, pz = xyz
            pt = self._mm_to_pixel(px, py, pz)
            if pt is None:
                return
            cv2.circle(display, pt, 4, WAIT_BGR, -1)
            cname = COLOR_NAMES.get(m['color_id'], '?')
            line = (f'WAIT preview ({cname}) '
                    f'({px:.0f},{py:.0f},{pz:.0f})mm (smoothing off, not sending)')
            cv2.putText(display, line, (10, 92),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3)
            cv2.putText(display, line, (10, 92),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, WAIT_BGR, 1)
            return

        if self.args.smooth_alpha >= 1.0:
            return

        sx, sy, sz = self._xyz_smooth
        s_pt = self._mm_to_pixel(sx, sy, sz)
        if s_pt is None:
            return

        # 原始值 = 本帧同色检测框中心换算的 (x,y,z)
        raw_xyz = None
        for m in mats:
            if m['color_id'] == self._smooth_color:
                raw_xyz = self._mat_xyz(m)
                break

        # 原始点 + 偏差箭头
        if raw_xyz is not None:
            r_pt = self._mm_to_pixel(*raw_xyz)
            if r_pt is not None:
                cv2.circle(display, r_pt, 3, RAW_BGR, -1)
                cv2.arrowedLine(display, r_pt, s_pt, RAW_BGR, 1,
                                cv2.LINE_AA, tipLength=0.3)
                dev = ((sx - raw_xyz[0]) ** 2
                       + (sy - raw_xyz[1]) ** 2) ** 0.5
            else:
                dev = None
        else:
            dev = None

        # 平滑点十字
        cv2.drawMarker(display, s_pt, SMOOTH_BGR, cv2.MARKER_CROSS, 16, 2)

        # 数值面板 (描边 + 着色, 保证浅色背景下可读)
        cname = COLOR_NAMES.get(self._smooth_color, '?')
        lines = [
            f'SMOOTH({cname}) ({sx:.0f},{sy:.0f},{sz:.0f})mm '
            f'alpha={self.args.smooth_alpha:.2f}',
        ]
        if raw_xyz is not None:
            lines.append(f'RAW   ({raw_xyz[0]:.0f},{raw_xyz[1]:.0f},'
                         f'{raw_xyz[2]:.0f})mm')
        if dev is not None:
            lines.append(f'dev {dev:.1f}mm (滤波滞后)')

        y0 = 92
        for i, line in enumerate(lines):
            y = y0 + i * 20
            cv2.putText(display, line, (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3)
            cv2.putText(display, line, (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, SMOOTH_BGR, 1)

    def draw(self, frame):
        display = frame.copy()

        mats = self.detector.detect_all(frame)

        rx, ry, rw, rh = self.detect_roi
        cv2.rectangle(display, (rx, ry), (rx + rw - 1, ry + rh - 1),
                      (0, 180, 0), 1)

        if mats:
            # ---- 原按顺序逻辑 (已停用) ----
            # highlight = None
            # if self.order is not None:
            #     highlight = self._cur_target_color
            # elif not self.args.only_target:
            #     highlight = self.target_color
            highlight = self._cur_target_color
            self.detector.draw_overlay(display, mats, highlight)

        # 滤波后坐标 (仅 TUNE 阶段发 RAWDATA, 其他阶段 _xyz_smooth 已清空)
        self._draw_smooth_overlay(display, mats)

        # 转盘由动到静进度 (仅 WAIT/TUNE 在跑 tt.update, 其余阶段显示会是旧值)
        # ROTATING / DECELERATING (x/N) / SETTLING... / STOPPED + 运动比例条
        if self.phase in (PHASE_WAIT, PHASE_TUNE):
            self.tt.draw_overlay(display)

        text = (f'STATE: {self.phase}  '
                f'[{self.done_count}/{self.total_count}]')
        state_color = PHASE_COLORS.get(self.phase, (255, 255, 255))
        # 让开顶部转盘状态栏(占用 y≈10~47), 下移到 y=68
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, state_color, 2)
        return display

    # ---------------- 主循环 ----------------

    def reset_wait(self):
        with self._state_lock:
            self._awaiting_grab_feedback = False
            self.stm32.is_crane_done = False
            self.phase = PHASE_WAIT
            self.settled = False
            self._force_settle = False
            self._dz_count = 0
            self.done_count = 0
            self._cur_target_color = (self.order[0] if self.seq_mode
                                      else self.target_color)
            self._reset_smooth()
            self._stream_reason = 'waiting turntable stop...'
            self.tt.reset()
            print('↺ 已重置, 回到 wait_turntable (等待转盘重新停稳), '
                  f'计数归零 [0/{self.total_count}]')

    def _force_advance(self, frame=None):
        """手动强制推状态 (f 键, 调试用): 跳过当前阶段的等待条件, 直接进下一阶段

        WAIT  -> TUNE   (不等转盘停稳)
        TUNE  -> SETTLE (不等进死区)
        SETTLE-> CRANE  (0x42停用, 直接等 crane_done)
        CRANE -> TUNE/DONE (不等 crane_done, 视为抓取完成并计数)
        GRAB  -> WAIT   (不等 crane_done, 视为抓取完成)
        """
        with self._state_lock:
            ph = self.phase
            if ph == PHASE_WAIT:
                self.settled = True
                self._force_settle = True
                self.stm32.is_crane_done = False
                self._dz_count = 0
                self._reset_smooth()
                self.phase = PHASE_TUNE
                print('→ [强制] WAIT -> TUNE (不等转盘停稳)')
            elif ph == PHASE_TUNE:
                print('→ [强制] TUNE -> SETTLE (不等 crane_done)')
                self._enter_settle()
            elif ph == PHASE_SETTLE:
                print('→ [强制] SETTLE -> CRANE (0x42停用, 直接等 crane_done)')
                self.stm32.is_crane_done = False
                self.phase = PHASE_CRANE
                self._stream_reason = '[forced] 0x42 disabled, waiting crane_done...'
            elif ph in (PHASE_CRANE, PHASE_GRAB):
                print(f'→ [强制] {ph} (不等 crane_done, 视为抓取完成)')
                self._pub_rx('crane_done (0x43) [f键强制推进]')
                self.stm32.is_crane_done = True
                self._on_crane_done(None)
            elif ph == PHASE_DONE:
                print('⚠️ [强制] DONE 阶段无下一状态')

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
        if self.seq_mode:
            seq_desc = ' -> '.join(
                f'{COLOR_NAMES[c]}({c})->环{self.color_to_ring.get(c, "?")}'
                for c in self.order)
            mode_desc = f'顺序抓取 {self.total_count} 个: {seq_desc}'
        else:
            mode_desc = (f'闭环抓取 {self.total_count} 个 (不分顺序), 目标色: '
                         f'{COLOR_NAMES[self.target_color]}'
                         f'({self.target_color})')
        tx, ty = self.target_xy
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ YOLO ROI: y={self.roi_y}..{self.height}px, {mode_desc}')
        print(f'✅ 坐标原点: 相机主点 '
              f'({self.converter.cx:.1f},{self.converter.cy:.1f})px')
        print(f'✅ 预设抓取点: ({tx:.0f},{ty:.0f})mm '
              f'死区±{self.deadzone:.0f}mm '
              f'连续{self.dz_frames_required}帧进死区触发 SETTLE')
        print('流程: WAIT -> TUNE -> (死区) SETTLE -> crane_done -> '
              '回 WAIT 等下一轮停稳 ... 抓满 '
              f'{self.total_count} 个后 DONE, 按 q 退出')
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

            if self.step_frame(frame):
                # 抓满目标个数 -> 显示末帧后结束
                display = self.draw(frame)
                self._render(display)
                if self.show_window:
                    cv2.waitKey(300)
                else:
                    time.sleep(0.3)
                break

            display = self.draw(frame)
            self._render(display)

            key = self._read_key()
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
                    self._force_advance(frame)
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
            elif key == ord('f'):
                self._force_advance(frame)
            # ---- 原按顺序逻辑 (已停用): 按 n 开始下一轮 ----
            # elif key == ord('n') and self.order is not None:
            #     self.start_next_round()
            elif key == ord('c') and not self.stm32.is_connected:
                if self.phase in (PHASE_GRAB, PHASE_CRANE):
                    print('🔧 模拟收到 crane_done (串口未连接)')
                    self._pub_rx('crane_done (0x43) [c键模拟, 串口未连接]')
                    self._on_crane_done(None)
            elif ord('1') <= key <= ord('6'):
                self.target_color = key - ord('0')
                print(f'🎯 切换目标颜色: '
                      f'{COLOR_NAMES[self.target_color]}'
                      f'({self.target_color})')

    def _render(self, display):
        if self.web is not None:
            self.web.update(display)
        if self.show_window:
            cv2.imshow('Merge Turntable Loop: TUNE -> GRAB', display)

    def _read_key(self):
        key = None
        if self.show_window:
            key = cv2.waitKey(1) & 0xFF
        if self.web is not None:
            web_key = self.web.get_key()
            if web_key is not None:
                key = ord(web_key) if len(web_key) == 1 else 0xFF
        return 0xFF if key is None else key

    def close(self):
        """先停止串口回调，再释放相机和窗口；正常退出与异常退出均调用。"""
        with self._state_lock:
            if self._closed:
                return
            self._closed = True
            self._awaiting_grab_feedback = False
        self.stm32.on_rx_data = None
        self.stm32.disconnect()
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.show_window:
            cv2.destroyAllWindows()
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

    tuner = None
    viewer = None
    has_gui = display_available()
    want_web = (args.web or args.no_window or not has_gui) and args.web_port != 0
    try:
        if want_web:
            viewer = WebViewer('Merge Turntable Loop', port=args.web_port)
            print(f'🌐 无桌面/浏览器模式: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/空格/g/f/1-6)')
        tuner = MergeTurntableLoop(args, ros_pub=ros_pub)
        tuner.web = viewer
        tuner.show_window = (not args.no_window) and has_gui and not args.web
        tuner.run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if tuner is not None:
            tuner.close()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
