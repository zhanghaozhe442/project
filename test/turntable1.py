#!/usr/bin/env python3
"""
转盘停稳检测 + RAWDATA 坐标发送测试脚本 (可自动按颜色顺序抓取)

坐标原点与 material_serial 保持一致: 像素→mm 使用 CoordConverter 相机
内参主点(cx,cy)为原点, 检测准心也设在主点上, 不再使用 ROI 中心。

流程 (自动顺序模式, 指定 --order):
  1) WAIT_TT : 转盘由动到静 settle 后, 且画面能看到当前目标色物块
  2) STREAM   : 只发送当前目标色的 RAWDATA(0x33) XY和转盘索引给STM32，Z仅本地使用
     持续微调; 新目标由动到静止时按颜色各发1次 SELECT_RING(0x42)
     (颜色->环位由 --task 决定, 默认 1->3, 2->2, 3->1; 之后全是数据流;
      同框多色每色仅1次, 转盘再动则清空记录, 新目标再各发1次)。
     抓取由下位机自行执行, 上位机不再发 crane_execute。
     收到 crane_done(0x43) 判定本块抓取完成 → 切下一个目标色
     (重置转盘检测, 再等转盘重新停稳), 直到顺序里所有颜色抓完 → DONE
  3) DONE     : 一轮结束, 按 n 开始下一轮 (同一顺序)

流程 (手动模式, 不指定 --order):
  WAIT_TT → STREAM (发送全部可见物块或 --only-target) , 用 g 手动抓取,
  r 重置等下一轮停稳 (保留原行为)

检测范围与 material_serial 一致: 只保留画面上方 3/5 作为 ROI,
忽略下方 (防止背景/车身干扰转盘停稳判定和物料检测)。

用法:
  python turntable_tune.py                     # 手动模式, 摄像头自动
  python turntable_tune.py --order "3 1 2"     # 自动: 按 蓝->红->黄 顺序各抓一块
  python turntable_tune.py 3 /dev/ttyUSB0 --order "2 4"
  python turntable_tune.py 3 /dev/ttyUSB0 1    # 手动 + 目标色=1红

常用选项:
  --res 320|640     分辨率 (默认320, 自动选对应相机内参)
  --min-area N      物料轮廓最小面积 (默认: 320=200, 640=800)
  --only-target     只发送目标颜色物料的坐标 (手动模式)
  --order "3 1 2"   自动抓取顺序 (颜色编号 1-6, 一轮 = 顺序长度)
  --task "123+321"  任务码, 决定 颜色->环位 映射 (前组颜色, 后组环位;
                    支持4组二维码格式, 颜色1-6/环位1-3; 默认 123+321)
  --force-settle 2.0 从未观察到转盘运动时的兜底settle秒数
  --ros / --no-ros  启用/禁用ROS2串口收发记录话题 (检测到ROS环境自动开启)
  --ros-topic NAME  ROS2话题名 (默认 /turntable_tune/serial_log)

ROS2 话题查看 (另开终端, 两个终端都要先 source ROS2 + install/setup.bash):
  ros2 topic echo /turntable_tune/serial_log   # TX发送 + RX接收 串口记录

串口自动重连: 启动时未连上(或运行中拔插/掉线)会每隔几秒自动重扫
  /dev/ttyUSB0、/dev/ttyUSB1 (通常就是 0 或 1) 及 ttyACM*, 探测到即自动连接。

按键:
  1-6      切换目标颜色 (手动模式高亮)
  r        重置转盘检测, 回到 WAIT_TT
  空格     强制标记转盘已停稳
  g        手动触发抓取: 发 crane_execute(1) (仅手动模式; 自动模式忽略)
  n        自动模式: 开始下一轮 (DONE 后或随时重开一轮)
  c        串口未连接时: 模拟收到 crane_done (手动GRAB/自动STREAM 调试用)
  s        截图   q 退出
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
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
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
COLOR_TO_RING = {1: 3, 2: 2, 3: 1}

ROI_RATIO = 3 / 5          # 保留画面上方 3/5

SERIAL_RESCAN_INTERVAL = 2.0  # 串口未连接时自动重连的扫描间隔 (秒)

# 阶段名
PHASE_WAIT = 'wait_turntable'      # 等转盘停稳 (及目标色可见)
PHASE_STREAM = 'stream'            # 发送目标色 RAWDATA, 等 crane_done 判定本块完成
PHASE_GRAB = 'grab'                # (手动模式) 等 crane_done 确认抓取完成
PHASE_DONE = 'round_done'          # 一轮完成, 等 n 开始下一轮


def parse_args(argv):
    p = argparse.ArgumentParser(description='转盘停稳检测+RAWDATA坐标发送')
    p.add_argument('camera', nargs='?', type=int, default=3,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 640), default=320)
    p.add_argument('--min-area', type=int, default=None,
                   help='物料轮廓最小面积 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true',
                   help='只发送目标颜色物料坐标 (手动模式)')
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='转盘停稳检测ROI "x y w h" (默认画面上方3/5)')
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--task', default=None,
                   help='任务码, 决定 颜色->环位 映射, 如 "123+321" 或 '
                        '"452+321+254+312" (前一组颜色, 后一组环位)')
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
    """把 turntable_tuner 的串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /turntable_tune/serial_log  (std_msgs/String)
    内容方向:
      TX ...  上位机→STM32 的指令 (RAWDATA坐标 / CRANE_EXECUTE等)
      RX ...  STM32→上位机 的响应 (car_reached / rotate_reached / crane_done)
    另开终端查看:
      ros2 topic echo /turntable_tune/serial_log
    串口未连接时 TX 也发布 (标记 SKIP), 便于用 c/g 模拟时观察流程。
    注意: 发布器只在运行本脚本的终端已 source ROS2 环境时才开启。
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
        # 节点名带 pid, 避免同机同时跑两个实例时命名冲突
        self._node = rclpy.node.Node(f'turntable_tune_serial_log_{os.getpid()}')
        self._pub = self._node.create_publisher(String, topic, 10)
        # 后台 executor 处理 discovery/graph 事件, 让订阅方能找到本发布者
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


class TurntableTuner:
    """转盘停稳检测 + RAWDATA坐标发送 (USB摄像头直连 + 串口直连)"""

    def __init__(self, args, ros_pub=None):
        self.args = args
        self.camera_index = args.camera
        # 串口 (运行时自动搜索, 这里先留空)
        self.port = args.port or ''
        self.target_color = args.color_opt
        self.order = args.order              # None=手动, list=自动顺序
        self.order_idx = 0                   # 当前自动顺序下标
        self.round_no = 1                    # 当前轮次
        # 颜色->环位 映射 (--task 未给时用默认 123+321)
        self.color_to_ring = args.task_map or COLOR_TO_RING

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

        # 像素->mm (按分辨率选内参) - 必须先建, 主点作为检测器准心
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], material_diameter_mm=50.0,
        )

        # 检测器: 准心 = 相机主点(converter cx/cy), 不再用 ROI 中心
        # (像素->mm 原点就是主点, 让 offset/十字准星与 mm 坐标同源)
        self.detector = MaterialDetector(config={
            'center_x': self.converter.cx,
            'center_y': self.converter.cy,
            'roi': self.detect_roi,
            'min_area': args.min_area,
        })

        # 转盘停稳检测器 (默认统计上3/5区域)
        self.tt = TurntableMonitor(config={
            'stable_frames_required': 10,
            'settle_delay': 0.3,
            'force_settle_timeout': args.force_settle,
            'roi': list(args.roi) if args.roi else self.detect_roi,
        })

        # ---- 串口: 手动指定优先; 未指定 / 打开失败时自动搜索 USB 串口 ----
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
                    print(f'✅ 串口自动搜索成功: {port} '
                          f'(无需手动输入 USB 编号)')
                    break
            if self.stm32 is None:
                self.port = args.port or (devs[0] if devs else '')
                self.stm32 = STM32Protocol(
                    port=self.port or '/dev/ttyUSB0', baud=115200)
                if devs:
                    print(f'❌ 无法打开串口: {", ".join(devs)}')
                print('⚠️  未连接串口 (自动模式可用 c/g 键模拟信号调试)')

        # 状态
        self.phase = PHASE_WAIT
        self.settled = False          # 转盘是否已停稳
        self._force_settle = False    # 空格强制: 等 monitor 内部也确认停稳后解除
        self.last_mm = None
        self.last_dist = 0.0
        self.send_count = 0
        self.grab_count = 0
        self.start_time = time.time()
        self._stream_reason = ''      # 状态提示
        self._cur_target_color = self.target_color  # 自动模式下当前目标色
        self._last_serial_scan = 0.0  # 串口自动重连上次扫描时刻
        self._selected_colors = set()  # 本轮已发SELECT_RING的颜色(每色1次)

        if self.order is not None:
            self._cur_target_color = self.order[self.order_idx]

        # ROS2 串口收发记录发布器 (可选, 默认 None)
        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        """把串口接收事件(响应)接到 RX 日志发布 (ROS2 发布器启用时)"""
        if self.ros_pub is None:
            return
        self.stm32.on_car_reached = lambda: self._pub_rx(
            'car_reached (0x39) 车体移动到位')
        self.stm32.on_rotate_reached = lambda: self._pub_rx(
            'rotate_reached (0x40) 旋转到位')
        self.stm32.on_crane_done = lambda: self._pub_rx(
            'crane_done (0x43) 塔吊动作完成')

    def _auto_reconnect_serial(self):
        """串口未连接时周期性重扫 ttyUSB*/ttyACM* 并自动重连

        重连候选优先用当前真实存在的设备, 找不到时兜底
        /dev/ttyUSB0、/dev/ttyUSB1 (及 ttyACM0/1), 探测成功即自动连上。
        只在本函数内扫描, 主循环每帧调用但由间隔限流。
        """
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
                self.stm32.disconnect()      # 清掉可能残留的打开句柄/线程
                self.stm32.port = port
                if self.stm32.connect():
                    self.port = port
                    self._bind_serial_callbacks()
                    print(f'✅ 串口已自动重连: {port}')
                    break
            except Exception:
                continue

    def _pub_tx(self, cmd, detail, ok):
        """把一条串口发送记录(TX)发布到 ROS2 话题 (未启用时无操作)"""
        pub = getattr(self, 'ros_pub', None)
        if pub is None:
            return
        status = 'SENT' if ok else 'SKIP(serial off)'
        pub.publish(f'TX {cmd} {detail} -> {status}')

    def _pub_rx(self, text):
        """把一条串口接收记录(RX)发布到 ROS2 话题 (未启用时无操作)"""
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
            self.stm32.rawdata_send(x_i, y_i, target_index)
            self.send_count += 1
            ok = True
        print(f'📤 RAWDATA (0x33) x={x_i} y={y_i} target_index={target_index} '
              f'{"SENT" if ok else "SKIP(serial off)"}')
        self._pub_tx('RAWDATA',
                     f'x={x_i} y={y_i} target_index={target_index} (0x33)', ok)

    def _send_select_ring(self, ring_pos):
        """发送 SELECT_RING(0x42) 选环指令 (告知下位机目标环位)"""
        ok = False
        if self.stm32.is_connected:
            self.stm32.select_ring(ring_pos)
            ok = True
        print(f'📤 SELECT_RING (0x42) ring={ring_pos} '
              f'{"SENT" if ok else "SKIP(serial off)"}')
        self._pub_tx('SELECT_RING', f'ring={ring_pos} (0x42)', ok)

    def _send_rawdata_with_ring(self, x, y, z, color_id):
        """发送 RAWDATA; 本轮首次出现的颜色补发1次 SELECT_RING

        颜色编号 -> 环位 由 --task 决定 (默认 1->3, 2->2, 3->1)。
        用已发颜色集合去重: 同框多色时每个颜色各发1次, 之后全是 RAWDATA,
        不会因多色锁存翻转而每帧狂发; 新目标(清空集合后)再各发1次。
        """
        ring = self.color_to_ring.get(color_id)
        self._send_rawdata(x, y, z, target_index=ring or 0)
        if ring is None:
            if color_id not in self._selected_colors:
                print(f'⚠️  颜色 {color_id} 无环位映射 '
                      f'(color_to_ring={self.color_to_ring}), 不发 SELECT_RING')
                self._selected_colors.add(color_id)
            return
        if color_id not in self._selected_colors:
            self._send_select_ring(ring)
            self._selected_colors.add(color_id)

    # ---------------- 视觉 ----------------

    def _mat_xyz(self, contour):
        """轮廓 -> (x,y,z) mm (水平像素宽度估深度, 同 material_serial)"""
        if contour is None or len(contour) < 5:
            return None
        return self.detector.contour_width_to_mm(contour, self.converter)

    def _find_color(self, frame, color_id):
        """画面中找指定颜色的物块 (面积最大者), 无则 None"""
        if color_id not in COLOR_NAMES:
            return None
        return self.detector.find_target(frame, color_id)

    # ---------------- 各阶段 ----------------

    def step_wait(self, frame):
        """WAIT_TT: 等转盘由动到静 settle (转盘重新转动时会自动回到本阶段)

        自动模式: 还需当前目标色物块可见才进 STREAM;
                  目标色不可见则继续等下一轮停稳 (不发送)。
        """
        stopped = self.tt.update(frame)

        if not stopped:
            self._stream_reason = 'turntable still moving...'
            return

        # 转盘已 settle
        self.settled = True

        if self.order is not None:
            # 自动模式: 目标色可见才发送
            color = self._cur_target_color
            mat = self._find_color(frame, color)
            if mat is None:
                self._stream_reason = (
                    f'settled, waiting {COLOR_NAMES[color]}({color}) visible...'
                )
                return
            self._stream_reason = (
                f'{COLOR_NAMES[color]}({color}) visible, start streaming'
            )
            print(f'✅ 转盘停稳且 {COLOR_NAMES[color]}({color}) 可见, '
                  f'开始发送 (RAWDATA)')
            self._enter_stream()
            return

        # 手动模式: settle 即开始发送 (新目标出现, 清空选环记录)
        self._selected_colors = set()
        self.phase = PHASE_STREAM
        print('✅ 转盘已停稳, 开始持续发送物料坐标 (RAWDATA)')

    def step_stream(self, frame):
        """STREAM: 持续发送目标物块 RAWDATA (转盘停稳期间)

        - 手动模式: 发送全部可见物块 (或 --only-target), 用 g 手动抓取
        - 自动模式: 只发当前目标色; 抓取由下位机自行执行, 收到
          crane_done(0x43) 即判定本块完成并推进下一个目标色
        - 一直发送, 不因转盘移动而停止;
          转盘由动到静(新目标停稳)时清空选环记录, 对新目标补发1次 SELECT_RING
        """
        # 转盘状态只用于判断"新目标停稳", 不因移动而停止发送
        stopped = self.tt.update(frame)
        if stopped:
            if not self.settled:
                # 由动到静: 新目标停稳, 允许重新各发1次 SELECT_RING
                self.settled = True
                self._selected_colors = set()
                self._stream_reason = 'turntable stopped -> resend SELECT_RING'
        else:
            self.settled = False

        # 选择要发送的物料
        mats = []
        if self.order is not None:
            # 自动模式: 只发当前目标色 (被夹爪短暂遮挡时可能 None, 跳过该帧发送)
            color = self._cur_target_color
            mat = self._find_color(frame, color)
            if mat is not None:
                mats = [mat]
        else:
            mats = self.detector.detect_all(frame)
            if self.args.only_target:
                mats = [m for m in mats
                        if m['color_id'] == self.target_color]

        # 逐块换算坐标并发送
        for m in mats:
            xyz = self._mat_xyz(m['contour'])
            if xyz is None:
                continue
            x, y, z = xyz
            self._send_rawdata_with_ring(x, y, z, m['color_id'])
            self.last_mm = (x, y, z)
            self.last_dist = (x ** 2 + y ** 2) ** 0.5

        # 自动模式: 由下位机自行抓取, 回传 crane_done 即判定本块抓取完成
        # (先发完本帧坐标; 即使目标被夹爪遮挡也应判定完成)
        if self.order is not None and self.stm32.is_crane_done:
            self._stream_reason = 'crane_done received, block grabbed'
            self._on_crane_grab_done()

    def step_grab(self, frame):
        """GRAB(手动模式): 等 crane_done(0x43) -> 复位回 WAIT

        手动模式按 g 发 crane_execute(1) 后进入本阶段等抓取完成。
        GRAB 期间不喂转盘检测(夹爪/小车运动会污染帧差), 等 crane_done。
        串口未连接时 is_crane_done 由 c 键模拟置位。
        """
        if not self.stm32.is_crane_done:
            self._stream_reason = 'waiting crane_done...'
            return
        self._on_crane_grab_done()

    def _on_crane_grab_done(self):
        """收到 crane_done 后的流程推进 (手动/自动共用)

        手动模式: 复位等下一轮停稳;
        自动顺序: 推进到下一个目标色, 全部抓完则进入 DONE。
        """
        self.stm32.is_crane_done = False
        self.grab_count += 1

        # 手动模式: 无抓取顺序, 抓完直接复位
        if self.order is None:
            print(f'🤏 抓取完成 #{self.grab_count}, 复位等待转盘下一轮停稳')
            self._reset_after_crane_done()
            return

        grabbed = self._cur_target_color
        print(f'🤏 抓取完成 #{self.grab_count}: '
              f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')

        # 推进自动顺序
        self.order_idx += 1
        if self.order_idx >= len(self.order):
            self._stream_reason = f'round {self.round_no} complete'
            print(f'🎉 第 {self.round_no} 轮抓取完成, 按 n 开始下一轮')
            self.phase = PHASE_DONE
            self.settled = False
            return

        self._cur_target_color = self.order[self.order_idx]
        self._stream_reason = (
            f'next target: '
            f'{COLOR_NAMES[self._cur_target_color]}'
            f'({self._cur_target_color})'
        )
        print(f'➡️  下一目标: {COLOR_NAMES[self._cur_target_color]}'
              f'({self._cur_target_color})')
        # 收到 crane_done: 重置转盘检测, 等下一次 动→静 settle
        self._reset_after_crane_done()

    def _reset_after_crane_done(self):
        """收到 crane_done 后的复位: 重置转盘检测, 继续发送 (不停发)"""
        self.tt.reset()
        self.phase = PHASE_STREAM
        self.settled = False
        self._force_settle = False
        self._selected_colors = set()
        self._stream_reason = 'crane_done -> keep streaming...'


    def _enter_stream(self):
        """自动模式从 WAIT 进入 STREAM: 清 crane_done 残留后开始等

        新目标由动到静止, 清空选环记录 → 首帧对当前目标发1次 SELECT_RING,
        之后只发 RAWDATA 数据流。
        """
        self.stm32.is_crane_done = False
        self._selected_colors = set()
        self.phase = PHASE_STREAM

    def _do_grab(self, connected):
        """手动模式: 发 crane_execute(1) 抓取指令并进入 GRAB 状态

        (自动模式不再发抓取指令, 由下位机自行抓取, 仅以 crane_done 推进)
        """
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

        # 转盘状态
        self.tt.draw_overlay(display)

        # 物料检测 + 坐标标注
        mats = self.detector.detect_all(frame)
        if mats:
            highlight = None
            if self.order is not None:
                highlight = self._cur_target_color
            elif not self.args.only_target:
                highlight = self.target_color
            self.detector.draw_overlay(display, mats, highlight)
            self._draw_xyz_labels(display, mats)

        color_bgr = COLOR_BGR.get(self._cur_target_color, (255, 255, 255))
        mode = ('AUTO' if self.order is not None else 'MANUAL')
        cv2.putText(display, f'[{mode}] phase={self.phase}',
                    (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

        if self.order is not None:
            seq = ' '.join(str(c) for c in self.order)
            cv2.putText(display,
                        f'order[{self.order_idx+1}/{len(self.order)}]: {seq} '
                        f'round={self.round_no}',
                        (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        color_bgr, 2)
            cv2.putText(display,
                        f'target: {COLOR_NAMES.get(self._cur_target_color, "?")}'
                        f'({self._cur_target_color})',
                        (10, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        color_bgr, 1)

        if self._stream_reason:
            cv2.putText(display, self._stream_reason, (10, 86),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)

        if self.last_mm is not None:
            cv2.putText(display,
                        f'last=({self.last_mm[0]:.0f},{self.last_mm[1]:.0f},'
                        f'{self.last_mm[2]:.0f})mm d={self.last_dist:.0f}mm',
                        (10, self.height - 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} sent={self.send_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 230, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        return display

    def _draw_xyz_labels(self, display, materials):
        """在每个物料轮廓下方绘制 (x,y,z)mm 三维坐标"""
        for m in materials:
            xyz = self._mat_xyz(m['contour'])
            if xyz is None:
                continue
            x, y, z = xyz
            color_bgr = COLOR_BGR.get(m['color_id'], (255, 255, 255))
            xr, yr, _wr, hr = cv2.boundingRect(m['contour'])
            ty = min(self.height - 4, yr + hr + 16)
            cv2.putText(display, f'({x:.0f},{y:.0f},{z:.0f})mm',
                        (xr, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (0, 0, 0), 3)
            cv2.putText(display, f'({x:.0f},{y:.0f},{z:.0f})mm',
                        (xr, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        color_bgr, 1)

    # ---------------- 主循环 ----------------

    def reset_wait(self):
        """回到 WAIT_TT 并重置转盘检测"""
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self._stream_reason = 'waiting turntable stop...'
        self.tt.reset()
        print('↺ 已重置, 回到 wait_turntable (等待转盘重新停稳)')

    def start_next_round(self):
        """自动模式: 开始下一轮 (顺序从头再来)"""
        self.order_idx = 0
        self.round_no += 1
        self._cur_target_color = self.order[0]
        self.tt.reset()
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self._stream_reason = f'round {self.round_no} start, waiting stop...'
        print(f'🔄 开始第 {self.round_no} 轮: '
              f'{" -> ".join(f"{COLOR_NAMES[c]}({c})" for c in self.order)}')

    def run(self):
        if self.order is not None:
            mode_desc = ('自动顺序: ' + ' -> '.join(
                f'{COLOR_NAMES[c]}({c})' for c in self.order))
        else:
            mode_desc = (f'手动模式, 目标色: '
                         f'{COLOR_NAMES[self.target_color]}'
                         f'({self.target_color})')
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ ROI: 上方 {self.roi_h}px (3/5), {mode_desc}')
        print(f'✅ 坐标原点: 相机主点 '
              f'({self.converter.cx:.1f},{self.converter.cy:.1f})px')
        print('等转盘停稳 -> 持续发送 RAWDATA 坐标, 按 q 退出')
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

            # 串口未连接时自动重扫 /dev/ttyUSB0|1 ... 并重连 (内部限流)
            self._auto_reconnect_serial()

            # 阶段分发
            if self.phase == PHASE_WAIT:
                self.step_wait(frame)
            elif self.phase == PHASE_STREAM:
                self.step_stream(frame)
            elif self.phase == PHASE_GRAB:
                self.step_grab(frame)
            # PHASE_DONE: 不动作, 等按键

            display = self.draw(frame)
            cv2.imshow('Turntable Wait -> RAWDATA stream', display)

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
                if self.phase == PHASE_DONE and self.order is not None:
                    self.start_next_round()
                else:
                    self.reset_wait()
            elif key == ord(' '):
                if not self.settled:
                    self.settled = True
                    self.phase = PHASE_STREAM
                    self._force_settle = True
                    if self.order is not None:
                        self.stm32.is_crane_done = False
                    print('→ 强制标记转盘已停稳 '
                          '(等待转盘确认静止后开始发送)')
            elif key == ord('g'):
                connected = self.stm32.is_connected
                if self.order is not None:
                    # 自动模式: 抓取由下位机自行执行, 不再发 crane_execute
                    if self.phase == PHASE_STREAM:
                        if connected:
                            print('ℹ️  自动模式由下位机自行抓取, '
                                  '等待其回传 crane_done...')
                        else:
                            print('🔧 模拟本块抓取完成 (串口未连接, '
                                  '同 c 键: 置位 crane_done)')
                            self.stm32.is_crane_done = True
                    elif self.phase == PHASE_GRAB:
                        print('⏳ 已在等待 crane_done (未连串口按 c 模拟)')
                    elif self.phase == PHASE_WAIT:
                        print('⚠️  尚未进入数据流, 无法抓取 (先等转盘停稳)')
                elif self.phase == PHASE_STREAM:
                    # 手动模式: 发抓取并进 GRAB, 收到 crane_done 后才复位
                    self._do_grab(connected)
                elif self.phase == PHASE_GRAB:
                    print('⏳ 已在等待 crane_done (未连串口按 c 模拟)')
                else:
                    print('⚠️  尚未进入数据流, 无法抓取 (先等转盘停稳)')
            elif key == ord('n') and self.order is not None:
                self.start_next_round()
            elif key == ord('c') and not self.stm32.is_connected:
                # 模拟 crane_done: 手动GRAB 或 自动STREAM(由crane_done推进)
                if self.phase == PHASE_GRAB or (
                        self.phase == PHASE_STREAM and self.order is not None):
                    print('🔧 模拟收到 crane_done (串口未连接)')
                    self._pub_rx('crane_done (0x43) [c键模拟, 串口未连接]')
                    self.stm32.is_crane_done = True
            elif ord('1') <= key <= ord('6') and self.order is None:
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

    # ROS2 串口收发记录发布器 (可选): 显式 --ros 或检测到ROS2环境时自动开启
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
            print('   请先在运行本脚本的终端 source ROS2:')
            print('   source /opt/ros/<版本>/setup.bash && '
                  'source ~/project_ws/install/setup.bash')
        print('ℹ️  未启用 ROS2 话题 (运行本脚本的终端没有 ROS2 环境, '
              '加 --ros 可强制启用)')

    tuner = None
    try:
        tuner = TurntableTuner(args, ros_pub=ros_pub)
        tuner.run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
