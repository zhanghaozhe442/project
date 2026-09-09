#!/usr/bin/env python3
"""
转盘停稳检测 + RAWDATA 坐标发送测试脚本 (可自动按颜色顺序抓取)

坐标原点与 material_serial 保持一致: 像素→mm 使用 CoordConverter 相机
内参主点(cx,cy)为原点, 检测准心也设在主点上, 不再使用 ROI 中心。

流程 (自动顺序模式, 指定 --order):
  1) WAIT_TT : 转盘由动到静 settle 后, 且画面能看到当前目标色物块
  2) STREAM   : 只发送当前目标色的 RAWDATA(0x33) (x,y,z) 给 STM32
     持续微调; 收到下位机 car_reached(0x39) 或超时(approach) → 发
     crane_execute(1) 抓取
  3) GRAB     : 等 crane_done(0x43) → 本块抓取完成 → 切下一个目标色
     (重置转盘检测, 再等转盘重新停稳), 直到顺序里所有颜色抓完 → DONE
  4) DONE     : 一轮结束, 按 n 开始下一轮 (同一顺序)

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
  --approach-s 6.0  自动模式: 进入STREAM后等待car_reached的超时秒数, 超时强抓
  --force-settle 2.0 从未观察到转盘运动时的兜底settle秒数
  --ros / --no-ros  启用/禁用ROS2串口收发记录话题 (检测到ROS环境自动开启)
  --ros-topic NAME  ROS2话题名 (默认 /turntable_tune/serial_log)

ROS2 话题查看 (另开终端, 先 source ROS2 + install/setup.bash):
  ros2 topic echo /turntable_tune/serial_log   # TX发送 + RX接收 串口记录

按键:
  1-6      切换目标颜色 (手动模式高亮)
  r        重置转盘检测, 回到 WAIT_TT
  空格     强制标记转盘已停稳
  g        手动触发抓取: 手动模式=发crane_execute(1);
           自动模式=跳过等car_reached立即抓取 (调试用)
  n        自动模式: 开始下一轮 (DONE 后或随时重开一轮)
  c        自动模式且串口未连接时: 模拟收到 crane_done (调试用)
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

ROI_RATIO = 3 / 5          # 保留画面上方 3/5

# 阶段名
PHASE_WAIT = 'wait_turntable'      # 等转盘停稳 (及目标色可见)
PHASE_STREAM = 'stream'            # 发送目标色 RAWDATA, 等 car_reached
PHASE_GRAB = 'grab'                # 等 crane_done 确认抓取完成
PHASE_DONE = 'round_done'          # 一轮完成, 等 n 开始下一轮


def parse_args(argv):
    p = argparse.ArgumentParser(description='转盘停稳检测+RAWDATA坐标发送')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 640), default=320)
    p.add_argument('--min-area', type=int, default=None,
                   help='物料轮廓最小面积 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true',
                   help='只发送目标颜色物料坐标 (手动模式)')
    p.add_argument('--roi', type=float, nargs=4, default=None,
                   help='转盘停稳检测ROI "x y w h" (默认画面上方3/5)')
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--approach-s', type=float, default=6.0,
                   help='自动模式STREAM等待car_reached超时(秒), 超时强抓')
    p.add_argument('--force-settle', type=float, default=2.0,
                   help='从未观察到转盘运动时的兜底settle秒数 (默认2.0)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口发送记录到ROS2话题 (默认: 检测到ROS环境自动开启)')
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
        self._topic = topic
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
        self.port = args.port or '/dev/ttyUSB0'
        self.target_color = args.color_opt
        self.order = args.order              # None=手动, list=自动顺序
        self.order_idx = 0                   # 当前自动顺序下标
        self.round_no = 1                    # 当前轮次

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

        # 串口
        self.stm32 = STM32Protocol(port=self.port, baud=115200)
        if self.stm32.connect():
            print(f'✅ 串口已连接: {self.port}')
        else:
            print(f'⚠️  串口连接失败: {self.port} '
                  f'(自动模式可用 c/g 键模拟信号调试)')

        # 状态
        self.phase = PHASE_WAIT
        self.settled = False          # 转盘是否已停稳
        self._force_settle = False    # 空格强制: 等 monitor 内部也确认停稳后解除
        self.last_mm = None
        self.last_dist = 0.0
        self.send_count = 0
        self.grab_count = 0
        self.start_time = time.time()
        self._approach_t0 = 0.0       # 进入 STREAM 时刻 (超时强抓计时)
        self._target_seen = False     # 本次STREAM会话是否见过目标色
        self._stream_reason = ''      # 状态提示
        self._cur_target_color = self.target_color  # 自动模式下当前目标色

        if self.order is not None:
            self._cur_target_color = self.order[self.order_idx]

        # ROS2 串口收发记录发布器 (可选, 默认 None)
        self.ros_pub = ros_pub
        if ros_pub is not None:
            # 串口接收线程里产生的响应 → 实时发布 RX 记录
            self.stm32.on_car_reached = lambda: self._pub_rx(
                'car_reached (0x39) 车体移动到位')
            self.stm32.on_rotate_reached = lambda: self._pub_rx(
                'rotate_reached (0x40) 旋转到位')
            self.stm32.on_crane_done = lambda: self._pub_rx(
                'crane_done (0x43) 塔吊动作完成')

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

    def _send_rawdata(self, x, y, z):
        """发送 RAWDATA(0x33) 三维坐标帧 (与 material_serial 一致)"""
        x_i, y_i, z_i = clamp_int16(x), clamp_int16(y), clamp_int16(z)
        ok = False
        if self.stm32.is_connected:
            self.stm32.rawdata_send(x_i, y_i, z_i)
            self.send_count += 1
            ok = True
        self._pub_tx('RAWDATA',
                     f'x={x_i} y={y_i} z={z_i}mm (0x33)', ok)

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

        # 手动模式: settle 即开始发送
        self.phase = PHASE_STREAM
        self._approach_t0 = time.time()
        print('✅ 转盘已停稳, 开始持续发送物料坐标 (RAWDATA)')

    def step_stream(self, frame):
        """STREAM: 持续发送目标物块 RAWDATA (转盘停稳期间)

        - 手动模式: 发送全部可见物块 (或 --only-target)
        - 自动模式: 只发当前目标色; 收到 car_reached(或超时) 后抓取
        - 转盘重新转动(update 返回 False) → 自动回 WAIT 停止发送
        """
        stopped = self.tt.update(frame)
        if not stopped:
            if self._force_settle:
                return
            self._back_to_wait()
            return
        self._force_settle = False

        # 选择要发送的物料
        mats = []
        if self.order is not None:
            # 自动模式: 只发当前目标色 (被夹爪短暂遮挡时可能 None, 跳过该帧发送)
            color = self._cur_target_color
            mat = self._find_color(frame, color)
            if mat is not None:
                mats = [mat]
                self._target_seen = True   # 本次STREAM会话见过目标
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
            self._send_rawdata(x, y, z)
            self.last_mm = (x, y, z)
            self.last_dist = (x ** 2 + y ** 2) ** 0.5

        # 自动抓取判定 (先发完本帧坐标再抓, 避免RAWDATA跟在抓取后;
        # car_reached 即使目标被遮挡也应抓; 超时强抓需本会话见过目标)
        if self.order is not None:
            self._auto_grab_check(frame)

    def _auto_grab_check(self, frame):
        """自动模式: 收到 car_reached 或超时 -> 发抓取指令进 GRAB

        - car_reached: 下位机已对准, 立即抓 (即使目标被夹爪短暂遮挡)
        - 超时(approach_s)强抓: 只在本次STREAM会话里见过目标时才抓,
          避免一直看不到目标却空抓。
        """
        connected = self.stm32.is_connected

        do_grab = False
        if connected and self.stm32.is_car_reached:
            do_grab = True
            reason = '收到 car_reached'
        elif (time.time() - self._approach_t0
              >= self.args.approach_s):
            if self._target_seen:
                do_grab = True
                reason = f'approach 超时({self.args.approach_s}s)'
                if connected:
                    reason += ', 强制抓取'
                else:
                    reason += ', 模拟抓取'
            else:
                self._stream_reason = (
                    f'approach 超时但从未见到目标色, 不抓 (等待/复位)'
                )
                self._back_to_wait()
                return

        if do_grab:
            self._stream_reason = reason
            self._do_grab(connected)

    def step_grab(self, frame):
        """GRAB: 等 crane_done 确认抓取完成 -> 下一个目标色或 DONE

        串口未连接时 is_crane_done 由 c 键模拟置位。
        """
        # GRAB 期间不喂转盘检测(夹爪/小车运动会污染帧差), 等 crane_done
        done = self.stm32.is_crane_done

        if not done:
            self._stream_reason = 'waiting crane_done...'
            return

        self.stm32.is_crane_done = False
        self.grab_count += 1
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
        # 干净一轮: 重置转盘检测, 等下一次 动→静 settle
        self.tt.reset()
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False

    def _enter_stream(self):
        """自动模式从 WAIT 进入 STREAM: 清 car_reached 后开始等"""
        self.stm32.is_car_reached = False
        self._target_seen = False
        self.phase = PHASE_STREAM
        self._approach_t0 = time.time()

    def _do_grab(self, connected):
        """发 crane_execute(1) 抓取指令并进入 GRAB 状态"""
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
        self._pub_tx('CRANE_EXECUTE', f'action=1', connected)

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

    def _back_to_wait(self, print_msg=True):
        """回到 WAIT_TT (抓完一个后等转盘重新停稳 / 转盘又动了)"""
        if self.phase == PHASE_WAIT:
            return
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self._stream_reason = 'waiting turntable stop...'
        if print_msg:
            print('↺ 回到 wait_turntable (停止发送)')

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
                    self._approach_t0 = time.time()
                    self._target_seen = False
                    if self.order is not None:
                        self.stm32.is_car_reached = False
                    print('→ 强制标记转盘已停稳 '
                          '(等待转盘确认静止后开始发送)')
            elif key == ord('g'):
                connected = self.stm32.is_connected
                if self.order is not None:
                    # 自动模式: 跳过 car_reached 立即抓取 (调试)
                    if self.phase == PHASE_STREAM:
                        self._stream_reason = '手动 g: 立即抓取'
                        print('🔄 手动触发抓取 (跳过 car_reached)')
                        self._do_grab(connected)
                    elif self.phase == PHASE_WAIT:
                        print('⚠️  尚未进入数据流, 无法抓取 (先等转盘停稳)')
                elif connected:
                    print('🔄 手动发送塔吊抓取 (crane_execute 1)')
                    self.stm32.crane_execute(1)
                else:
                    print('⚠️  串口未连接, 无法发送抓取指令')
            elif key == ord('n') and self.order is not None:
                self.start_next_round()
            elif key == ord('c') and self.order is not None \
                    and not self.stm32.is_connected:
                if self.phase == PHASE_GRAB:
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
            print(f'   请先执行: source /opt/ros/${{ROS_DISTRO}}/setup.bash '
                  f'再运行本脚本')
        print('ℹ️  未启用 ROS2 话题 (运行本脚本的终端没有 ROS2 环境)')
        print(f'   --ros 强制启用 (需先 source ROS2)')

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
