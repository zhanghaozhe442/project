#!/usr/bin/env python3
"""
圆环放置调参工具 - 依次与 1/2/3 号圆环对齐, 等放置完成切下一个

流程 (一次只对一号环):
  1) 发 SELECT_RING(1) 告知下位机目标环
  2) 每帧用 RingDetector 检测各环圆心, 像素偏移转 mm 后发 CIRCLE_CENTRE
     数据流 (对每个可见环各发一帧; 目标环缺失退回2号环; 带 stable 标志)
  3) 收到 crane_done(0x43) → 该环放置完成 → 发 SELECT_RING(2) ...
  4) 3 号环也 crane_done → DONE

移动不需要管理: 上位机只发 SELECT_RING + CIRCLE_CENTRE, 不发 MOVE 指令,
实际对准/移动由下位机自行完成。

用法:
    python test/ring_place_tune.py
    python test/ring_place_tune.py --camera 0 --res 640
    python test/ring_place_tune.py 0 /dev/ttyUSB0

按键:
    q        退出
    s        截图
    c        串口未连接时: 模拟收到 crane_done
    r        从 1 号环重新开始
   空格      强制标记当前环完成 (同 c, 但无论串口是否连接)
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

RING_SEQUENCE = (1, 2, 3)          # 依次放置的圆环号

SERIAL_RESCAN_INTERVAL = 2.0        # 串口未连接时自动重连扫描间隔 (秒)
SELECT_RING_REPEAT = 10             # SELECT_RING 连发帧数 (防丢包)

PHASE_ALIGN = 'align'              # 对齐目标环: 发 CIRCLE_CENTRE, 等 crane_done
PHASE_DONE = 'done'                # 1/2/3 全部放置完成

SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}


def parse_args(argv):
    p = argparse.ArgumentParser(description='圆环放置: SELECT_RING + CIRCLE_CENTRE')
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
    """依次与 1/2/3 号圆环对齐并等待放置完成"""

    def __init__(self, args, ros_pub=None):
        self.args = args
        self.port = args.port or ''
        self.ring_seq = list(RING_SEQUENCE)
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.place_count = 0
        self.cc_count = 0
        self.send_count = 0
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
                print('⚠️  未连接串口 (可用 c/空格 键模拟 crane_done 调试)')

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        """串口接收事件 → ROS2 RX 日志"""
        if self.ros_pub is None:
            return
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

    def _send_circle_centre(self, ox, oy, ring_id, stable):
        """发 CIRCLE_CENTRE(0x31): 圆心偏移(mm) + 环号 + stable 标志"""
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        ok = False
        if self.stm32.is_connected:
            self.stm32.circle_centre_send(ox_i, oy_i, int(ring_id), int(stable))
            self.cc_count += 1
            ok = True
        self._pub_tx('CIRCLE_CENTRE',
                     f'ox={ox_i} oy={oy_i} ring={ring_id} '
                     f'stable={stable} (0x31)', ok)

    # ---------------- 视觉 ----------------

    def _detect_slots(self, result):
        """检测结果 → 固定ID跟踪 → 每环 (x,y)mm; 返回 slot_mm"""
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
                slot_mm[t['slot_id']] = (mm[0], mm[1])
        return slot_mm

    def _target_xy(self, slot_mm):
        """取目标环坐标, 缺失退回 2 号环; 都缺失返回 (None, None)"""
        for rid in (self.target_ring, 2):
            if rid in slot_mm:
                return slot_mm[rid]
        return None, None

    # ---------------- 阶段 ----------------

    def step_align(self, result):
        """对齐目标环: 每帧发 CIRCLE_CENTRE 数据流, 等 crane_done"""
        slot_mm = self._detect_slots(result)
        stable = 1 if result.get('stable') else 0

        valid = [r for r in (1, 2, 3) if r in slot_mm]
        for rid in valid:
            rx, ry = slot_mm[rid]
            self._send_circle_centre(rx, ry, rid, stable)

        # 目标环缺失 → 退回 2 号环坐标发送 (与 task_manager 一致)
        if self.target_ring not in valid:
            rx, ry = self._target_xy(slot_mm)
            if rx is not None:
                self._send_circle_centre(rx, ry, self.target_ring, stable)
                self._stream_reason = (
                    f'ring{self.target_ring} 缺失, 退回2号环 '
                    f'vis={valid} stable={stable}')
            else:
                self._stream_reason = (
                    f'waiting ring{self.target_ring} visible...')
        else:
            self._stream_reason = (
                f'ring{self.target_ring} align: '
                f'vis={valid} stable={stable}')

        tx, ty = self._target_xy(slot_mm)
        if tx is not None:
            self.last_mm = (tx, ty)

        if self.stm32.is_crane_done:
            self._on_place_done()

    def _on_place_done(self):
        """收到 crane_done: 当前环完成, 切下一个环 (或 DONE)"""
        self.stm32.is_crane_done = False
        self.place_count += 1
        print(f'✅ 环{self.target_ring} 放置完成 (#{self.place_count})')

        self.ring_idx += 1
        if self.ring_idx >= len(self.ring_seq):
            self.phase = PHASE_DONE
            self._stream_reason = 'all rings done'
            print('🎉 1/2/3 号圆环全部放置完成')
            return

        self.target_ring = self.ring_seq[self.ring_idx]
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.slot_tracker.reset()
        self._send_select_ring(self.target_ring)
        self._stream_reason = f'switch to ring{self.target_ring}'
        print(f'➡️  切换到环{self.target_ring}, 发 SELECT_RING')

    def restart(self):
        """从 1 号环重新开始"""
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.slot_tracker.reset()
        self._send_select_ring(self.target_ring)
        self._stream_reason = f'restart: ring{self.target_ring}'
        print('🔄 重新开始: 环1')

    # ---------------- 绘制 ----------------

    def draw(self, frame, result):
        display = frame.copy()
        self.detector.draw_overlay(display, result)

        cv2.putText(display,
                    f'[PLACE] ring={self.target_ring}/3 '
                    f'phase={self.phase} done={self.place_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    SLOT_COLORS.get(self.target_ring, (255, 255, 255)), 2)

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
                    f'{ser} CC={self.cc_count} placed={self.place_count}',
                    (self.width - 250, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 圆环序列: {self.ring_seq} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        print('✅ 只发 SELECT_RING + CIRCLE_CENTRE, 移动由下位机自行处理')
        print('等 crane_done 切下一环, 按 q 退出')
        print('-' * 60)

        self._send_select_ring(self.target_ring)
        self._stream_reason = f'ring{self.target_ring} align'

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
            # PHASE_DONE: 不动作, 等按键/退出

            display = self.draw(frame, result)
            cv2.imshow('Ring Place (SELECT_RING + CIRCLE_CENTRE)', display)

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
            elif key in (ord('c'), ord(' ')):
                if self.phase == PHASE_ALIGN:
                    print('🔧 模拟收到 crane_done')
                    self._pub_rx('crane_done (0x43) [按键模拟]')
                    self._on_place_done()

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
