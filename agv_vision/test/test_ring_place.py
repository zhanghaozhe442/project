#!/usr/bin/env python3
"""圆环放置串口流程测试 - 摄像头实时检测 1/2/3 号圆环, 依次发坐标等 crane_done

流程 (一次只对一号环, 帧格式见 serial_protocol.py):
  1) 摄像头实时检测圆环, 跟踪出物理环号 1/2/3
  2) 每帧把当前目标环的圆心偏移发 CIRCLE_CENTRE(0x31) 数据流
     (目标环不可见时退回 2 号环坐标; 都不可见则不发, 继续等)
  3) 收到 crane_done(0x43) → 切 2 号环, 再发坐标
  4) 3 号环也 crane_done → DONE

本脚本只发 CIRCLE_CENTRE(+(可选)SELECT_RING), 不发 MOVE;
实际对准/移动/抓放由下位机自行完成。

用法:
    python test/test_ring_place.py
    python test/test_ring_place.py /dev/ttyUSB0
    python test/test_ring_place.py --camera 0 --res 640 --port /dev/ttyUSB0
    python test/test_ring_place.py --timeout 60

按键:
    q        退出
    s        截图
    c/空格   串口未连接时: 模拟收到 crane_done (切下一环)
    r        从 1 号环重新开始
"""

import argparse
import os
import sys
import time

import cv2
from headless_tools import add_video_arguments, validate_video_arguments, VideoOutput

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

INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

RING_SEQUENCE = (1, 2, 3)
SERIAL_RESCAN_INTERVAL = 2.0
SELECT_RING_REPEAT = 10
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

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
    p.add_argument('--timeout', type=float, default=0.0,
                   help='单环等待 crane_done 超时秒数, 0=不限 (默认0)')
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    add_video_arguments(p)
    args = p.parse_args(argv)
    validate_video_arguments(args, p)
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


class RingPlaceTest:
    """摄像头检测圆环 → 依次发 1/2/3 坐标 → 等 crane_done"""

    def __init__(self, args):
        self.args = args
        self.ring_seq = list(RING_SEQUENCE)
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.place_count = 0
        self.cc_count = 0
        self.last_mm = None
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0

        self.cap, self.cam_idx = open_camera(args.video_file or args.camera)
        if self.cap is None:
            raise SystemExit(
                f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
            )
        self.width, self.height = set_camera_resolution(
            self.cap, args.res, int(args.res * 0.75)
        )
        if args.preview_only:
            self.stm32 = None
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

    # ---------------- 发送 ----------------

    def _send_select_ring(self, ring_id):
        if self.stm32.is_connected:
            for _ in range(SELECT_RING_REPEAT):
                self.stm32.select_ring(int(ring_id))

    def _send_circle_centre(self, ox, oy, ring_id, stable):
        ox_i, oy_i = clamp_int16(ox), clamp_int16(oy)
        if self.stm32.is_connected:
            self.stm32.circle_centre_send(ox_i, oy_i, int(ring_id),
                                          int(stable))
            self.cc_count += 1
            return True
        return False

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
        for rid in (self.target_ring, 2):
            if rid in slot_mm:
                return slot_mm[rid]
        return None, None

    # ---------------- 阶段 ----------------

    def step_align(self, result, slot_mm):
        stable = 1 if result.get('stable') else 0
        valid = [r for r in (1, 2, 3) if r in slot_mm]

        tx, ty = self._target_xy(slot_mm)
        if tx is not None:
            self.last_mm = (tx, ty)
            self._send_circle_centre(tx, ty, self.target_ring, stable)
            if self._send_t0 is None:
                self._send_t0 = time.time()
            if self.target_ring in valid:
                self._reason = f'ring{self.target_ring} send ({tx:.1f},{ty:.1f})mm'
            else:
                self._reason = (f'ring{self.target_ring} 缺失, 退回2号环 '
                                f'({tx:.1f},{ty:.1f})mm')
        else:
            self._reason = f'waiting ring{self.target_ring} visible...'

        if self.stm32.is_crane_done:
            self._on_place_done()
            return

        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_place_done(self):
        self.stm32.is_crane_done = False
        self.place_count += 1
        print(f'✅ 环{self.target_ring} 放置完成 (#{self.place_count})')

        self.ring_idx += 1
        if self.ring_idx >= len(self.ring_seq):
            self.phase = PHASE_DONE
            self._reason = 'all rings done'
            print('🎉 1/2/3 号圆环全部放置完成')
            return

        self.target_ring = self.ring_seq[self.ring_idx]
        self.detector.reset_stability()
        self.slot_tracker.reset()
        self._send_select_ring(self.target_ring)
        self._send_t0 = None
        self._reason = f'switch to ring{self.target_ring}'
        print(f'➡️  切换到环{self.target_ring}')

    def restart(self):
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.slot_tracker.reset()
        self._send_select_ring(self.target_ring)
        self._send_t0 = None
        self._reason = 'restart: ring1'
        print('🔄 重新开始: 环1')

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
        self.detector.draw_overlay(display, result)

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

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count}',
                    (self.width - 260, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        output = None
        try:
            output = VideoOutput(self.args)
            if self.args.preview_only:
                return output.preview(self.cap)
            print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
            print(f'✅ 圆环序列: {self.ring_seq} (radius {self.args.min_radius}-{self.args.max_radius})')
            print('只发 CIRCLE_CENTRE(0x31), 对准/抓放由下位机执行')
            print('等 crane_done 切下一环, 按 q 退出, 按 r 重新开始')
            print('-' * 60)
            self._send_select_ring(self.target_ring)
            self._reason = f'ring{self.target_ring} align'
            fail = 0
            started = time.monotonic()
            while not self.args.duration or time.monotonic() - started < self.args.duration:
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
                    slot_mm = self._detect_slots(result)
                    self.step_align(result, slot_mm)
                display = self.draw(frame, result, slot_mm)
                output.show('Ring Place Test (CIRCLE_CENTRE + crane_done)', display)
                if not output.use_gui:
                    continue
                key = cv2.waitKey(1) & 255
                if key == ord('q'):
                    break
                elif key == ord('s'):
                    path = os.path.join(SCRIPT_DIR, f"ring_place_snapshot_{time.strftime('%H%M%S')}.png")
                    cv2.imwrite(path, display)
                    print(f'✅ 截图已保存: {path}')
                elif key == ord('r'):
                    self.restart()
                elif key in (ord('c'), ord(' ')):
                    if self.phase == PHASE_ALIGN:
                        print('🔧 模拟收到 crane_done')
                        self.stm32.is_crane_done = True
                        self._on_place_done()
        finally:
            self.cap.release()
            if self.stm32 is not None:
                self.stm32.disconnect()
            if output is not None:
                output.close()


def main():
    args = parse_args(sys.argv[1:])
    try:
        RingPlaceTest(args).run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')


if __name__ == '__main__':
    main()
