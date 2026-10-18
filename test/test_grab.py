#!/usr/bin/env python3
"""独立抓回：按指定颜色和转盘索引发送0x33，收到43 FF FF 43推进。

例：python3 test_grab.py --colors 2 1 4 --target-indices 1 3 2 --port /dev/ttyUSB0
颜色：1红 2黄 3蓝 4绿 5黑 6浅蓝；转盘索引：1/2/3，逐项对应颜色。
0x33共14字节：39 33 X(int16 LE) Y(int16 LE) index(uint16 LE) yaw(float32 LE) XOR FF。
Z仅用于本地估深与有效性检查；线上原Z字段发送指定转盘索引。
仅发送坐标，无死区/连续帧门槛，不发0x42/0x44/0x61。
有效检测时持续发送，收到0x43切换下一目标；断线每2秒重连。
ROS2日志：ros2 topic echo /grab/serial_log；--dry-run预演，--preview-only只看相机。
"""

import argparse
import math
import os
from pathlib import Path
import sys
import time

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from test_stack_place import (COLORS, INTRINSICS, DryRunProtocol,
                              RosSerialLogPublisher, detect_candidates)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('camera', nargs='?', type=int, default=None)
    p.add_argument('--colors', nargs='+', type=int, choices=range(1, 7),
                   help='抓回颜色顺序：1红 2黄 3蓝 4绿 5黑 6浅蓝')
    p.add_argument('--target-indices', '--indices', dest='target_indices',
                   nargs='+', type=int, choices=(1, 2, 3),
                   help='与colors逐项对应的转盘目标索引，直接填写1/2/3')
    p.add_argument('--port', help='实机串口，例/dev/ttyUSB0')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--res', type=int, choices=(320, 640), default=640)
    p.add_argument('--model', default=str(PROJECT_DIR / 'best.onnx'))
    p.add_argument('--conf', type=float, default=0.25)
    p.add_argument('--iou', type=float, default=0.45)
    p.add_argument('--min-area', type=float, default=None)
    p.add_argument('--roi', nargs=4, type=int, metavar=('X', 'Y', 'W', 'H'),
                   help='检测区域；默认全图')
    p.add_argument('--diameter-mm', type=float, default=50.0)
    p.add_argument('--depth-range', nargs=2, type=float, default=[1.0, 32767.0],
                   metavar=('MIN', 'MAX'))
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次有效发送后等0x43的秒数，0不限，断线等待不计入')
    p.add_argument('--dry-run', action='store_true', help='检测预演，不连接串口')
    p.add_argument('--preview-only', action='store_true', help='只看相机，不加载模型/串口')
    p.add_argument('--headless', action='store_true', help='禁用窗口')
    p.add_argument('--duration', type=float, default=0.0, help='运行秒数，0不限')
    ros = p.add_mutually_exclusive_group()
    ros.add_argument('--ros', action='store_true', help='启用ROS2收发日志')
    ros.add_argument('--no-ros', action='store_true', help='禁用ROS2收发日志')
    p.add_argument('--ros-topic', default='/grab/serial_log')
    args = p.parse_args(argv)
    if not args.preview_only:
        if args.colors is None or args.target_indices is None:
            p.error('请同时指定 --colors 和 --target-indices，按抓回顺序逐项对应')
        if len(args.colors) != len(args.target_indices):
            p.error('--colors 和 --target-indices 的数量必须一致')
        if not args.dry_run and not args.port:
            p.error('实机运行需要 --port；预演请用 --dry-run')
    args.min_area = args.min_area if args.min_area is not None else (800 if args.res == 640 else 200)
    values = (args.conf, args.iou, args.min_area, args.diameter_mm,
              args.timeout, args.duration, *args.depth_range)
    if not all(math.isfinite(v) for v in values):
        p.error('数值参数不能为nan/inf')
    if not (0 < args.conf <= 1 and 0 < args.iou <= 1):
        p.error('conf、iou必须在(0,1]')
    if min(args.min_area, args.diameter_mm, args.baud) <= 0:
        p.error('min-area、diameter-mm、baud必须为正')
    if min(args.timeout, args.duration) < 0:
        p.error('timeout、duration不得为负')
    if not 0 < args.depth_range[0] < args.depth_range[1] <= 32767:
        p.error('depth-range必须满足0<MIN<MAX<=32767')
    if args.roi and (min(args.roi[:2]) < 0 or min(args.roi[2:]) <= 0):
        p.error('ROI的X/Y不得为负，W/H必须为正')
    return args


class GrabFlow:
    """ALIGN -> WAIT_DONE -> 下一颜色/索引，断线期间进入WAIT_SERIAL。"""

    def __init__(self, args, protocol, emit=print, clock=time.monotonic, serial_log=None):
        from agv_vision.detection_filter import EmaFilterAngle

        self.args, self.protocol = args, protocol
        self.emit, self.clock, self.serial_log = emit, clock, serial_log
        self.yaw_filter = EmaFilterAngle(alpha=0.4)
        self.yaw_angle = 0.0
        self.index = 0
        self.phase = 'ALIGN'
        self.sent_at = None
        self.xyz = None
        self.reason = 'waiting target material'
        self.resume_phase = None
        self.disconnected_at = self.next_connect_at = None
        self.pending_done = False

    @property
    def color(self):
        return self.args.colors[self.index] if self.index < len(self.args.colors) else None

    @property
    def target_index(self):
        return self.args.target_indices[self.index] if self.index < len(self.args.colors) else None

    def _log(self, message):
        if self.serial_log is not None:
            try:
                self.serial_log(('DRY ' if self.args.dry_run else '') + message)
            except Exception as error:
                print('[ROS2] serial log failed: %s' % error, file=sys.stderr)

    def _reset_detection(self):
        self.xyz = None
        self.yaw_filter.reset()
        self.yaw_angle = 0.0

    def _wait_serial(self, reason):
        if self.phase != 'WAIT_SERIAL':
            self.resume_phase = self.phase
            self.disconnected_at = self.next_connect_at = self.clock()
            self.pending_done = (self.phase == 'WAIT_DONE' and bool(self.protocol.is_crane_done))
            self.phase = 'WAIT_SERIAL'
            self._reset_detection()
            self.reason = reason
            self._log('SERIAL_DISCONNECTED ' + reason)
            self.emit('[WAIT_SERIAL] %s; retry same port every 2s' % reason)

    def _reconnect(self):
        now = self.clock()
        if now < self.next_connect_at:
            return
        self.next_connect_at = now + 2.0
        self.pending_done = (self.pending_done or
                             (self.resume_phase == 'WAIT_DONE' and bool(self.protocol.is_crane_done)))
        try:
            self.protocol.disconnect()
        except OSError as error:
            self._log('SERIAL_CLOSE_FAILED %s' % error)
        try:
            connected = self.protocol.connect()
        except OSError as error:
            self._log('SERIAL_CONNECT_FAILED %s' % error)
            connected = False
        if not connected or not self.protocol.is_connected:
            return
        if self.resume_phase == 'WAIT_DONE' and self.sent_at is not None:
            self.sent_at += self.clock() - self.disconnected_at
        self.protocol.is_crane_done = bool(self.pending_done or
                                         (self.resume_phase == 'WAIT_DONE' and self.protocol.is_crane_done))
        self.phase = self.resume_phase
        self.reason = 'serial reconnected; waiting fresh detection'
        self._log('SERIAL_RECONNECTED target_index=%d' % self.target_index)
        self.emit('[SERIAL] reconnected; resume ' + self.phase)

    def step(self, candidates, ring_result=None):
        if self.phase in ('DONE', 'ERROR'):
            return
        if self.phase == 'WAIT_SERIAL':
            self._reconnect()
            return
        if not self.protocol.is_connected:
            self._wait_serial('serial disconnected')
            self._reconnect()
            return
        if self.phase == 'WAIT_DONE':
            if self.protocol.is_crane_done:
                self.protocol.is_crane_done = False
                self.emit('[RX 0x43] grab=%d color=%s(%d) target_index=%d complete' %
                          (self.index + 1, COLORS[self.color], self.color, self.target_index))
                self._log('RX crane_done(0x43) color=%d target_index=%d complete' %
                          (self.color, self.target_index))
                self.index += 1
                self._reset_detection()
                self.sent_at = None
                self.phase = 'DONE' if self.index == len(self.args.colors) else 'ALIGN'
                self.reason = 'all grabs complete' if self.phase == 'DONE' else 'waiting next target'
                if self.phase == 'DONE':
                    self.emit('[DONE] all grabs complete')
                return  # 下一帧才检测新颜色，禁止复用上一目标坐标。
            if self.args.timeout and self.clock() - self.sent_at >= self.args.timeout:
                self.phase = 'ERROR'
                self.reason = '0x43 timeout'
                self.emit('[STOP] ' + self.reason)
                return
        else:
            self.protocol.is_crane_done = False

        result = ring_result or {}
        yaw = result.get('yaw_angle')
        if result.get('ring_count', 0) >= 2 and yaw is not None and math.isfinite(yaw):
            self.yaw_angle = self.yaw_filter.update(yaw)
        else:
            self.yaw_filter.reset()
            self.yaw_angle = 0.0
        targets = [(m, xyz) for m, xyz in candidates if m.get('color_id') == self.color]
        if not targets:
            self.xyz = None
            self.reason = 'waiting color=%s(%d)' % (COLORS[self.color], self.color)
            return
        # 沿用抓回逻辑：同色多框时选择面积最大的目标，可用ROI限定物块。
        _, raw = max(targets, key=lambda item: item[0].get('area', 0.0))
        if (raw is None or len(raw) != 3
                or not all(isinstance(v, (float, int)) and math.isfinite(v) for v in raw)
                or not self.args.depth_range[0] <= raw[2] <= self.args.depth_range[1]
                or any(not -32768 <= v <= 32767 for v in raw)):
            self.xyz = None
            self.reason = 'invalid XYZ/depth; no data sent'
            return
        self.xyz = tuple(raw)
        payload = (int(round(raw[0])), int(round(raw[1])), self.target_index)
        try:
            sent = self.protocol.rawdata_send(*payload, yaw_angle=self.yaw_angle)
        except OSError:
            sent = False
        if not sent:
            self._log('TX_FAILED RAWDATA(0x33) x=%d y=%d target_index=%d' % payload)
            self._wait_serial('RAWDATA write failed')
            return
        self._log('TX RAWDATA(0x33) x=%d y=%d mm target_index=%d yaw_angle=%sdeg color=%d grab=%d' %
                  (*payload, self.yaw_angle, self.color, self.index + 1))
        self.reason = 'XY=%s mm target_index=%d yaw=%.2fdeg; waiting 0x43' % (
            payload[:2], self.target_index, self.yaw_angle)
        if self.phase == 'ALIGN':
            self.phase = 'WAIT_DONE'
            self.sent_at = self.clock()
            self.emit('[%sTX 0x33] grab=%d color=%s(%d) target_index=%d; waiting 0x43' %
                      ('DRY ' if self.args.dry_run else '', self.index + 1,
                       COLORS[self.color], self.color, self.target_index))

    def simulate_done(self):
        if self.args.dry_run and self.phase == 'WAIT_DONE':
            self.protocol.is_crane_done = True
            self._log('RX crane_done(0x43) simulated')


def run(args):
    import cv2
    from material_serial import open_camera, set_camera_resolution

    gui = not args.headless and (not sys.platform.startswith('linux') or
                                bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')))
    cap = protocol = ros_pub = None
    try:
        if not args.preview_only and not args.no_ros and (args.ros or os.environ.get('ROS_DISTRO')):
            try:
                ros_pub = RosSerialLogPublisher(args.ros_topic)
                print('ROS2 serial log: ros2 topic echo %s' % args.ros_topic)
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
            from stack_serial_protocol import StackSTM32Protocol

            k = INTRINSICS[args.res]
            converter = CoordConverter(fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
                                       dist_coeffs=k['dist'], material_diameter_mm=args.diameter_mm)
            detector = YoloDetector(model_path=args.model, conf=args.conf, iou=args.iou,
                                    center_x=converter.cx, center_y=converter.cy,
                                    roi=args.roi, min_area=args.min_area)
            scale = width / 640.0
            ring_detector = RingDetector({
                'center_x': width // 2, 'center_y': height // 2,
                'min_radius': max(6, int(20 * scale)), 'max_radius': int(180 * scale),
                'min_dist': max(8, int(30 * scale)), 'hough_param1': 100.0,
                'hough_param2': 0.85, 'stability_frames': 8,
                'stability_threshold': 5.0, 'color_detect': True,
            })
            protocol = DryRunProtocol() if args.dry_run else StackSTM32Protocol(port=args.port, baud=args.baud)

            def on_serial_rx(name, raw):
                raw_hex = bytes(raw).hex(' ')
                if name == 'crane_done':
                    print('[RX 0x43] 收到抓回完成反馈 hex=%s' % raw_hex, flush=True)
                if ros_pub is not None:
                    ros_pub.publish('RX %s hex=%s' % (name, raw_hex))

            protocol.on_rx_data = on_serial_rx
            flow = GrabFlow(args, protocol, serial_log=ros_pub.publish if ros_pub is not None else None)
            print('Grab order: ' + ' -> '.join('%s(%d):index=%d' % (COLORS[c], c, i)
                                             for c, i in zip(args.colors, args.target_indices)))
            print('Only 14-byte 0x33: XY int16 + target_index uint16 + filtered yaw float32')
            print('No deadzone; advance on RX 43 FF FF 43; reconnect same port every 2s')
        print('camera=%s %dx%d GUI=%s; q: quit; c/space: simulate completion in dry-run' %
              (camera, width, height, gui))
        started = last_status = time.monotonic()
        while flow is None or flow.phase not in ('DONE', 'ERROR'):
            if args.duration and time.monotonic() - started >= args.duration:
                break
            ok, frame = cap.read()
            if not ok or frame is None or frame.shape[:2] != (height, width):
                raise RuntimeError('camera read failed or frame size changed')
            materials = []
            if flow is not None:
                candidates, ring_result = [], None
                if flow.phase in ('ALIGN', 'WAIT_DONE'):
                    materials, candidates = detect_candidates(detector, converter, frame, args.roi)
                    ring_result = ring_detector.process_frame(frame)
                flow.step(candidates, ring_result)
                if time.monotonic() - last_status >= 1.0:
                    print('%s grab=%d color=%s target_index=%s %s' % (
                        flow.phase, flow.index + 1, flow.color, flow.target_index, flow.reason))
                    last_status = time.monotonic()
            if gui:
                display = frame.copy()
                if args.roi:
                    x, y, w, h = args.roi
                    cv2.rectangle(display, (x, y), (x + w, y + h), (0, 200, 200), 1)
                if flow is not None:
                    detector.draw_overlay(display, materials, target_color_id=flow.color)
                    cv2.putText(display, '%s grab=%d color=%s index=%s' % (
                        flow.phase, flow.index + 1, flow.color, flow.target_index),
                        (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
                cv2.imshow('Grab by color and turntable index', display)
                key = cv2.waitKey(1) & 0xff
                if key == ord('q'):
                    break
                if flow is not None and key in (ord('c'), ord(' ')):
                    flow.simulate_done()
        return 2 if flow is not None and flow.phase == 'ERROR' else 0
    finally:
        if protocol is not None:
            try:
                protocol.disconnect()
            except OSError as error:
                print('[SERIAL] close failed: %s' % error, file=sys.stderr)
        if cap is not None:
            cap.release()
        if gui:
            cv2.destroyAllWindows()
        if ros_pub is not None:
            ros_pub.shutdown()


def main():
    args = parse_args()
    try:
        return run(args)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, ImportError, OSError) as error:
        print('[ERROR] %s' % error, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
