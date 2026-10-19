#!/usr/bin/env python3
"""
转盘停稳 + HSV物块检测 + 坐标串口发送 实时测试

流程:
  1. HSV (MaterialDetector) 检测画面上各个物块 → 逐个画轮廓/标颜色
  2. 逐块跟踪质心位移 → 判断每个物块是否"随转盘转动" (MOVING/STILL)
  3. TurntableMonitor 由动到静(1→0) 判定停稳 settled
  4. settled 且所有物块静止 → 用 material_detector + coord_converter
     计算各物块像素→mm 坐标, 通过串口发 RAWDATA(0x33)

用法 (摄像头自动选取同 material_serial.py, 串口自动探测):
  python test_turntable_monitor.py                     # 摄像头+串口都自动找
  python test_turntable_monitor.py 3                   # 指定 /dev/video3
  python test_turntable_monitor.py 3 /dev/ttyUSB0      # 指定摄像头 + 串口
  python test_turntable_monitor.py 3 /dev/ttyUSB0 --color 1   # 只发目标色(1红)
  python test_turntable_monitor.py --res 640           # 640x480
  python test_turntable_monitor.py --hsv "0 156 80 80 80 255" --detect-color 1
                                                       # 手动给色号设HSV(测试用)
  python test_turntable_monitor.py --move-px 2.5 --stable 10 --settle 0.3

说明:
  - 串口默认自动探测 /dev/serial/by-id → ttyUSB* → ttyACM*, 也可手动指定
  - HSV 颜色范围取 material_detector.hsv_ranges 现有配置 (当前只配了1=红);
    其它色现场调试用 --hsv 临时设置 (单区间 H1 S1 V1 H2 S2 V2)。

按键:
  r        重置转盘检测 (等下一轮 动→停)
  p        暂停/恢复 串口发送 (只影响发送, 不影响检测)
  s        截图
  q / ESC  退出
"""

import argparse
import math
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
for p in (SCRIPT_DIR, PROJECT_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import material_serial as ms
from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol

WIN_NAME = 'Turntable Monitor Test'
COLOR_BGR = {
    1: (0, 0, 255), 2: (0, 255, 255), 3: (255, 0, 0),
    4: (0, 255, 0), 5: (50, 50, 50), 6: (255, 200, 0),
}


def make_converter(width):
    """按分辨率选相机内参 (与 turntable_tune 的标定值一致)"""
    if width == 640:
        return CoordConverter(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
                              dist_coeffs=[-0.103, 0.165, 0.0, 0.0, 0.0],
                              material_diameter_mm=50.0)
    if width == 320:
        return CoordConverter(fx=195.1226, fy=195.0716, cx=160.2750,
                              cy=130.7854,
                              dist_coeffs=[-0.08, 0.13, 0.0, 0.0, 0.0],
                              material_diameter_mm=50.0)
    return CoordConverter()


def apply_hsv_override(detector, color_id, hsv_str):
    """--hsv 临时覆盖某色号的颜色范围 (单区间), 仅测试脚本内生效"""
    if not hsv_str:
        return
    try:
        v = [int(x) for x in hsv_str.replace(' ', ',').split(',')]
        if len(v) != 6:
            raise ValueError
        lower = (v[0], v[2], v[4])
        upper = (v[1], v[3], v[5])
    except (ValueError, TypeError):
        raise SystemExit('--hsv 格式应为 "Hmin Hmax Smin Smax Vmin Vmax", '
                         '如 --hsv "0 10 80 255 80 255"')
    detector.hsv_ranges[color_id] = [
        (__import__('numpy').array(lower),
         __import__('numpy').array(upper))
    ]
    print(f'✅ 已临时覆盖颜色{color_id}({COLOR_NAMES.get(color_id)}) '
          f'HSV: {lower}~{upper}')


def detect_serial_port():
    """自动找 USB 串口设备: /dev/serial/by-id → /dev/ttyUSB* → /dev/ttyACM*"""
    try:
        for name in sorted(os.listdir('/dev/serial/by-id')):
            if name.startswith('usb'):
                return os.path.realpath(
                    os.path.join('/dev/serial/by-id', name))
    except OSError:
        pass
    for base in ('/dev/ttyUSB', '/dev/ttyACM'):
        for i in range(8):
            p = f'{base}{i}'
            if os.path.exists(p):
                return p
    return None


class BlockMotion:
    """
    逐块质心跟踪: 相邻帧最近邻匹配, 位移>move_px 判为该块"随转盘转动"。

    带滞回防抖:
      - 位移>move_px 需连续 moving_frames 帧才判 MOVING (瞬时抖动不算)
      - 位移<=move_px 需连续 still_frames 帧才回到 STILL
      - 新出现/消失的块不算运动 (避免进入视野瞬间误报)
    """

    def __init__(self, move_px=2.5, max_move=50.0,
                 moving_frames=2, still_frames=5):
        self.move_px = move_px
        self.max_move = max_move
        self.moving_frames = moving_frames
        self.still_frames = still_frames
        self._prev = []          # [dict(cx,cy,cm,cs), ...] 上帧跟踪状态

    def reset(self):
        self._prev = []

    def update(self, materials):
        cur = sorted(materials, key=lambda mm: mm['cx'])

        # 全局最近邻匹配: 先算全距离, 按距离从小到大配对, 防止相邻块串匹配
        pairs = []
        for i, t in enumerate(self._prev):
            for j, m in enumerate(cur):
                d = math.hypot(m['cx'] - t['cx'], m['cy'] - t['cy'])
                if d <= self.max_move:
                    pairs.append((d, i, j))
        pairs.sort(key=lambda p: p[0])
        match_prev = {}    # prev索引 -> cur索引
        used_cur = set()
        for _d, i, j in pairs:
            if i in match_prev or j in used_cur:
                continue
            match_prev[i] = j
            used_cur.add(j)

        ann = []
        for j, m in enumerate(cur):
            t = None
            for i, jj in match_prev.items():
                if jj == j:
                    t = self._prev[i]
                    break
            if t is not None:
                disp = math.hypot(m['cx'] - t['cx'], m['cy'] - t['cy'])
            else:
                t = {'cx': m['cx'], 'cy': m['cy'], 'cm': 0, 'cs': 0}
                disp = 0.0       # 新块 → 先当静止, 防误报

            # 滞回计数
            if disp > self.move_px:
                t['cm'] += 1
                t['cs'] = 0
            else:
                t['cs'] += 1
                t['cm'] = 0
            moving = t['cm'] >= self.moving_frames

            mm = dict(m)
            mm['moving'] = moving
            mm['disp'] = disp
            mm['cm'] = t['cm']
            mm['cs'] = t['cs']
            ann.append(mm)

        self._prev = [{'cx': mm['cx'], 'cy': mm['cy'],
                       'cm': mm['cm'], 'cs': mm['cs']} for mm in ann]
        return ann


def parse_args():
    ap = argparse.ArgumentParser(
        description='转盘停稳(1→0) + HSV物块运动判断 + 坐标串口发送 实时测试')
    ap.add_argument('camera', nargs='?', type=int, default=None,
                    help='摄像头索引 (默认自动: USB外接→内置→其余)')
    ap.add_argument('port', nargs='?', default=None,
                    help='串口设备, 如 /dev/ttyUSB0 (默认自动探测)')
    ap.add_argument('--res', type=int, choices=(320, 640), default=320,
                    help='分辨率 (默认320x240)')
    ap.add_argument('--roi', default=None,
                    help='检测ROI "x y w h" (默认画面上方3/5)')
    ap.add_argument('--color', type=int, default=None,
                    help='只发送指定颜色物块坐标 1-6 (默认发送所有可见物块)')
    ap.add_argument('--detect-color', type=int, default=1,
                    help='--hsv 要覆盖的颜色编号 (默认1=红)')
    ap.add_argument('--hsv', default=None,
                    help='临时HSV单区间 "Hmin Hmax Smin Smax Vmin Vmax"')
    ap.add_argument('--min-area', type=int, default=None,
                    help='物块轮廓最小面积 (默认: 320=200, 640=800)')
    ap.add_argument('--diff', type=int, default=20,
                    help='转盘帧差阈值 (默认20)')
    ap.add_argument('--ratio', type=float, default=0.02,
                    help='运动像素占比阈值 (默认0.02)')
    ap.add_argument('--stable', type=int, default=10,
                    help='连续稳定帧数 (默认10)')
    ap.add_argument('--settle', type=float, default=0.3,
                    help='停稳额外等待秒数 (默认0.3)')
    ap.add_argument('--force', type=float, default=20.0,
                    help='从未运动兜底超时秒数 (默认20.0)')
    ap.add_argument('--move-px', type=float, default=2.5,
                    help='物块位移>此像素判为随转盘转动 (默认2.5)')
    ap.add_argument('--max-move', type=float, default=50.0,
                    help='相邻帧质心匹配最大位移 (默认50px)')
    return ap.parse_args()


def main():
    args = parse_args()

    # ---------- 摄像头 ----------
    cap, idx = ms.open_camera(args.camera)
    if cap is None:
        print(f'❌ 找不到能出图的摄像头, 已检测: /dev/video{ms.list_video_indices()}')
        return 1
    print(f'✅ 使用摄像头: /dev/video{idx}')
    ms.set_camera_resolution(cap, args.res, int(args.res * 0.75))
    rw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    rh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    # ---------- ROI (默认画面上方3/5, 同 material_serial) ----------
    if args.roi:
        x, y, w, h = [int(v) for v in args.roi.split()]
        roi = [x, y, w, h]
    else:
        roi = [0, 0, rw, int(rh * 3 / 5)]
    print(f'✅ 分辨率: {rw}x{rh}, ROI: {roi}')

    # ---------- 检测器 + 坐标换算 + 转盘检测 ----------
    detector = MaterialDetector(config={
        'center_x': rw // 2,
        'center_y': roi[3] // 2,
        'roi': roi,
        'min_area': args.min_area or (200 if args.res == 320 else 800),
    })
    if args.color is not None and args.color not in detector.hsv_ranges:
        print(f'⚠️  目标色 {args.color} 未配置HSV范围, 无法作为目标, 将发送全部')
        args.color = None
    apply_hsv_override(detector, args.detect_color, args.hsv)

    converter = make_converter(rw)
    tt = TurntableMonitor({
        'diff_threshold': args.diff,
        'motion_ratio_threshold': args.ratio,
        'stable_frames_required': args.stable,
        'settle_delay': args.settle,
        'force_settle_timeout': args.force,
        'roi': roi,
    })
    motion = BlockMotion(args.move_px, args.max_move)

    # ---------- 串口 (自动找设备, 找不到才报错提示) ----------
    port = args.port or detect_serial_port()
    if port is None:
        print('⚠️  未找到串口设备, 请指定: python test_turntable_monitor.py '
              '[camera] /dev/ttyUSB0')
        print('   已只做检测/显示, 不发送')
        stm32 = None
    else:
        print(f'📡 使用串口: {port}')
        stm32 = STM32Protocol(port=port, baud=115200)
        if stm32.connect():
            print(f'✅ 串口已连接: {port}')
        else:
            print(f'⚠️  串口连接失败: {port} (仅显示, 不发串口)')

    print(f'\nHSV物块检测 + 停稳后坐标发送, 按 q 退出, r 重置, p 暂停发送\n'
          + '-' * 60)

    # ---------- 主循环 ----------
    STREAM_START_FRAMES = 3     # can_send 连续≥3帧才开始发
    STREAM_STOP_FRAMES = 8      # 不能发 连续≥8帧才停止 (防抖)
    prev_settled = None
    streaming = False
    paused = False
    good_frames = 0
    bad_frames = 0
    err = 0
    send_count = 0
    phase_banner = ''

    while True:
        ok, frame = cap.read()
        if not ok or frame is None or frame.size == 0:
            err += 1
            if err >= 50:
                print('❌ 连续取帧失败, 退出')
                break
            time.sleep(0.05)
            continue
        err = 0

        # 1) 转盘停稳 (由动到静 1→0)
        settled = tt.update(frame)
        if settled and prev_settled is False:
            phase_banner = '✅ 动→静 settled=True'
        elif not settled and prev_settled is True:
            phase_banner = '↻ 又动了, settle 取消'
        prev_settled = settled

        # 2) HSV 检测各物块 + 判断每块是否随转盘动
        materials = detector.detect_all(frame)
        tracked = motion.update(materials)
        n_move = sum(1 for mm in tracked if mm['moving'])

        # 3) settled 且无物块在动 → 计算mm坐标并发送 (带滞回防抖)
        can_send = (settled and len(tracked) > 0 and n_move == 0
                    and not paused)
        if can_send:
            good_frames += 1
            bad_frames = 0
        else:
            bad_frames += 1
            good_frames = 0

        if not streaming and good_frames >= STREAM_START_FRAMES:
            streaming = True
            send_count = 0
            if stm32 is not None and stm32.is_connected:
                print(f'🚀 settled 且物块全静止, 开始发送物块坐标 (按p暂停)')
            else:
                print(f'🚀 settled 且物块全静止 (串口未连接, 仅计算/显示坐标)')
        elif streaming and bad_frames >= STREAM_STOP_FRAMES:
            streaming = False
            print(f'🛑 停止发送 (物块数={len(tracked)}, 运动中={n_move}), '
                  f'已发{send_count}次')

        if streaming and stm32 is not None and stm32.is_connected:
            targets = ([mm for mm in tracked if mm['color_id'] == args.color]
                       if args.color is not None else tracked)
            for mm in targets:
                xyz = detector.contour_width_to_mm(mm['contour'], converter)
                if xyz is None:
                    continue
                x, y, z = xyz
                stm32.rawdata_send(ms.clamp_int16(x), ms.clamp_int16(y),
                                   0)  # 未配置转盘索引；深度Z仅本地使用
                send_count += 1

        # ---------- 绘制 ----------
        display = frame.copy()
        detector.draw_overlay(display, tracked, args.color)
        tt.draw_overlay(display)

        # 每块运动状态 + mm 坐标
        for mm in tracked:
            cid = mm['color_id']
            bgr = COLOR_BGR.get(cid, (200, 200, 200))
            stat = 'MOVING' if mm['moving'] else 'STILL'
            scol = (0, 0, 255) if mm['moving'] else (0, 255, 0)
            cv2.putText(display, f'{stat} {mm["disp"]:.1f}px',
                        (mm['cx'] - 30, mm['cy'] + 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, scol, 1)
            if streaming:
                xyz = detector.contour_width_to_mm(mm['contour'], converter)
                if xyz:
                    cv2.putText(display,
                                f'({xyz[0]:.0f},{xyz[1]:.0f},{xyz[2]:.0f})mm',
                                (mm['cx'] - 40, mm['cy'] + 44),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, bgr, 1)

        # 汇总状态栏
        if streaming:
            status = f'STREAMING: sending {len(tracked)} blocks coords'
            color = (0, 255, 0)
        elif settled:
            status = 'settled, waiting (paused or no block still?)'
            color = (0, 255, 255)
        else:
            status = 'waiting turntable stop...'
            color = (0, 0, 255)
        cv2.putText(display, status, (10, 150),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        cv2.putText(display,
                    f'HSV blocks={len(tracked)} moving={n_move} '
                    f'settled={settled} stream={streaming} paused={paused}',
                    (10, 172), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (200, 200, 200), 1)
        if phase_banner:
            cv2.putText(display, phase_banner, (10, 194),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        cv2.putText(display, 'r=重置 p=发送开关 s=截图 q=退出',
                    (10, rh - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (100, 100, 100), 1)
        cv2.imshow(WIN_NAME, display)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            break
        elif key == ord('r'):
            tt.reset()
            motion.reset()
            prev_settled = None
            streaming = False
            good_frames = bad_frames = 0
            phase_banner = '🔄 已重置'
            print('🔄 重置转盘检测')
        elif key == ord('p'):
            paused = not paused
            print(f'{"⏸  暂停" if paused else "▶ 恢复"}发送')
        elif key == ord('s'):
            path = os.path.join(SCRIPT_DIR,
                                f'tt_snapshot_{time.strftime("%H%M%S")}.png')
            cv2.imwrite(path, display)
            print(f'📷 截图: {path}')

    cap.release()
    cv2.destroyAllWindows()
    if stm32 is not None:
        stm32.disconnect()
    print('退出')
    return 0


if __name__ == '__main__':
    sys.exit(main())
