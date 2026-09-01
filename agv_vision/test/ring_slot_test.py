#!/usr/bin/env python3
"""
三环槽位跟踪测试 - 复现实机逻辑 (ring_detect_node + task_manager 圆环回退)

核心逻辑 (与实机代码一致):
  1. RingDetector 检测环中心 → MaterialSlotTracker 分配物理环号(1/2/3)
  2. 槽位 = 物理环号, 缺失(被物块遮挡)填 NaN: [1,2,3] / [NAN,2,3] / [1,2,NAN]
  3. 目标环缺失 → 回退2号环; 2号环也缺失 → 跳过本次发送 (task_manager逻辑)

用法:
    python test/ring_slot_test.py --camera 1 --target 2

按键:
    q       退出
    s       截图
    1/2/3   选择目标环 (对应实机 _target_ring_pos)
    r       重置跟踪器
"""

import argparse
import os
import sys
import math
import time

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.material_detector import MaterialSlotTracker
from agv_vision.coord_converter import CoordConverter


# 环号配色 (与实机一致: 1红 2绿 3蓝)
SLOT_COLORS = {
    1: (0, 0, 255),
    2: (0, 255, 0),
    3: (255, 0, 0),
}


def build_detector(w, h):
    """与 ring_detect_node 相同的检测配置"""
    config = {
        'center_x': w // 2,
        'center_y': h // 2,
        'min_radius': 20,
        'max_radius': 180,
        'hough_param1': 100.0,
        'hough_param2': 0.85,
        'min_dist': 30,
        'stability_frames': 8,
        'stability_threshold': 5.0,
        'color_detect': True,
    }
    return RingDetector(config)


def extract_centers(result):
    """提取本帧所有检测到的环中心 (与 ring_detect_node 一致)"""
    if len(result.get('centers_3', [])) == 3:
        return list(result['centers_3'])
    if len(result.get('centers_2', [])) == 2:
        return list(result['centers_2'])
    if result.get('detected'):
        return [(result['center_x'], result['center_y'])]
    return []


def get_target_ring_xy(slot_mm, target):
    """目标环缺失回退2号环, 2号环也缺失返回 (None, None)
    (对应 task_manager._get_target_ring_xy 的槽位直取逻辑)
    """
    for rid in (target, 2):
        if rid in slot_mm:
            return slot_mm[rid]
    return None, None


def draw_slots(frame, tracker, slot_mm, target):
    """绘制每个物理环的槽位徽标 + 顶部状态面板"""
    h, w = frame.shape[:2]

    # --- 每个可见环: 画圆 + 槽位号徽标 ---
    for t in tracker.active:
        ix, iy = int(t['x']), int(t['y'])
        rid = t['id']
        color = SLOT_COLORS.get(rid, (200, 200, 200))

        cv2.circle(frame, (ix, iy), 14, (30, 30, 30), -1)
        cv2.circle(frame, (ix, iy), 14, color, 2)
        cv2.putText(frame, str(rid), (ix - 7, iy + 7),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.circle(frame, (ix, iy), 8, color, 1)

    # --- 顶部状态面板 ---
    cv2.rectangle(frame, (0, 0), (w, 130), (0, 0, 0), -1)

    # 槽位布局: [1,2,3] / [NAN,2,3] / [1,2,NAN]
    slot_str = []
    for rid in (1, 2, 3):
        if rid in slot_mm:
            slot_str.append(str(rid))
        else:
            slot_str.append('NAN')
    cv2.putText(frame, f'slots: [{", ".join(slot_str)}]  target={target}',
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)

    # 每个槽位的 mm 坐标
    for rid in (1, 2, 3):
        y0 = 40 + (rid - 1) * 22
        if rid in slot_mm:
            xm, ym = slot_mm[rid]
            txt = f'ring{rid}: ({xm:6.1f}, {ym:6.1f}) mm'
        else:
            txt = f'ring{rid}: NAN'
        cv2.putText(frame, txt, (10, y0),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)

    # 目标环回退决策 (task_manager 放行逻辑)
    tx, ty = get_target_ring_xy(slot_mm, target)
    if tx is not None:
        cv2.putText(frame,
                    f'use: ring{target if target in slot_mm else 2}'
                    f' ({tx:6.1f}, {ty:6.1f}) mm -> SEND',
                    (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0), 1)
    else:
        cv2.putText(frame, 'use: NONE (target & ring2 missing) -> SKIP',
                    (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 255), 1)

    return frame


def main():
    parser = argparse.ArgumentParser(description='三环槽位跟踪测试(实机逻辑)')
    parser.add_argument('--camera', type=int, default=1, help='摄像头索引')
    parser.add_argument('--target', type=int, default=2, choices=[1, 2, 3],
                        help='目标环号 (默认2)')
    parser.add_argument('--match-dist', type=float, default=90.0,
                        help='跟踪匹配距离(px)')
    parser.add_argument('--lost-frames', type=int, default=8,
                        help='丢失容忍帧数')
    parser.add_argument('--ghost-frames', type=int, default=30,
                        help='幽灵记忆帧数')
    args = parser.parse_args()

    # 打开摄像头 (Windows用DirectShow)
    if sys.platform.startswith('win'):
        cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    else:
        cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f'无法打开摄像头 {args.camera}')
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'摄像头: {args.camera} {w}x{h}')

    # 检测器 + 槽位跟踪器 + 坐标转换 (与实机一致)
    detector = build_detector(w, h)
    tracker = MaterialSlotTracker(
        max_id=3,
        match_dist=args.match_dist,
        lost_frames=args.lost_frames,
        ghost_frames=args.ghost_frames,
    )
    converter = CoordConverter()

    target = args.target

    fps_counter = 0
    fps_timer = time.time()
    fps_display = 0.0

    print('按键: 1/2/3选目标环 | r重置 | s截图 | q退出')

    while True:
        ret, frame = cap.read()
        if not ret:
            print('读取失败')
            break

        # --- 检测 + 固定ID跟踪 (ring_detect_node 逻辑) ---
        result = detector.process_frame(frame)
        centers = extract_centers(result)
        dets = [{'cx': float(c[0]), 'cy': float(c[1])} for c in centers]
        tracked = tracker.update(dets)

        # --- 按物理环号填槽位, 转mm (ring_detect_node 逻辑) ---
        slot_xy = {t['slot_id']: (t['cx'], t['cy']) for t in tracked}
        slot_mm = {}
        for rid, (px, py) in slot_xy.items():
            mm = converter.ring_offset_to_mm(
                px - detector.center_x,
                py - detector.center_y,
                result.get('min_radius', 20),
            )
            if mm is not None:
                slot_mm[rid] = (mm[0], mm[1])

        # --- 目标环回退决策 (task_manager 逻辑) ---
        tx, ty = get_target_ring_xy(slot_mm, target)

        # --- 绘制 ---
        display = frame.copy()
        draw_slots(display, tracker, slot_mm, target)

        fps_counter += 1
        elapsed = time.time() - fps_timer
        if elapsed >= 1.0:
            fps_display = fps_counter / elapsed
            fps_counter = 0
            fps_timer = time.time()
        cv2.putText(display, f'{fps_display:.0f}fps', (w - 90, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1)

        cv2.imshow('Ring Slot Track (real-machine logic)', display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            ts = time.strftime('%Y%m%d_%H%M%S')
            path = os.path.join(SCRIPT_DIR, f'ring_slot_snapshot_{ts}.png')
            cv2.imwrite(path, display)
            print(f'\n截图已保存: {path}')
        elif key in (ord('1'), ord('2'), ord('3')):
            target = key - ord('0')
            print(f'目标环已切换为: {target}号')
        elif key == ord('r'):
            tracker.reset()
            print('跟踪器已重置')

    cap.release()
    cv2.destroyAllWindows()
    print('退出')


if __name__ == '__main__':
    main()
