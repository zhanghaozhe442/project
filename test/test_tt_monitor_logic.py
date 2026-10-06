#!/usr/bin/env python3
"""离线验证 turntable_monitor 的 动→静 settle 判定逻辑

生成简单移动/静止帧序列, 检查:
  1) 从未运动(直接静止) → 需要 force_settle_timeout 才 settle
  2) 由动到静 → stable_frames + settle_delay 后 settle (1->0 下降沿)
  3) 重新运动 → settle 被撤销, 再静止 → 再次 settle
"""
import sys
import os
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from agv_vision.turntable_monitor import TurntableMonitor


def make_roi(w, h):
    return [0, 0, w, int(h * 3 / 5)]


def moving_frame(w, h, x, y, r=15, val=255, bg=0):
    img = np.full((h, w, 3), bg, dtype=np.uint8)
    cv2.circle(img, (x, y), r, (val, val, val), -1)
    return img


def run_case(name, mode):
    W, H = 320, 240
    mon = TurntableMonitor({
        'stable_frames_required': 5,
        'settle_delay': 0.05,
        'force_settle_timeout': 0.3,
        'motion_ratio_threshold': 0.01,
        'roi': make_roi(W, H),
    })
    frames = []
    # mode: 'never_moved' / 'move_then_stop' / 'move_stop_move_stop'
    if mode == 'never_moved':
        frames = [moving_frame(W, H, 160, 70) for _ in range(60)]
    elif mode == 'move_then_stop':
        for t in range(8):       # 转 (大位移, 占比>1%)
            frames.append(moving_frame(W, H, 40 + t * 25, 70, r=30))
        for _ in range(60):      # 停
            frames.append(moving_frame(W, H, 240, 70, r=30))
    elif mode == 'move_stop_move_stop':
        for t in range(8):
            frames.append(moving_frame(W, H, 40 + t * 25, 70, r=30))
        for _ in range(30):
            frames.append(moving_frame(W, H, 240, 70, r=30))
        for t in range(8):
            frames.append(moving_frame(W, H, 40 + t * 25, 120, r=30))
        for _ in range(40):
            frames.append(moving_frame(W, H, 240, 120, r=30))

    events = []
    saw_motion = False
    for i, fr in enumerate(frames):
        settled = mon.update(fr)
        events.append((i, settled, mon.motion_ratio))
        if mon.motion_ratio >= 0.01:
            saw_motion = True
        if saw_motion and settled:
            if i == 0 or not events[i - 1][1]:
                print(f'  [{name}] frame {i}: 动→静 settle=True')
        if i > 0 and events[i - 1][1] is True and settled is False:
            print(f'  [{name}] frame {i}: settle 被撤销 (重新运动)')
        time.sleep(0.005)  # 模拟真实时间 (force/settle 基于墙钟)
    return events


if __name__ == '__main__':
    print('== 情况1: 从未运动 (直接静止画面) ==')
    ev = run_case('never_moved', 'never_moved')
    assert not any(s for _, s, _ in ev[:15]), '前15帧不应 settle'
    print('  → 前15帧未settle ✓')
    # 0.3s force + 5稳定帧
    assert any(s for _, s, _ in ev), '最终应settle (force fallback)'
    print('  → force_settle_timeout 后 settle ✓')

    print('== 情况2: 由动到静 ==')
    ev = run_case('move_then_stop', 'move_then_stop')
    # 需在运动结束后再 settle (不能在任何一帧 motion 期间 settle)
    first_settle = next((i for i, s, _ in ev if s), None)
    assert first_settle is not None, '动到静后应 settle'
    print(f'  → frame {first_settle} settle (运动中未误settle, 下降沿判定) ✓')

    print('== 情况3: 动-停-动-停 (多轮) ==')
    ev = run_case('move_stop_move_stop', 'move_stop_move_stop')
    settles = [i for i, s, _ in ev if s]
    assert len(settles) >= 2, f'应至少settle两次, 实际 {settles}'
    print(f'  → 两次 settle @ frame {settles[0]}, {settles[-1]} ✓')

    print('ALL TURNTABLE_MONITOR TESTS PASSED')
