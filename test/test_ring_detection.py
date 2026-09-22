#!/usr/bin/env python3
"""
三环检测 + 偏航角计算 可视化验证脚本

用法:
    cd D:/project/agv_vision
    python test/test_ring_detection.py

生成合成测试图像, 运行 RingDetector, 对比检测结果与真值, 并可视化输出。

测试场景:
  1. 三环水平排列 (angle=0)
  2. 三环倾斜 +5度
  3. 三环倾斜 -8度
  4. 三环偏离画面中心
  5. 单环退化模式
  6. 无环
  7. 带噪声 + 模糊
  8. 小环 (模拟远距离)
"""

import sys
import os
import math

import cv2
import numpy as np

# ---- 将 agv_vision 包加入 path ----
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)  # agv_vision/
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector


# ============================================================
#  合成图像生成
# ============================================================

def make_ring_image(
    width=640, height=480,
    ring_defs=None,             # [(cx, cy, outer_r, inner_r, color_bgr), ...]
    bg_color=(200, 200, 200),
    noise_sigma=0,
    blur_ksize=0,
):
    """
    生成带同心圆环的合成图像。

    每个 ring_def 绘制一个同心圆环目标:
      外圈(填充色) → 中圈(挖空) → 内圈(填充色) → 核心(挖空)
    这样 HoughCircles 能检测到外圈和内圈的边缘。
    """
    img = np.full((height, width, 3), bg_color, dtype=np.uint8)

    if ring_defs is None:
        ring_defs = []

    for cx, cy, outer_r, inner_r, color in ring_defs:
        cv2.circle(img, (cx, cy), outer_r, color, -1)
        mid_r = int((outer_r + inner_r) * 0.5)
        cv2.circle(img, (cx, cy), mid_r, bg_color, -1)
        cv2.circle(img, (cx, cy), inner_r, color, -1)
        core_r = max(int(inner_r * 0.35), 2)
        cv2.circle(img, (cx, cy), core_r, bg_color, -1)

    if noise_sigma > 0:
        noise = np.random.normal(0, noise_sigma, img.shape).astype(np.int16)
        img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    if blur_ksize > 0 and blur_ksize % 2 == 1:
        img = cv2.GaussianBlur(img, (blur_ksize, blur_ksize), 1.5)

    return img


def make_three_rings(
    width=640, height=480,
    center_y=None,
    spacing_px=120,
    angle_deg=0.0,
    ring_radius=55,
    ring_color=(0, 0, 200),
    noise_sigma=0,
    blur_ksize=0,
):
    """
    生成三个同心圆环目标的合成图像, 可控制偏航角。

    返回: (image, ground_truth_centers)
    ground_truth_centers: [(x,y), (x,y), (x,y)] 按 x 排序
    """
    if center_y is None:
        center_y = height // 2

    cx_center = width // 2
    cy_center = center_y
    angle_rad = math.radians(angle_deg)
    cos_a, sin_a = math.cos(angle_rad), math.sin(angle_rad)

    offsets = [(-spacing_px, 0), (0, 0), (spacing_px, 0)]
    ring_defs = []
    gt_centers = []

    for dx, dy in offsets:
        rx = int(cx_center + dx * cos_a - dy * sin_a)
        ry = int(cy_center + dx * sin_a + dy * cos_a)
        gt_centers.append((float(rx), float(ry)))
        inner_r = int(ring_radius * 0.55)
        ring_defs.append((rx, ry, ring_radius, inner_r, ring_color))

    img = make_ring_image(
        width, height, ring_defs,
        noise_sigma=noise_sigma, blur_ksize=blur_ksize,
    )
    return img, gt_centers


# ============================================================
#  可视化
# ============================================================

def draw_gt(frame, gt_centers, gt_angle):
    """绘制真值标注 (绿色圆圈 + 连线)"""
    for i, (gx, gy) in enumerate(gt_centers):
        ix, iy = int(gx), int(gy)
        cv2.circle(frame, (ix, iy), 7, (0, 220, 0), 2)
        cv2.putText(frame, f'GT{i+1}', (ix + 10, iy - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 220, 0), 1)
    if len(gt_centers) >= 2:
        p1 = (int(gt_centers[0][0]), int(gt_centers[0][1]))
        p2 = (int(gt_centers[-1][0]), int(gt_centers[-1][1]))
        cv2.line(frame, p1, p2, (0, 220, 0), 1)
    cv2.putText(frame, f'GT angle={gt_angle:.1f}', (width - 160, height - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1)
    return frame


def make_panel(title, img, result, gt_centers, gt_angle, detector):
    """创建单张测试对比面板: 左=原图+真值, 右=检测结果"""
    h, w = img.shape[:2]

    # 左: 原图 + GT
    left = img.copy()
    draw_gt(left, gt_centers, gt_angle)

    # 右: 检测结果
    right = img.copy()
    detector.draw_overlay(right, result)

    pair = np.hstack([left, right])

    # 标题栏
    bar_h = 36
    title_bar = np.zeros((bar_h, w * 2, 3), dtype=np.uint8)
    cv2.putText(title_bar, title, (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    # 信息栏
    info_bar = np.zeros((30, w * 2, 3), dtype=np.uint8)
    if result['detected']:
        info = (
            f"rings={result['ring_count']}  "
            f"offset=({result['offset_x']:.1f}, {result['offset_y']:.1f})  "
            f"dist={result['distance']:.1f}  "
            f"angle={result.get('yaw_angle', 0):.2f}  "
            f"stable={result['stable']}"
        )
    else:
        info = "NOT DETECTED"
    cv2.putText(info_bar, info, (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180, 180, 180), 1)

    return np.vstack([title_bar, pair, info_bar])


# ============================================================
#  数值验证
# ============================================================

def angle_error(det, gt):
    err = det - gt
    while err > 180:
        err -= 360
    while err < -180:
        err += 360
    return err


def center_error(det_centers, gt_centers):
    if len(det_centers) != len(gt_centers):
        return float('inf')
    total = sum(
        math.sqrt((dx - gx) ** 2 + (dy - gy) ** 2)
        for (dx, dy), (gx, gy) in zip(det_centers, gt_centers)
    )
    return total / len(gt_centers)


# ============================================================
#  运行测试
# ============================================================

width, height = 640, 480
panels = []
test_log = []


def run_test(name, img, gt_centers, gt_angle, detector, expect_detected=True):
    result = detector.process_frame(img.copy())
    detector.reset_stability()

    ok = result['detected'] == expect_detected
    tag = 'PASS' if ok else 'FAIL'
    det_angle = result.get('yaw_angle', 0.0)

    line = f'[{tag}] {name}  |  det={result["detected"]} rings={result["ring_count"]} angle={det_angle:.2f} (gt={gt_angle:.1f})'
    if result['detected'] and expect_detected and len(gt_centers) >= 2:
        ae = angle_error(det_angle, gt_angle)
        line += f'  err={ae:.2f}'
        c3 = result.get('centers_3', [])
        if len(c3) == len(gt_centers):
            ce = center_error(c3, gt_centers)
            line += f'  center_err={ce:.1f}px'

    print(line)
    test_log.append(line)

    panel = make_panel(name, img, result, gt_centers, gt_angle, detector)
    panels.append(panel)
    return result


# --- 检测器配置 (合成图像参数偏宽松) ---
config = {
    'center_x': width // 2,
    'center_y': height // 2,
    'min_radius': 15,
    'max_radius': 180,
    'hough_param1': 80.0,
    'hough_param2': 0.65,
    'min_dist': 25,
    'stability_frames': 3,
    'stability_threshold': 10.0,
    'color_detect': False,
}
det = RingDetector(config)

print('=' * 70)
print('  Ring Detection Verification Test')
print('=' * 70)

# T1
img, gt = make_three_rings(width, height, spacing_px=120, angle_deg=0.0,
                           ring_radius=55, ring_color=(0, 0, 200))
run_test('T1: 3 rings horizontal (0 deg)', img, gt, 0.0, det)

# T2
img, gt = make_three_rings(width, height, spacing_px=120, angle_deg=5.0,
                           ring_radius=55, ring_color=(0, 0, 200))
run_test('T2: 3 rings tilted (+5 deg)', img, gt, 5.0, det)

# T3
img, gt = make_three_rings(width, height, spacing_px=120, angle_deg=-8.0,
                           ring_radius=55, ring_color=(0, 200, 0))
run_test('T3: 3 rings tilted (-8 deg)', img, gt, -8.0, det)

# T4
img, gt = make_three_rings(width, height, center_y=350, spacing_px=120,
                           angle_deg=3.0, ring_radius=55, ring_color=(200, 0, 0))
run_test('T4: 3 rings off-center (y=350, +3 deg)', img, gt, 3.0, det)

# T5: 单环
single = [(width // 2 + 40, height // 2 - 25, 55, 30, (0, 0, 200))]
img5 = make_ring_image(width, height, single)
run_test('T5: Single ring (fallback)', img5,
         [(float(width // 2 + 40), float(height // 2 - 25))], 0.0, det)

# T6: 无环
img6 = np.full((height, width, 3), (200, 200, 200), dtype=np.uint8)
cv2.rectangle(img6, (80, 80), (180, 180), (100, 100, 100), -1)
cv2.rectangle(img6, (420, 320), (520, 420), (150, 100, 50), -1)
run_test('T6: No rings', img6, [], 0.0, det, expect_detected=False)

# T7: 噪声
img, gt = make_three_rings(width, height, spacing_px=120, angle_deg=-3.0,
                           ring_radius=55, ring_color=(0, 0, 200),
                           noise_sigma=20, blur_ksize=3)
run_test('T7: 3 rings noisy (-3 deg)', img, gt, -3.0, det)

# T8: 小环
img, gt = make_three_rings(width, height, spacing_px=60, angle_deg=2.0,
                           ring_radius=25, ring_color=(0, 0, 200))
run_test('T8: 3 rings small/far (+2 deg)', img, gt, 2.0, det)


# ============================================================
#  输出
# ============================================================

print('\n' + '=' * 70)
n_pass = sum(1 for l in test_log if l.startswith('[PASS]'))
n_total = len(test_log)
print(f'  Results: {n_pass}/{n_total} passed')
print('=' * 70)

# 拼接可视化大图
cols = 2
rows = math.ceil(len(panels) / cols)
grid = []
for r in range(rows):
    row = []
    for c in range(cols):
        idx = r * cols + c
        if idx < len(panels):
            p = cv2.resize(panels[idx], (640 * 2, 280))
        else:
            p = np.zeros((280, 640 * 2, 3), dtype=np.uint8)
        row.append(p)
    grid.append(np.hstack(row))
final = np.vstack(grid)

# 保存
out_path = os.path.join(PROJECT_DIR, 'test_ring_results.png')
cv2.imwrite(out_path, final)
print(f'\nVisualization saved: {out_path}')

# 尝试显示
try:
    cv2.imshow('Ring Detection Test', final)
    print('Press any key to close...')
    cv2.waitKey(0)
    cv2.destroyAllWindows()
except Exception:
    print('(No GUI, image saved to file only)')

print('Done.')
