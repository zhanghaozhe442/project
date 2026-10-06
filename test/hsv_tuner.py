#!/usr/bin/env python3
"""
HSV 实时调参工具 - 可视化筛选结果

用滑动条实时调节 HSV 阈值, 直观查看二值蒙版和筛选后的彩色结果。
支持单区间 (普通颜色) 与双区间 (红色跨0度) 两种模式。

用法:
    python test/hsv_tuner.py --camera 0
    python test/hsv_tuner.py --camera 0 --preset red

窗口:
    HSV Tune      原始画面 + 蒙版叠加 (白=选中)
    HSV Mask      二值蒙版
    HSV Result    筛选后的彩色像素

按键:
    q            退出
    1~6          依次切换到 红/黄/蓝/绿/黑/浅蓝 的阈值
    d            手动切换 单区间/双区间 (红跨0度用)
    s            保存当前参数到 test/hsv_preset.json
    l            载入上次保存的参数
    c            打印成 MaterialDetector.hsv_ranges 配置格式
    r            重置为默认参数
"""

import argparse
import os
import sys
import json
import time

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.material_detector import MaterialDetector, COLOR_NAMES, NAME_TO_ID

# 默认参数 (MaterialDetector 中的典型值)
DEFAULTS = {
    'h1_low': 0, 'h1_high': 10,
    'h2_low': 156, 'h2_high': 180,
    's_low': 80, 's_high': 255,
    'v_low': 80, 'v_high': 255,
    'dual': False,
}

PRESET_PATH = os.path.join(SCRIPT_DIR, 'hsv_preset.json')

# 各颜色推荐的初始阈值 (来自 MaterialDetector.hsv_ranges)
PRESETS = {}
for cid, ranges in MaterialDetector().hsv_ranges.items():
    dual = len(ranges) > 1
    r0 = ranges[0]
    PRESETS[COLOR_NAMES[cid]] = {
        'h1_low': int(r0[0][0]), 'h1_high': int(r0[1][0]),
        'h2_low': int(ranges[1][0][0]) if dual else int(r0[0][0]),
        'h2_high': int(ranges[1][1][0]) if dual else int(r0[1][0]),
        's_low': int(r0[0][1]), 's_high': int(r0[1][1]),
        'v_low': int(r0[0][2]), 'v_high': int(r0[1][2]),
        'dual': dual,
    }


def parse_args():
    parser = argparse.ArgumentParser(description='HSV 实时调参工具')
    parser.add_argument('--camera', type=int, default=0, help='摄像头索引')
    parser.add_argument('--preset', type=str, default=None,
                        help='预置颜色: ' + ', '.join(PRESETS.keys()))
    return parser.parse_args()


def make_trackbars(params):
    """创建滑动条窗口"""
    cv2.namedWindow('HSV Tune')
    cv2.createTrackbar('H1 min', 'HSV Tune', params['h1_low'], 180, lambda v: None)
    cv2.createTrackbar('H1 max', 'HSV Tune', params['h1_high'], 180, lambda v: None)
    cv2.createTrackbar('H2 min', 'HSV Tune', params['h2_low'], 180, lambda v: None)
    cv2.createTrackbar('H2 max', 'HSV Tune', params['h2_high'], 180, lambda v: None)
    cv2.createTrackbar('S min', 'HSV Tune', params['s_low'], 255, lambda v: None)
    cv2.createTrackbar('S max', 'HSV Tune', params['s_high'], 255, lambda v: None)
    cv2.createTrackbar('V min', 'HSV Tune', params['v_low'], 255, lambda v: None)
    cv2.createTrackbar('V max', 'HSV Tune', params['v_high'], 255, lambda v: None)


def read_trackbars():
    """读取滑动条当前值"""
    get = cv2.getTrackbarPos
    return {
        'h1_low': get('H1 min', 'HSV Tune'),
        'h1_high': get('H1 max', 'HSV Tune'),
        'h2_low': get('H2 min', 'HSV Tune'),
        'h2_high': get('H2 max', 'HSV Tune'),
        's_low': get('S min', 'HSV Tune'),
        's_high': get('S max', 'HSV Tune'),
        'v_low': get('V min', 'HSV Tune'),
        'v_high': get('V max', 'HSV Tune'),
    }


def set_trackbars(params):
    """把参数写入滑动条"""
    cv2.setTrackbarPos('H1 min', 'HSV Tune', params['h1_low'])
    cv2.setTrackbarPos('H1 max', 'HSV Tune', params['h1_high'])
    cv2.setTrackbarPos('H2 min', 'HSV Tune', params['h2_low'])
    cv2.setTrackbarPos('H2 max', 'HSV Tune', params['h2_high'])
    cv2.setTrackbarPos('S min', 'HSV Tune', params['s_low'])
    cv2.setTrackbarPos('S max', 'HSV Tune', params['s_high'])
    cv2.setTrackbarPos('V min', 'HSV Tune', params['v_low'])
    cv2.setTrackbarPos('V max', 'HSV Tune', params['v_high'])


def build_mask(hsv, p):
    """根据参数生成二值蒙版"""
    low1 = np.array([p['h1_low'], p['s_low'], p['v_low']], np.uint8)
    high1 = np.array([p['h1_high'], p['s_high'], p['v_high']], np.uint8)
    mask = cv2.inRange(hsv, low1, high1)

    if p['dual']:
        low2 = np.array([p['h2_low'], p['s_low'], p['v_low']], np.uint8)
        high2 = np.array([p['h2_high'], p['s_high'], p['v_high']], np.uint8)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, low2, high2))
    return mask


def params_to_config(p):
    """转成 MaterialDetector.hsv_ranges 配置格式的字符串"""
    s = f"({p['s_low']}, {p['v_low']}) ~ ({p['s_high']}, {p['v_high']})"
    if p['dual']:
        return (
            f'[\n'
            f'    (np.array([{p["h1_low"]}, {p["s_low"]}, {p["v_low"]}]), '
            f'np.array([{p["h1_high"]}, {p["s_high"]}, {p["v_high"]}])),\n'
            f'    (np.array([{p["h2_low"]}, {p["s_low"]}, {p["v_low"]}]), '
            f'np.array([{p["h2_high"]}, {p["s_high"]}, {p["v_high"]}])),\n'
            f']'
        )
    return (
        f'[\n'
        f'    (np.array([{p["h1_low"]}, {p["s_low"]}, {p["v_low"]}]), '
        f'np.array([{p["h1_high"]}, {p["s_high"]}, {p["v_high"]}])),\n'
        f']'
    )


def apply_preset(name):
    """把某颜色预置参数写入滑动条, 返回预置参数"""
    p = dict(PRESETS[name])
    set_trackbars(p)
    return p


def main():
    args = parse_args()
    params = dict(DEFAULTS)
    current_color = None

    # 载入预置
    if args.preset:
        if args.preset in PRESETS:
            params.update(PRESETS[args.preset])
            current_color = args.preset
            print(f'已载入预置: {args.preset}')
        else:
            print(f'未知预置: {args.preset}, 可用: {", ".join(PRESETS.keys())}')

    # 载入上次保存
    elif os.path.exists(PRESET_PATH):
        with open(PRESET_PATH, 'r') as f:
            saved = json.load(f)
        params.update({k: v for k, v in saved.items() if k in params})
        print(f'已载入上次保存的参数: {PRESET_PATH}')

    # ---- 打开摄像头 (Windows 用 DirectShow, 避免 MSMF 卡读帧) ----
    if sys.platform.startswith('win'):
        cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    else:
        # Linux/Jetson: 用 V4L2 后端并强制 MJPG, 否则 640x480 会协商 YUYV 失败
        cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    if not cap.isOpened():
        print(f'无法打开摄像头 {args.camera}')
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'摄像头已打开: {actual_w}x{actual_h}')
    print('按键: 1~6 选颜色(红/黄/蓝/绿/黑/浅蓝) | d 双区间 | '
          's 保存 | l 载入 | c 打印配置 | r 重置 | q 退出')

    make_trackbars(params)
    set_trackbars(params)

    fps_counter = 0
    fps_timer = time.time()
    fps_display = 0.0

    dual = bool(params.get('dual', False))

    while True:
        ret, frame = cap.read()
        if not ret:
            print('读取帧失败')
            break

        params = read_trackbars()
        params['dual'] = dual
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = build_mask(hsv, params)

        # 三个可视化窗口
        overlay = frame.copy()
        overlay[mask > 0] = (overlay[mask > 0] * 0.5 + np.array([0, 200, 0]) * 0.5).astype(np.uint8)
        result = cv2.bitwise_and(frame, frame, mask=mask)

        # 掩码放大显示
        mask_display = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        mask_display[mask > 0] = (0, 255, 0)

        # 信息文字
        mode = 'DUAL' if params['dual'] else 'SINGLE'
        color_tag = f'[{current_color}] ' if current_color else ''
        info = (f'{color_tag}{mode} H1:[{params["h1_low"]},{params["h1_high"]}] '
                f'H2:[{params["h2_low"]},{params["h2_high"]}] '
                f'S:[{params["s_low"]},{params["s_high"]}] '
                f'V:[{params["v_low"]},{params["v_high"]}]')
        cv2.putText(overlay, info, (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.putText(overlay, f'{fps_display:.0f}fps', (10, actual_h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)

        # 轮廓标记 (筛选出的区域)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            if cv2.contourArea(cnt) < 50:
                continue
            cv2.drawContours(overlay, [cnt], -1, (0, 0, 255), 2)

        cv2.imshow('HSV Tune', overlay)
        cv2.imshow('HSV Mask', mask_display)
        cv2.imshow('HSV Result', result)

        # FPS
        fps_counter += 1
        elapsed = time.time() - fps_timer
        if elapsed >= 1.0:
            fps_display = fps_counter / elapsed
            fps_counter = 0
            fps_timer = time.time()

        # 按键
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif ord('1') <= key <= ord('6'):
            color_id = key - ord('0')
            name = COLOR_NAMES[color_id]
            params = apply_preset(name)
            dual = bool(params['dual'])
            current_color = name
            print(f'切换到 {name} (id={color_id}), '
                  f'{"双区间" if dual else "单区间"} 阈值')
        elif key == ord('d'):
            dual = not dual
            print(f'手动切换为 {"双区间(红)" if dual else "单区间"} 模式')
        elif key == ord('s'):
            params['dual'] = dual
            with open(PRESET_PATH, 'w') as f:
                json.dump(params, f, indent=2)
            print(f'参数已保存: {PRESET_PATH}')
        elif key == ord('l'):
            if os.path.exists(PRESET_PATH):
                with open(PRESET_PATH, 'r') as f:
                    params.update(json.load(f))
                dual = bool(params.get('dual', False))
                current_color = None
                set_trackbars(params)
                print('已载入保存的参数')
        elif key == ord('c'):
            print('MaterialDetector.hsv_ranges 配置:')
            print(params_to_config(params))
        elif key == ord('r'):
            params = dict(DEFAULTS)
            dual = bool(params.get('dual', False))
            current_color = None
            set_trackbars(params)
            print('已重置为默认参数')

    cap.release()
    cv2.destroyAllWindows()
    print('退出')


if __name__ == '__main__':
    main()
