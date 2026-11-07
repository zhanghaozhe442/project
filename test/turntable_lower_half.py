#!/usr/bin/env python3
"""只检测转盘圆心下方物块的小脚本。

流程:
  1. RingDetector 用 HoughCircles 找画面中最大的圆，作为转盘。
  2. 取该圆圆心 (cx, cy)，把 YOLO ROI 设为 cy 以下。
  3. 只显示/统计圆心下方的物块，并画出转盘圆、圆心和分界线。

用法:
  python3 test/turntable_lower_half.py --camera 0 --res 640
  python3 test/turntable_lower_half.py --image test/turntable.png
  python3 test/turntable_lower_half.py --manual-center 320 210 --manual-radius 300

圆检测参数微调:
  --min-radius / --max-radius
      转盘可能横跨整个屏幕，max-radius 要放大 (例如 1200)。
  --hough-method gradient|alt|auto
      大转盘默认 gradient；ALT 对超大/残缺圆通常更严格。
  --hough-param2
      ALT 的圆度阈值 (0~1)；越大越严格，找不到圆就降低 (0.8 -> 0.6 -> 0.5)。
  --gradient-param2
      gradient 模式的累加器票数；越大越严格，找不到就降低 (40 -> 30 -> 20)。
  --gradient-support
      gradient 模式圆周边缘覆盖率要求；越低越宽松 (0.65 -> 0.5)。
  --min-dist
      两个候选圆圆心最小距离；画面噪声多时调大。
  --min-group-circles
      一组同心圆至少几圈才算有效；大转盘只检到外圈时设为 1。
  --hough-param1
      Canny 高阈值；边缘太少时降低 (100 -> 60)，噪声太多时提高。

按键:
  q 退出, s 保存当前画面。
"""

import argparse
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR in sys.path:
    sys.path.remove(PROJECT_DIR)
sys.path.insert(0, PROJECT_DIR)
sys.path.insert(0, SCRIPT_DIR)

from agv_vision.ring_detector import RingDetector
from agv_vision.yolo_detector import YoloDetector, DRAW_COLORS
from material_serial import open_camera, set_camera_resolution


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='只检测转盘圆心下方物块',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (省略自动选择)')
    p.add_argument('--image', default=None,
                   help='用单张图片代替摄像头')
    p.add_argument('--res', type=int, choices=(320, 640), default=640,
                   help='摄像头分辨率')
    p.add_argument('--model', default=os.path.join(PROJECT_DIR, 'best.onnx'),
                   help='YOLO onnx 模型路径')
    p.add_argument('--conf', type=float, default=0.35,
                   help='YOLO 置信度阈值')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值')
    p.add_argument('--input-size', type=int, default=320,
                   help='YOLO 输入尺寸')
    p.add_argument('--min-area', type=int, default=None,
                   help='物块最小面积 (默认 640=800, 320=200)')
    p.add_argument('--margin', type=int, default=0,
                   help='物块中心需低于转盘圆心的额外像素')

    p.add_argument('--manual-center', type=int, nargs=2, default=None,
                   metavar=('X', 'Y'),
                   help='手动指定转盘圆心，跳过圆检测结果')
    p.add_argument('--manual-radius', type=int, default=None,
                   help='手动指定转盘半径 (只用于绘制)')

    p.add_argument('--min-radius', type=int, default=100,
                   help='圆检测最小半径')
    p.add_argument('--max-radius', type=int, default=1500,
                   help='圆检测最大半径 (大转盘要放大)')
    p.add_argument('--hough-method', choices=('auto', 'alt', 'gradient'),
                   default='gradient',
                   help='HoughCircles 方法 (大转盘建议 gradient)')
    p.add_argument('--hough-param1', type=float, default=50.0,
                   help='Canny 高阈值')
    p.add_argument('--hough-param2', type=float, default=0.6,
                   help='ALT 圆度阈值 (0~1, 越小越宽松)')
    p.add_argument('--gradient-param2', type=float, default=20.0,
                   help='gradient 累加器票数 (越小越宽松)')
    p.add_argument('--gradient-support', type=float, default=0.2,
                   help='gradient 圆周边缘覆盖率 (越低越宽松)')
    p.add_argument('--min-dist', type=int, default=60,
                   help='候选圆圆心最小间距')
    p.add_argument('--min-group-circles', type=int, default=1,
                   help='同心圆最少圈数 (大转盘只检到外圈时用1)')
    p.add_argument('--show-circles', action='store_true',
                   help='画出所有候选圆 (调参时用)')

    args = p.parse_args(argv)
    if args.min_area is None:
        args.min_area = 800 if args.res == 640 else 200
    return args


def detect_largest_circle(ring, frame):
    """返回 (cx, cy, r, result)；未检测到圆返回 None。"""
    result = ring.process_frame(frame, detect_color=False)
    circles = result.get('circles') or []
    if not circles:
        return None, result
    return max(circles, key=lambda c: c[2]), result


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])

    ring = RingDetector({
        'center_x': args.res // 2,
        'center_y': args.res * 3 // 8,
        'min_radius': args.min_radius,
        'max_radius': args.max_radius,
        'hough_param1': args.hough_param1,
        'hough_param2': args.hough_param2,
        'hough_method': args.hough_method,
        'hough_gradient_param2': args.gradient_param2,
        'hough_gradient_support': args.gradient_support,
        'min_dist': args.min_dist,
        'min_group_circles': args.min_group_circles,
        'color_detect': False,
        'stability_frames': 1,
    })

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            raise SystemExit(f'无法读取图片: {args.image}')
        cap = None
        width, height = frame.shape[1], frame.shape[0]
    else:
        cap, cam_idx = open_camera(args.camera)
        if cap is None:
            raise SystemExit('找不到可用摄像头')
        width, height = set_camera_resolution(
            cap, args.res, int(args.res * 3 / 4))
        print(f'摄像头: {cam_idx} {width}x{height}')

    ring.set_center(width / 2.0, height / 2.0)
    detector = YoloDetector(
        model_path=args.model,
        conf=args.conf,
        iou=args.iou,
        input_size=args.input_size,
        center_x=width / 2.0,
        center_y=height / 2.0,
        roi=None,
        min_area=args.min_area,
    )

    print(f'图片尺寸: {width}x{height}')
    print(f'圆检测: method={ring.hough_method} '
          f'r=[{args.min_radius},{args.max_radius}] '
          f'param1={args.hough_param1} param2={args.hough_param2} '
          f'min_dist={args.min_dist} min_group={args.min_group_circles}')
    print('按键: q 退出, s 保存截图')

    save_dir = SCRIPT_DIR
    fps_t0, fps_n = time.time(), 0
    fps = 0.0

    while True:
        if cap is not None:
            ok, frame = cap.read()
            if not ok:
                print('读取摄像头失败')
                break
        else:
            frame = frame.copy()

        detected, result = detect_largest_circle(ring, frame)
        if args.manual_center is not None:
            cx, cy = args.manual_center
            radius = args.manual_radius or (detected[2] if detected else 0)
            center_src = 'manual'
        elif detected is not None:
            cx, cy, radius = detected
            center_src = 'hough'
        else:
            cx, cy = width // 2, height // 2
            radius = args.manual_radius or 0
            center_src = 'fallback'

        cx_i, cy_i = int(round(cx)), int(round(cy))
        lower_y = max(0, min(height, cy_i + args.margin))
        objects = []
        if lower_y < height:
            detector.set_roi([0, lower_y, width, height - lower_y])
            objects = detector.detect_all(frame)
            objects = [m for m in objects
                       if m['cy'] >= cy + args.margin]

        # ---- 绘制圆检测结果 ----
        if args.show_circles:
            for x, y, r in (result.get('circles') or []):
                cv2.circle(frame, (int(x), int(y)), int(r), (120, 120, 120), 1)
        if radius > 0:
            cv2.circle(frame, (cx_i, cy_i), int(radius), (255, 0, 0), 2)
        cv2.drawMarker(frame, (cx_i, cy_i), (0, 255, 255),
                       cv2.MARKER_CROSS, 24, 2)
        cv2.line(frame, (0, cy_i), (width - 1, cy_i), (0, 255, 255), 1)
        if lower_y < height:
            cv2.rectangle(frame, (0, lower_y), (width - 1, height - 1),
                          (0, 180, 0), 1)

        # ---- 绘制只在下半部分的物块 ----
        for m in objects:
            x1, y1, x2, y2 = [int(round(v)) for v in m['box']]
            color = DRAW_COLORS.get(m['color_id'], (200, 200, 200))
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            cv2.circle(frame, (m['cx'], m['cy']), 4, color, -1)
            cv2.putText(frame,
                        f"{m['color_name']}({m['color_id']}) "
                        f"{m['conf']:.2f} y={m['cy']}",
                        (x1, max(12, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

        fps_n += 1
        now = time.time()
        if now - fps_t0 >= 1.0:
            fps = fps_n / (now - fps_t0)
            fps_t0, fps_n = now, 0

        lines = [
            f'center=({cx_i},{cy_i}) r={int(radius)} src={center_src}',
            f'lower_y={lower_y} objects={len(objects)} fps={fps:.1f}',
            f'{ring.hough_method} p1={args.hough_param1:.0f} '
            f'p2={args.hough_param2:.2f} '
            f'gp2={args.gradient_param2:.0f}',
        ]
        for i, text in enumerate(lines):
            cv2.putText(frame, text, (10, 22 + i * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(frame, text, (10, 22 + i * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        cv2.imshow('Turntable Lower Half', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('s'):
            name = 'turntable_lower_' + time.strftime('%H%M%S') + '.png'
            path = os.path.join(save_dir, name)
            cv2.imwrite(path, frame)
            print(f'已保存: {path}')

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
