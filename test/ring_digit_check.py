#!/usr/bin/env python3
"""只读图像验证环内数字；不打开摄像头/串口，不执行机械动作。"""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from agv_vision.ring_digit_reader import RingDigitReader, default_model_dir
from agv_vision.ring_detector import RingDetector
from agv_vision.numbered_ring_tracker import NumberedRingTracker


def self_test(model_dir, output_dir):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    reader = RingDigitReader(model_dir)
    reader.load()
    tracker = NumberedRingTracker()
    detector = RingDetector(dict(hough_method='gradient', color_detect=False,
                                center_x=320, center_y=160,
                                min_radius=15, max_radius=75, min_dist=100,
                                hough_gradient_param2=30))
    panels, report = [], []
    for layout in (((120, 3), (320, 2), (520, 1)), ((320, 2), (520, 1))):
        frame = np.full((320, 640, 3), 240, np.uint8)
        for x, label in layout:
            for radius, value in ((65, 0), (57, 240), (49, 0), (41, 240), (33, 0), (25, 240)):
                cv2.circle(frame, (x, 160), radius, (value,) * 3, -1)
            size, _ = cv2.getTextSize(str(label), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
            cv2.putText(frame, str(label), (x - size[0] // 2, 160 + size[1] // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
        start = time.monotonic()
        for _ in range(3):
            result = detector.process_frame(frame)
            centers = result.get('centers_3') or result.get('centers_2') or []
            detections = [dict(cx=x, cy=y) for x, y in centers]
            reader.annotate(frame, detections, result)
            output = tracker.update(detections, frame)
        labels = [str(item['slot_id']) for item in output]
        expected = [str(label) for _, label in layout]
        if labels != expected:
            raise RuntimeError(f'数字自检失败: expected={expected}, actual={labels}')
        display = frame.copy()
        detector.draw_overlay(display, result, labels=labels)
        for detection in detections:
            x, y, radius = (int(round(detection[key])) for key in ('cx', 'cy', 'outer_radius'))
            cv2.rectangle(display, (x - radius, y - radius), (x + radius, y + radius), (0, 140, 255), 1)
        cv2.rectangle(display, (0, 0), (639, 74), (240, 240, 240), -1)
        cv2.putText(display, 'OFFLINE: outer-circle ROI -> digit ID', (12, 27),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 100, 0), 2)
        cv2.putText(display, 'Hough center -> XY; visible IDs: ' + ','.join(labels), (12, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 100, 0), 1)
        panels.append(display)
        report.append(dict(expected=expected, actual=labels,
                           mean_pipeline_ms=(time.monotonic() - start) * 1000 / 3))
    image_path = output_dir / 'numbered_ring_preview.png'
    cv2.imwrite(str(image_path), np.vstack(panels))
    (output_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(dict(image=str(image_path), cases=report)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare-model', action='store_true')
    parser.add_argument('--model-dir', default=str(default_model_dir()))
    parser.add_argument('--image', help='现场照片或离线回放帧')
    parser.add_argument('--self-test', action='store_true', help='运行真实OCR及圆环检测的离线自检')
    parser.add_argument('--output-dir', default='/tmp/agv_ring_ocr_selfcheck')
    args = parser.parse_args()
    model_dir = Path(args.model_dir)
    if args.prepare_model:
        import rapidocr
        source = Path(rapidocr.__file__).parent / 'models' / 'PP-OCRv6_rec_small.onnx'
        if not source.is_file():
            parser.error('rapidocr安装包缺少PP-OCRv6_rec_small.onnx，请检查版本')
        model_dir.mkdir(parents=True, exist_ok=True)
        target = model_dir / source.name
        shutil.copy2(source, target)
        manifest = dict(model=source.name, sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                        source='RapidAI/RapidOCR 3.10.0 wheel', purpose='printed ring IDs 1/2/3')
        (model_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        print(json.dumps(manifest))
    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            parser.error('无法读取照片: ' + args.image)
        detector = RingDetector()
        result = detector.process_frame(frame)
        centers = result.get('centers_3') or result.get('centers_2') or (
            [(result['center_x'], result['center_y'])] if result['detected'] else [])
        detections = [dict(cx=x, cy=y) for x, y in centers]
        reader = RingDigitReader(model_dir)
        reader.load()
        start = time.monotonic()
        reader.annotate(frame, detections, result)
        print(json.dumps(dict(detections=detections, elapsed_ms=1000 * (time.monotonic() - start))))
    if args.self_test:
        self_test(model_dir, args.output_dir)
    if not args.prepare_model and not args.image and not args.self_test:
        parser.error('请指定 --prepare-model、--image 或 --self-test')


if __name__ == '__main__':
    main()
