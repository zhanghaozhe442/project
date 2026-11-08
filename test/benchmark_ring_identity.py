#!/usr/bin/env python3
"""无相机/串口：对比同步识别与后台识别的实时圆心处理耗时。"""

import argparse
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.async_ring_identifier import AsyncRingIdentifier
from agv_vision.coord_converter import CoordConverter
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.ring_detector import RingDetector
from agv_vision.ring_digit_reader import RingDigitReader
from test_ring_place_grab import RingPlaceGrabTest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=90)
    parser.add_argument('--output', default='/tmp/agv_ring_async_benchmark.json')
    args = parser.parse_args()
    frame = np.full((320, 640, 3), 240, np.uint8)
    for x, label in ((120, 3), (320, 2), (520, 1)):
        for radius, value in ((65, 0), (57, 240), (49, 0), (41, 240), (33, 0), (25, 240)):
            cv2.circle(frame, (x, 160), radius, (value,) * 3, -1)
        size, _ = cv2.getTextSize(str(label), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
        cv2.putText(frame, str(label), (x - size[0] // 2, 160 + size[1] // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
    flow = RingPlaceGrabTest.__new__(RingPlaceGrabTest)
    flow.args = SimpleNamespace(min_radius=15)
    flow.detector = RingDetector(dict(hough_method='gradient', min_radius=15, max_radius=75,
                                     min_dist=100, center_x=320, center_y=160))
    flow.converter = CoordConverter()
    flow.digit_reader = RingDigitReader()
    flow.slot_tracker = NumberedRingTracker(memory_seconds=1.5)
    flow._placed_rings, flow.ring_colors = set(), {1: 1, 2: 2, 3: 3}

    def tick():
        start = time.perf_counter()
        result = flow.detector.process_frame(frame)
        flow._detect_slots(result, frame)
        return (time.perf_counter() - start) * 1000

    synchronous = [tick() for _ in range(7)][2:]
    flow.slot_tracker.reset()
    flow.identity_worker = AsyncRingIdentifier(flow.digit_reader)
    asynchronous = []
    try:
        for _ in range(args.frames):
            start = time.monotonic()
            asynchronous.append(tick())
            time.sleep(max(0., 1. / 30 - (time.monotonic() - start)))
        labels = list(flow._slot_labels)
    finally:
        flow.identity_worker.close(wait=True)
    summary = lambda rows: dict(median_ms=float(np.median(rows)), p95_ms=float(np.percentile(rows, 95)))
    report = dict(scene='synthetic Hough rings with real OCR, no camera/serial',
                  synchronous=summary(synchronous), asynchronous_main_loop=summary(asynchronous),
                  visible_labels=labels, async_samples=flow.identity_worker._sequence)
    if labels != ['3', '2', '1']:
        raise RuntimeError('后台环号未正确确认: ' + str(report))
    Path(args.output).write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
