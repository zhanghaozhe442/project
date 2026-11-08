"""Offline audit only: no devices, windows, ROS node, or protocol write."""
import contextlib
import io
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.ring_digit_reader import RingDigitReader
from agv_vision.async_ring_identifier import AsyncRingIdentifier
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.ring_detector import RingDetector
from agv_vision.coord_converter import CoordConverter
from test_ring_place_grab import RingPlaceGrabTest

rng = np.random.default_rng(20261108)


def scene(label, font=cv2.FONT_HERSHEY_SIMPLEX, scale=.8, fg=0, bg=240):
    frame = np.full((160, 160, 3), bg, np.uint8)
    for radius, value in ((65, fg), (57, bg), (49, fg), (41, bg), (33, fg), (25, bg)):
        cv2.circle(frame, (80, 80), radius, (value,) * 3, -1)
    if label is not None:
        size, _ = cv2.getTextSize(str(label), font, scale, 2)
        cv2.putText(frame, str(label), (80-size[0]//2, 80+size[1]//2), font, scale,
                    (fg,)*3, 2, cv2.LINE_AA)
    return frame


def stats(rows):
    return dict(samples=len(rows), median_ms=float(np.median(rows)),
                p95_ms=float(np.percentile(rows, 95)), max_ms=float(max(rows)))


reader = RingDigitReader()
t = time.perf_counter()
with contextlib.redirect_stdout(io.StringIO()):
    reader.load()
load_ms = 1000*(time.perf_counter()-t)
cases = []


def add(group, name, label, frame):
    cases.append((group, name, label, frame))


for label in (1, 2, 3):
    base = scene(label)
    for turns in range(4):
        add('cardinal_rotations', f'{label}/{turns*90}', label, np.ascontiguousarray(np.rot90(base, turns)))
    for font in (cv2.FONT_HERSHEY_PLAIN, cv2.FONT_HERSHEY_DUPLEX,
                 cv2.FONT_HERSHEY_COMPLEX, cv2.FONT_HERSHEY_TRIPLEX):
        add('other_fonts', f'{label}/font{font}', label, scene(label, font=font))
    for angle in (-60, -30, 30, 60):
        matrix = cv2.getRotationMatrix2D((80, 80), angle, 1.)
        add('non_cardinal_rotations', f'{label}/{angle}', label,
            cv2.warpAffine(base, matrix, (160, 160), borderValue=(240,)*3))
    for scale in (.4, .55):
        add('small_digits', f'{label}/scale{scale}', label, scene(label, scale=scale))
    for kernel, sigma in ((3, .8), (5, 1.4), (7, 2.)):
        add('blur', f'{label}/sigma{sigma}', label, cv2.GaussianBlur(base, (kernel,kernel), sigma))
    for foreground in (200, 215):
        add('low_contrast', f'{label}/fg{foreground}', label, scene(label, fg=foreground))
    for width in (3, 7):
        frame = base.copy()
        frame[68:93, 80:80+width] = 240
        add('partial_occlusion', f'{label}/width{width}', label, frame)
    for std in (10, 20):
        frame = np.clip(base.astype(float)+rng.normal(0,std,base.shape),0,255).astype(np.uint8)
        add('noise', f'{label}/std{std}', label, frame)
for label in (None, 0, 4, 5, 6, 7, 8, 9):
    add('negative', str(label), None, scene(label))
results = []
for group, name, expected, frame in cases:
    t = time.perf_counter()
    actual, score = reader.read(frame, 80, 80, 65)
    results.append(dict(group=group, case=name, expected=expected, actual=actual,
                        confidence=score, elapsed_ms=1000*(time.perf_counter()-t)))

grouped = {}
for group in sorted({r['group'] for r in results}):
    rows = [r for r in results if r['group']==group]
    grouped[group] = dict(total=len(rows), correct=sum(r['actual']==r['expected'] for r in rows),
                         wrong_accept=sum(r['actual'] is not None and r['actual']!=r['expected'] for r in rows),
                         rejected=sum(r['actual'] is None for r in rows),
                         timing=stats([r['elapsed_ms'] for r in rows]))

frame = np.full((320,640,3),240,np.uint8)
for x,label in ((120,3),(320,2),(520,1)):
    frame[80:240,x-80:x+80] = scene(label)
dets = [dict(cx=x,cy=160.) for x in (120,320,520)]
result = dict(circles=[(x,160,r) for x in (120,320,520) for r in (25,33,41,49,57,65)],min_radius=25,radius=65)
batch_times = []
for _ in range(16):
    t = time.perf_counter()
    reader.annotate(frame,[dict(d) for d in dets],result)
    batch_times.append(1000*(time.perf_counter()-t))

flow = RingPlaceGrabTest.__new__(RingPlaceGrabTest)
flow.args = SimpleNamespace(min_radius=15)
flow.detector = RingDetector(dict(hough_method='gradient', min_radius=15,max_radius=75,
                                 min_dist=100,center_x=320,center_y=160))
flow.converter = CoordConverter()
flow.digit_reader = reader
flow._placed_rings,flow.ring_colors = set(),{1:1,2:2,3:3}
flow.slot_tracker = NumberedRingTracker(memory_seconds=1.5)
flow.identity_worker = AsyncRingIdentifier(reader)
main_times = []
first_confirmed = None
start = time.monotonic()
try:
    for _ in range(120):
        tick_start = time.monotonic()
        result = flow.detector.process_frame(frame)
        flow._detect_slots(result,frame)
        main_times.append(1000*(time.monotonic()-tick_start))
        if first_confirmed is None and flow._slot_labels == ['3','2','1']:
            first_confirmed = time.monotonic()-start
        time.sleep(max(0.,1/30-(time.monotonic()-tick_start)))
finally:
    flow.identity_worker.close(wait=True)

report = dict(date='2026-11-08',data='synthetic only; not field accuracy',seed=20261108,
              opencv=cv2.__version__,opencv_threads=cv2.getNumThreads(),load_ms=load_ms,
              groups=grouped,cases=results,three_ring_ocr_batch=stats(batch_times),
              asynchronous_main_loop=stats(main_times),first_identity_seconds=first_confirmed,
              final_ids=flow._slot_labels,
              note='Batch timings include crops+four orientations per ring. Main loop excludes GUI/ROS/Yolo and uses static frames, so optical flow fast path applies.')
output = ROOT/'agv_vision/docs/ring_ocr_review_20261108.json'
output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='cases'},ensure_ascii=False))
