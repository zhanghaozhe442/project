import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT/'test')]
from agv_vision.ring_digit_reader import RingDigitReader
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.async_ring_identifier import AsyncRingIdentifier
from agv_vision.ring_detector import RingDetector
from agv_vision.ring_slot_tracker import RingSlotTracker
from agv_vision.coord_converter import CoordConverter
from test_ring_place_grab import RingPlaceGrabTest


def scene(label):
    frame = np.full((160,160,3),240,np.uint8)
    for r,v in ((65,0),(57,240),(49,0),(41,240),(33,0),(25,240)):
        cv2.circle(frame,(80,80),r,(v,)*3,-1)
    size,_ = cv2.getTextSize(str(label),cv2.FONT_HERSHEY_SIMPLEX,.8,2)
    cv2.putText(frame,str(label),(80-size[0]//2,80+size[1]//2),
                cv2.FONT_HERSHEY_SIMPLEX,.8,(0,)*3,2,cv2.LINE_AA)
    return frame


def stats(values):
    return dict(median_ms=float(np.median(values)),p95_ms=float(np.percentile(values,95)),
                max_ms=float(max(values)),samples=len(values))


def pipeline(reader, frames=100, move=False):
    base = np.full((480,640,3),240,np.uint8)
    for x,label in ((120,3),(320,2),(520,1)):
        base[160:320,x-80:x+80]=scene(label)
    flow = RingPlaceGrabTest.__new__(RingPlaceGrabTest)
    flow.args = SimpleNamespace(min_radius=20)
    flow.detector = RingDetector(dict(center_x=320,center_y=240,min_radius=20,max_radius=180,
                                     hough_param1=100.,hough_param2=.85,min_dist=30,
                                     stability_frames=8,stability_threshold=5.,color_detect=True))
    flow.converter = CoordConverter()
    flow.digit_reader = reader
    flow._placed_rings,flow.ring_colors = set(),{1:1,2:2,3:3}
    flow.slot_tracker = NumberedRingTracker(memory_seconds=1.5)
    flow.identity_worker = AsyncRingIdentifier(reader)
    costs=[]
    first=None
    started=time.monotonic()
    try:
        for index in range(frames):
            frame = base
            if move:
                dx = 6*np.sin(index/12.)
                frame=cv2.warpAffine(base,np.float32([[1,0,dx],[0,1,0]]),(640,480),borderValue=(240,)*3)
            t=time.monotonic()
            result=flow.detector.process_frame(frame)
            flow._detect_slots(result,frame)
            costs.append(1000*(time.monotonic()-t))
            if first is None and flow._slot_labels==['3','2','1']:
                first=time.monotonic()-started
            time.sleep(max(0.,1/30-(time.monotonic()-t)))
    finally:
        flow.identity_worker.close(wait=True)
    return dict(frame_size=[640,480],hough_method=flow.detector.hough_method,
                first_all_ids_seconds=first,final_ids=flow._slot_labels,
                opencv_threads_after_ocr=cv2.getNumThreads(),main_loop=stats(costs),
                submitted_samples=flow.identity_worker._sequence,
                includes='Hough + track association/optical flow + async polling; excludes GUI/ROS/Yolo')


report_path=ROOT/'agv_vision/docs/ring_ocr_review_20261108.json'
report=json.loads(report_path.read_text())
# Exactly the default production Hough configuration and 640x480 frames.
reader=RingDigitReader()
report['production_default_cold_static']=pipeline(reader)
report['production_default_warm_moving']=pipeline(reader,move=True)

# Verify digit mode never invokes the old positional initializer or ID assignment.
from unittest.mock import patch
with patch.object(RingSlotTracker,'_initialize',side_effect=AssertionError('old initializer called')), \
      patch.object(RingSlotTracker,'update',side_effect=AssertionError('old ID assignment called')):
    tracker=NumberedRingTracker()
    for _ in range(3):
        observed=tracker.update([dict(cx=100.,cy=100.,ring_id=3,id_confidence=.99)])
    assert [r['slot_id'] for r in observed]==[3]
report['old_positional_methods_not_called_in_digit_mode']=True

wrong=[row for row in report['cases'] if row['actual'] is not None and row['actual']!=row['expected']]
misread=[]
for row in wrong:
    label=int(row['expected'])
    width=int(row['case'].split('width')[1])
    original=scene(label)
    covered=original.copy()
    covered[68:93,80:80+width]=240
    tracker=NumberedRingTracker()
    outputs=[]
    for _ in range(3):
        actual,score=reader.read(covered,80,80,65)
        outputs=tracker.update([dict(cx=80.,cy=80.,ring_id=actual,id_confidence=score)])
    image_path=ROOT/'agv_vision/docs/ring_ocr_occlusion_misread_20261108.png'
    cv2.imwrite(str(image_path),np.hstack([original,covered]))
    misread.append(dict(expected=label,actual=actual,confidence=score,
                        confirmed_after_three=[r['slot_id'] for r in outputs],
                        image=str(image_path)))
report['repeatable_occlusion_misread']=misread

# 已放置物料存在时，真实后台还会执行一次YOLO；仅测耗时，不评估颜色准确率。
from agv_vision.yolo_detector import YoloDetector
t=time.perf_counter()
yolo=YoloDetector()
report['yolo_load_ms']=1000*(time.perf_counter()-t)
reader.load()
frame=np.full((480,640,3),240,np.uint8)
for x,label in ((120,3),(320,2),(520,1)):
    frame[160:320,x-80:x+80]=scene(label)
result=dict(circles=[(x,240,r) for x in (120,320,520) for r in (25,33,41,49,57,65)],min_radius=25,radius=65)
costs=[]
for _ in range(12):
    t=time.perf_counter()
    reader.annotate(frame,[dict(cx=x,cy=240.) for x in (120,320,520)],result)
    yolo.detect_all(frame)
    costs.append(1000*(time.perf_counter()-t))
report['three_ring_ocr_plus_yolo_batch']=stats(costs[2:])
report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:report[k] for k in ('production_default_cold_static',
                 'production_default_warm_moving','old_positional_methods_not_called_in_digit_mode',
                 'repeatable_occlusion_misread','three_ring_ocr_plus_yolo_batch')},ensure_ascii=False))
