"""复核训练后的模型：ONNX一致性、未见过的Hershey场景、旧遮挡错误、CPU速度。"""
import argparse
import hashlib
import json
from pathlib import Path
import time
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import torch

from train_ring_digit_cnn import DigitCNN
from light_ring_digit_reader import LightRingDigitReader, normalize_ring, model_input

ROOT=Path(__file__).resolve().parent


def scene(label, turns=0, offset=0, occlusion=0):
    frame=np.full((160,160,3),240,np.uint8)
    for radius,value in ((65,0),(57,240),(49,0),(41,240),(33,0),(25,240)):
        cv2.circle(frame,(80,80),radius,(value,)*3,-1)
    if label is not None:
        size,_=cv2.getTextSize(str(label),cv2.FONT_HERSHEY_SIMPLEX,.8,2)
        cv2.putText(frame,str(label),(80-size[0]//2+offset,80+size[1]//2),
                    cv2.FONT_HERSHEY_SIMPLEX,.8,(0,)*3,2,cv2.LINE_AA)
    if occlusion:
        frame[68:93,80:80+occlusion]=240
    return np.ascontiguousarray(np.rot90(frame,turns))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model-dir',default=str(ROOT/'models/ring_digit_cnn'))
    args=p.parse_args()
    directory=Path(args.model_dir)
    reader=LightRingDigitReader(directory)
    start=time.perf_counter(); reader.load(); load_ms=1000*(time.perf_counter()-start)
    cases=[]
    for label in (1,2,3):
        for turns in range(4):
            image=scene(label,turns)
            actual,confidence=reader.read(image,80,80,65)
            cases.append(dict(case=f'digit{label}_rotation{turns*90}',expected=label,
                              actual=actual,confidence=confidence))
        for width in (3,7):
            image=scene(label,occlusion=width)
            actual,confidence=reader.read(image,80,80,65)
            cases.append(dict(case=f'digit{label}_occlusion{width}',expected=label,
                              rejection_allowed=True,actual=actual,confidence=confidence))
    for label in (None,0,4,5,6,7,8,9):
        actual,confidence=reader.read(scene(label),80,80,65)
        cases.append(dict(case=f'negative_{label}',expected=None,actual=actual,confidence=confidence))
    # 额外的块状物料/杂物负样本，不参与训练选模或阈值校准。
    extra=[]
    rng=np.random.default_rng(789)
    for index in range(300):
        image=scene(None)
        center=tuple(int(v) for v in rng.integers(65,95,2))
        color=tuple(int(v) for v in rng.integers(0,210,3))
        size=int(rng.integers(8,30))
        if index%2:
            cv2.circle(image,center,size,color,-1)
        else:
            cv2.rectangle(image,(center[0]-size,center[1]-size),(center[0]+size,center[1]+size),color,-1)
        patch=normalize_ring(image,80,80,65)
        extra.append(patch if patch is not None else np.ones((64,64),np.float32))
    extra_predictions=reader.predict_normalized(extra)
    extra_errors=[dict(index=i,prediction=p) for i,p in enumerate(extra_predictions) if p[0] is not None]

    patches=[normalize_ring(scene(label),80,80,65) for label in (1,2,3)]
    for _ in range(10): reader.predict_normalized(patches)
    times=[]
    for _ in range(200):
        start=time.perf_counter(); reader.predict_normalized(patches)
        times.append(1000*(time.perf_counter()-start))
    complete=[]
    frame=np.full((480,640,3),240,np.uint8)
    for x,label in ((120,3),(320,2),(520,1)):
        frame[160:320,x-80:x+80]=scene(label)
    result=dict(circles=[(x,240,r) for x in (120,320,520) for r in (25,33,41,49,57,65)],min_radius=25)
    for _ in range(100):
        start=time.perf_counter()
        reader.annotate(frame,[dict(cx=x,cy=240) for x in (120,320,520)],result)
        complete.append(1000*(time.perf_counter()-start))

    torch.set_num_threads(1)
    parity=[]
    for item,session in zip(reader.manifest['models'],reader.sessions):
        model=DigitCNN()
        model.load_state_dict(torch.load(directory/f'digit_{item["seed"]}.pt',map_location='cpu',weights_only=True)['state_dict'])
        model.eval()
        batch=np.asarray([model_input(image) for image in patches],np.float32)
        with torch.inference_mode():
            reference=model(torch.from_numpy(batch)).numpy()
        actual=session.run(None,{'image':batch})[0]
        error=float(np.max(np.abs(actual-reference)))
        if error>1e-3:
            raise RuntimeError('ONNX与训练模型不一致: '+str(error))
        parity.append(error)
    summarize=lambda rows:dict(median_ms=float(np.median(rows)),p95_ms=float(np.percentile(rows,95)),samples=len(rows))
    report=dict(onnx_max_errors=parity,load_ms=load_ms,cases=cases,
                clean_correct=sum(c['actual']==c['expected'] for c in cases if 'rotation' in c['case']),
                extra_ood=dict(count=300,false_accept=len(extra_errors),errors=extra_errors),
                three_ring_inference=summarize(times),three_ring_with_preprocessing=summarize(complete),
                warning='Synthetic evaluation only; no field accuracy claim. No thresholds changed by this evaluation.')
    # 真正走Hough和后台确认，避免只在人工提供圆心时通过。
    sys.path[:0]=[str(ROOT.parent),str(ROOT.parent/'test')]
    from test_ring_place_grab import RingPlaceGrabTest
    from agv_vision.async_ring_identifier import AsyncRingIdentifier
    from agv_vision.numbered_ring_tracker import NumberedRingTracker
    from agv_vision.coord_converter import CoordConverter
    from agv_vision.ring_detector import RingDetector
    flow=RingPlaceGrabTest.__new__(RingPlaceGrabTest)
    flow.args=SimpleNamespace(min_radius=20)
    flow.detector=RingDetector(dict(center_x=320,center_y=240,min_radius=20,max_radius=180,
                                    min_dist=30,hough_param1=100.,hough_param2=.85))
    flow.converter=CoordConverter()
    flow.digit_reader=reader
    flow.slot_tracker=NumberedRingTracker(memory_seconds=1.5)
    flow.identity_worker=AsyncRingIdentifier(reader)
    flow._placed_rings=set(); flow.ring_colors={1:1,2:2,3:3}
    started=time.monotonic(); first=None; loops=[]
    try:
        for _ in range(90):
            t=time.monotonic()
            result=flow.detector.process_frame(frame)
            flow._detect_slots(result,frame)
            loops.append(1000*(time.monotonic()-t))
            if first is None and flow._slot_labels==['3','2','1']:
                first=time.monotonic()-started
            time.sleep(max(0.,1/30-(time.monotonic()-t)))
    finally:
        flow.identity_worker.close(wait=True)
    report['real_hough_async_pipeline']=dict(final_ids=flow._slot_labels,first_all_ids_seconds=first,
                                           main_loop=summarize(loops),opencv_threads=cv2.getNumThreads())
    (directory/'deployment_evaluation.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report))


if __name__=='__main__':
    main()
