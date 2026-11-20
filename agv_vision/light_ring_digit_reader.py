"""专用环内数字ONNX分类器；保留整圆上下文，拒绝低置信度及集成分歧。"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


def normalize_ring(gray, cx, cy, radius, size=64):
    """保留所有断开的笔画，不能只裁最大连通域以免把残缺3裁成1。"""
    if gray is None or not np.isfinite([cx, cy, radius]).all() or radius < 8:
        return None
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    half = int(np.ceil(radius))
    x, y = int(round(cx)), int(round(cy))
    if x-half < 0 or y-half < 0 or x+half >= gray.shape[1] or y+half >= gray.shape[0]:
        return None
    roi = gray[y-half:y+half+1, x-half:x+half+1].copy()
    yy, xx = np.ogrid[:roi.shape[0], :roi.shape[1]]
    inside = (xx-half)**2+(yy-half)**2 <= radius**2
    values = roi[inside]
    if values.size == 0:
        return None
    lo, hi = np.percentile(values, [5, 85])
    if hi-lo < 35:
        return None
    norm = np.clip((roi.astype(np.float32)-lo)/(hi-lo), 0., 1.)
    norm[~inside] = 1.
    return cv2.resize(norm, (size, size), interpolation=cv2.INTER_AREA)


def model_input(ring):
    """整圆+所有非圆线笔画的局部图；断开的3的各部分必须一起保留。"""
    mask=np.uint8(ring < .55)*255
    n,components,stats,_=cv2.connectedComponentsWithStats(mask)
    ink=np.zeros_like(mask)
    for index in range(1,n):
        x,y,w,h,area=stats[index]
        if area<1 or x==0 or y==0 or x+w>=64 or y+h>=64 or max(w,h)>42:
            continue
        if np.hypot(x+w/2-32,y+h/2-32)>23:
            continue
        comp=np.uint8(components[y:y+h,x:x+w]==index)*255
        contours,hierarchy=cv2.findContours(comp,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_SIMPLE)
        if hierarchy is not None and any(row[3]>=0 and cv2.contourArea(c)>.18*w*h
                                        for c,row in zip(contours,hierarchy[0])):
            continue
        ink[components==index]=255
    yy,xx=np.nonzero(ink)
    zoom=np.ones((64,64),np.float32)
    if len(xx):
        left,right,top,bottom=xx.min(),xx.max()+1,yy.min(),yy.max()+1
        crop=ring[top:bottom,left:right]
        side=max(crop.shape)+max(4,int(max(crop.shape)*.4))
        tile=np.ones((side,side),np.float32)
        y=(side-crop.shape[0])//2; x=(side-crop.shape[1])//2
        tile[y:y+crop.shape[0],x:x+crop.shape[1]]=crop
        zoom=cv2.resize(tile,(64,64),interpolation=cv2.INTER_CUBIC)
    return np.stack([ring,np.clip(zoom,0.,1.)])


class LightRingDigitReader:
    def __init__(self, model_dir, min_confidence=None, max_models=1):
        self.model_dir = Path(model_dir)
        self.sessions = None
        self.manifest = None
        self.requested_threshold = min_confidence
        self.max_models = None if max_models is None else max(1, int(max_models))

    def load(self):
        if self.sessions is not None:
            return
        import onnxruntime as ort
        manifest = json.loads((self.model_dir/'manifest.json').read_text())
        if manifest.get('backend') != 'tiny_digit_ensemble' or manifest.get('classes') != [0, 1, 2, 3]:
            raise RuntimeError('不支持的数字模型清单')
        if (manifest.get('input_channels') != 2 or
                manifest.get('preprocessing') != 'ring_context_and_all_ink_v2'):
            raise RuntimeError('模型输入版本不匹配，需要整圆与全部笔画双视图模型')
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        models = manifest['models'][:self.max_models] if self.max_models else manifest['models']
        sessions = []
        for item in models:
            path = self.model_dir/item['file']
            if hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
                raise RuntimeError('数字模型SHA256不符: '+str(path))
            sessions.append(ort.InferenceSession(str(path), sess_options=options,
                                                 providers=['CPUExecutionProvider']))
        if not sessions:
            raise RuntimeError('数字模型清单为空')
        self.manifest, self.sessions = manifest, sessions

    def predict_normalized(self, images):
        self.load()
        if not images:
            return []
        batch = np.asarray([model_input(image) for image in images], np.float32)
        predictions = []
        for session in self.sessions:
            logits = session.run(None, {session.get_inputs()[0].name: batch})[0]
            exp = np.exp(logits-logits.max(axis=1, keepdims=True))
            predictions.append(exp/exp.sum(axis=1, keepdims=True))
        probabilities = np.stack(predictions)
        labels = probabilities.argmax(axis=2)
        output = []
        for index in range(len(images)):
            label = int(labels[0, index])
            threshold=max(self.manifest.get('thresholds',{}).get(str(label),self.manifest['threshold']),
                          self.requested_threshold or 0.)
            scores = probabilities[:, index]
            confidence = float(scores[:, label].min())
            other = np.delete(scores, label, axis=1).max(axis=1)
            margin = float((scores[:, label]-other).min())
            valid = (label in (1, 2, 3) and np.all(labels[:, index] == label)
                     and confidence >= threshold and margin >= self.manifest['margin'])
            output.append((label, confidence) if valid else (None, 0.))
        return output

    def read(self, frame, cx, cy, radius):
        image = normalize_ring(frame, cx, cy, radius)
        return (None, 0.) if image is None else self.predict_normalized([image])[0]

    def annotate(self, frame, detections, result):
        images, valid = [], []
        for detection in detections:
            cx, cy = detection['cx'], detection['cy']
            radii = [float(r) for x, y, r in result.get('circles', [])
                     if np.hypot(x-cx, y-cy) <= max(5., .2*r)]
            radius = max(radii) if radii else result.get('radius', result.get('min_radius', 0.))
            detection.update(ring_id=None, id_confidence=0., outer_radius=radius)
            image = normalize_ring(frame, cx, cy, radius)
            if image is not None:
                images.append(image)
                valid.append(detection)
        for detection, (label, score) in zip(valid, self.predict_normalized(images)):
            detection.update(ring_id=label, id_confidence=score, id_source='tiny digit ensemble')
        return detections
