"""后台环号识别：最多一个运行任务和一个最新待处理任务，不阻塞Hough定位。"""

from queue import Empty, Full, Queue
import math
import os
from threading import Event, Thread
import time


def identify_placed_materials(detections, materials, colors_to_ring, result):
    gate = max(10., float(result.get('min_radius', 0.)) * 1.5)
    candidates = {index: [] for index in range(len(detections))}
    for material in materials:
        ring, score = colors_to_ring.get(material.get('color_id')), float(material.get('conf', 0.))
        if ring is None or not math.isfinite(score) or score < 0.92:
            continue
        distances = [math.hypot(material['cx'] - d['cx'], material['cy'] - d['cy']) for d in detections]
        nearest = min(range(len(distances)), key=distances.__getitem__)
        if distances[nearest] <= gate:
            candidates[nearest].append((ring, score))
    for index, matches in candidates.items():
        if len(matches) != 1:
            continue
        ring, score = matches[0]
        detection = detections[index]
        digit = detection.get('ring_id')
        if digit is not None and digit != ring:
            detection.update(ring_id=None, id_confidence=0., id_conflict=True)
        elif digit is None:
            detection.update(ring_id=ring, id_confidence=score, id_source='placed material color')


class AsyncRingIdentifier:
    def __init__(self, reader, material_detector=None, interval=0.35, max_age=None):
        self.reader, self.material_detector = reader, material_detector
        if max_age is None:
            max_age = float(os.environ.get('AGV_RING_RESULT_MAX_AGE_SEC', '0.8'))
        self.interval, self.max_age = float(interval), float(max_age)
        self._jobs, self._results = Queue(maxsize=1), Queue(maxsize=1)
        self._stop = Event()
        self._thread = None
        self._last_submit = float('-inf')
        self._sequence = 0

    @staticmethod
    def _latest(queue, value):
        while True:
            try:
                queue.put_nowait(value)
                return
            except Full:
                try:
                    queue.get_nowait()
                except Empty:
                    pass

    def submit(self, frame, detections, result, context=()):
        now = time.monotonic()
        if (self._stop.is_set() or frame is None or not detections
                or now - self._last_submit < self.interval):
            return False
        self._last_submit = now
        self._sequence += 1
        metadata = dict(circles=list(result.get('circles', [])),
                        radius=result.get('radius', result.get('min_radius', 0.)),
                        min_radius=result.get('min_radius', 0.))
        job = (frame.copy(), [dict(d) for d in detections], metadata, context, now, self._sequence)
        self._latest(self._jobs, job)
        if self._thread is None:
            self._thread = Thread(target=self._run, name='ring-identity', daemon=True)
            self._thread.start()
        return True

    def _run(self):
        while not self._stop.is_set():
            try:
                frame, detections, result, context, captured, sequence = self._jobs.get(timeout=0.1)
            except Empty:
                continue
            try:
                self.reader.annotate(frame, detections, result)
                if context and self.material_detector is not None:
                    materials = self.material_detector.detect_all(frame)
                    identify_placed_materials(detections, materials, dict(context), result)
                for detection in detections:
                    detection['_identity_sample'] = sequence
                completed = (context, captured, detections, None)
            except Exception as error:
                completed = (context, captured, [], str(error))
            if not self._stop.is_set():
                self._latest(self._results, completed)

    def poll(self, context=()):
        try:
            received_context, captured, detections, error = self._results.get_nowait()
        except Empty:
            return []
        if received_context != context:
            return []
        if error is not None:
            raise RuntimeError('后台环号识别失败: ' + error)
        if time.monotonic() - captured > self.max_age:
            return []
        return detections

    def close(self, wait=False):
        self._stop.set()
        if wait and self._thread is not None:
            self._thread.join(timeout=2.)
