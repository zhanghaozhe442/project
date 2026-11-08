"""读取环内印刷数字；只接受完整的1/2/3，不从左右位置推断身份。"""

from pathlib import Path

import cv2
import numpy as np


def default_model_dir():
    source = Path(__file__).resolve().parents[1] / 'models' / 'ring_ocr'
    if source.is_dir() or (source.parents[1] / 'setup.py').is_file():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('agv_vision')) / 'ring_ocr'
        return installed if installed.is_dir() else source
    except (ImportError, LookupError):
        return source


class RingDigitReader:
    def __init__(self, model_dir=None, min_confidence=0.92, engine=None):
        self.model_dir = Path(model_dir or default_model_dir())
        self.min_confidence = float(min_confidence)
        self.engine = engine
        self._light_reader = None
        manifest = self.model_dir / 'manifest.json'
        if engine is None and manifest.is_file():
            import json
            if json.loads(manifest.read_text()).get('backend') == 'tiny_digit_ensemble':
                from agv_vision.light_ring_digit_reader import LightRingDigitReader
                self._light_reader = LightRingDigitReader(self.model_dir, self.min_confidence)

    def load(self):
        if self._light_reader is not None:
            self._light_reader.load()
            return
        if self.engine is not None:
            return
        if not list(self.model_dir.glob('*rec*.onnx')):
            raise RuntimeError(f'缺少环号OCR模型: {self.model_dir}；请先运行 test/ring_digit_check.py --prepare-model')
        try:
            from rapidocr import RapidOCR
            self.engine = RapidOCR(params={
                'Global.use_det': False, 'Global.use_cls': False,
                'Global.model_root_dir': str(self.model_dir),
                'Global.log_level': 'warning',
                'Rec.model_path': str(next(self.model_dir.glob('*rec*.onnx'))),
                'Rec.rec_batch_num': 12,
                'EngineConfig.onnxruntime.intra_op_num_threads': 2,
                'EngineConfig.onnxruntime.inter_op_num_threads': 1,
            })
        except ImportError as error:
            raise RuntimeError('缺少环号OCR依赖，请安装 requirements-ring-ocr.txt') from error

    @staticmethod
    def crop_digit(frame, cx, cy, radius):
        if frame is None or not np.isfinite([cx, cy, radius]).all() or radius < 8:
            return None
        # 外圆内部为身份识别ROI；不得用数字框中心替代Hough圆心。
        half = int(np.ceil(radius))
        x, y = int(round(cx)), int(round(cy))
        left, top = max(0, x - half), max(0, y - half)
        right, bottom = min(frame.shape[1], x + half + 1), min(frame.shape[0], y + half + 1)
        if right <= left or bottom <= top:
            return None
        roi = frame[top:bottom, left:right]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
        if np.ptp(gray) < 40:
            return None
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        yy, xx = np.ogrid[:len(gray), :gray.shape[1]]
        center = np.array([cx - left, cy - top])
        mask[((xx - center[0]) ** 2 + (yy - center[1]) ** 2) > (radius * 0.94) ** 2] = 0
        count, components, stats, centroids = cv2.connectedComponentsWithStats(mask)
        candidates = []
        for index in range(1, count):
            bx, by, width, height, area = stats[index]
            distance = np.linalg.norm(centroids[index] - center)
            if (area < 6 or height < 6 or height > radius * 1.3 or width > height * 1.5
                    or distance > radius * 0.7 or bx == 0 or by == 0
                    or bx + width >= gray.shape[1] or by + height >= gray.shape[0]):
                continue
            component = np.uint8(components[by:by + height, bx:bx + width] == index) * 255
            contours, hierarchy = cv2.findContours(component, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
            # 同心圆线条含大面积内孔；1/2/3字形无此内孔，保留其原始笔画。
            if hierarchy is not None and any(
                    h[3] >= 0 and cv2.contourArea(contour) > 0.15 * width * height
                    for contour, h in zip(contours, hierarchy[0])):
                continue
            candidates.append((area / (1. + distance / radius), bx, by, width, height))
        if not candidates:
            return None
        _, bx, by, width, height = max(candidates)
        digit = gray[by:by + height, bx:bx + width]
        pad = max(4, int(height * 0.3))
        digit = cv2.copyMakeBorder(digit, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        return cv2.resize(digit, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)

    def read(self, frame, cx, cy, radius):
        if self._light_reader is not None:
            return self._light_reader.read(frame, cx, cy, radius)
        crop = self.crop_digit(frame, cx, cy, radius)
        if crop is None:
            return None, 0.0
        return self._read_crops([crop])[0]

    def _read_crops(self, crops):
        self.load()
        rotated = [cv2.cvtColor(np.ascontiguousarray(np.rot90(crop, turns)), cv2.COLOR_GRAY2BGR)
                   for crop in crops for turns in range(4)]
        result = self.engine.recognize_txt(rotated)
        texts, confidences = result.txts, result.scores
        if texts is None or confidences is None or len(texts) != len(rotated) or len(confidences) != len(rotated):
            raise RuntimeError('OCR批量输出数量与输入不一致，停止环号输出')
        return [self._select_digit(texts[index:index + 4], confidences[index:index + 4])
                for index in range(0, len(rotated), 4)]

    def _select_digit(self, texts, confidences):
        scores = {}
        for raw_text, raw_confidence in zip(texts, confidences):
            text, confidence = str(raw_text).strip(), float(raw_confidence)
            if text in ('1', '2', '3') and np.isfinite(confidence):
                label = int(text)
                scores[label] = max(scores.get(label, 0.0), confidence)
        ranked = sorted(scores.items(), key=lambda item: item[1], reverse=True)
        if not ranked or ranked[0][1] < self.min_confidence:
            return None, 0.0
        if len(ranked) > 1 and ranked[0][1] - ranked[1][1] < 0.08:
            return None, 0.0
        return ranked[0]

    def annotate(self, frame, detections, result):
        if self._light_reader is not None:
            return self._light_reader.annotate(frame, detections, result)
        circles = result.get('circles', [])
        valid, crops = [], []
        for detection in detections:
            cx, cy = detection['cx'], detection['cy']
            radii = [float(r) for x, y, r in circles
                     if np.hypot(x - cx, y - cy) <= max(5., 0.2 * r)]
            radius = max(radii) if radii else result.get('radius', result.get('min_radius', 0.))
            crop = self.crop_digit(frame, cx, cy, radius)
            detection.update(ring_id=None, id_confidence=0., outer_radius=radius)
            if crop is not None:
                valid.append(detection)
                crops.append(crop)
        if crops:
            for detection, (label, score) in zip(valid, self._read_crops(crops)):
                detection.update(ring_id=label, id_confidence=score, id_source='printed digit')
        return detections
