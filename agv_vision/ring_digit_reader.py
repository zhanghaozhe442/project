"""读取环内印刷数字；只接受完整的1/2/3，不从左右位置推断身份。"""

from pathlib import Path

import cv2
import numpy as np


def default_model_dir():
    """优先选用实拍微调后的轻量 CNN v5；若不存在则回退到 RapidOCR。"""
    root = Path(__file__).resolve().parents[1]
    ws_root = Path(__file__).resolve().parents[3] if len(Path(__file__).resolve().parents) > 3 else root
    for candidate in (
        root / 'agv_vision' / 'models' / 'ring_digit_cnn_v5',
        root / 'models' / 'ring_digit_cnn_v5',
        ws_root / 'models' / 'ring_digit_cnn_v5',
    ):
        if (candidate / 'manifest.json').is_file():
            return candidate
    source = root / 'models' / 'ring_ocr'
    if source.is_dir() or (source.parents[1] / 'setup.py').is_file():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('agv_vision')) / 'ring_ocr'
        return installed if installed.is_dir() else source
    except (ImportError, LookupError):
        return source


class RingDigitReader:
    def __init__(self, model_dir=None, min_confidence=0.92, engine=None,
                 upright_first=False, rotation_margin=0.08, threads=2, use_cuda=False):
        """upright_first: 先只识别正向，读不出的才补另外3个方向（朝向基本固定时约快4倍）。
        threads: ONNX Runtime 线程数，0=按CPU核数自动。use_cuda: 'auto'/True/False。"""
        self.model_dir = Path(model_dir or default_model_dir())
        self.min_confidence = float(min_confidence)
        self.engine = engine
        self.upright_first = bool(upright_first)
        self.rotation_margin = float(rotation_margin)
        self.threads = int(threads)
        self.use_cuda = use_cuda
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
        except ImportError as error:
            raise RuntimeError('缺少环号OCR依赖，请安装 requirements-ring-ocr.txt') from error
        import os
        threads = self.threads if self.threads > 0 else max(1, os.cpu_count() or 1)
        use_cuda = self.use_cuda
        if use_cuda == 'auto':
            try:
                import onnxruntime
                use_cuda = 'CUDAExecutionProvider' in onnxruntime.get_available_providers()
            except ImportError:
                use_cuda = False
        self.engine = RapidOCR(params={
            'Global.use_det': False, 'Global.use_cls': False,
            'Global.model_root_dir': str(self.model_dir),
            'Global.log_level': 'warning',
            'Rec.model_path': str(next(self.model_dir.glob('*rec*.onnx'))),
            'Rec.rec_batch_num': 12,
            'EngineConfig.onnxruntime.intra_op_num_threads': threads,
            'EngineConfig.onnxruntime.inter_op_num_threads': 1,
            'EngineConfig.onnxruntime.use_cuda': bool(use_cuda),
        })
        self.backend_info = f'RapidOCR threads={threads} cuda={bool(use_cuda)} upright_first={self.upright_first}'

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

    def _recognize(self, crops, turns_list):
        images = [cv2.cvtColor(np.ascontiguousarray(np.rot90(crop, turns)), cv2.COLOR_GRAY2BGR)
                  for crop in crops for turns in turns_list]
        if not images:
            return []
        result = self.engine.recognize_txt(images)
        texts, confidences = result.txts, result.scores
        if texts is None or confidences is None or len(texts) != len(images) or len(confidences) != len(images):
            raise RuntimeError('OCR批量输出数量与输入不一致，停止环号输出')
        step = len(turns_list)
        return [(list(texts[i:i + step]), list(confidences[i:i + step])) for i in range(0, len(images), step)]

    def _read_crops(self, crops):
        self.load()
        if not self.upright_first:
            return [self._select_digit(t, c) for t, c in self._recognize(crops, range(4))]
        # 快速路径：只识别正向；读不出的再补 90/180/270 度。
        outputs = [self._select_digit(t, c) for t, c in self._recognize(crops, (0,))]
        retry = [i for i, (label, _) in enumerate(outputs) if label is None]
        for i, (t, c) in zip(retry, self._recognize([crops[i] for i in retry], (1, 2, 3))):
            outputs[i] = self._select_digit(t, c)
        return outputs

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
        if len(ranked) > 1 and ranked[0][1] - ranked[1][1] < self.rotation_margin:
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
