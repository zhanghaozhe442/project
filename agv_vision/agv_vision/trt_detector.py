#!/usr/bin/env python3
"""
物块 YOLO 检测器 - TensorRT 后端 (Jetson NX 专用)

使用 best.engine (TensorRT FP16) 替代 OpenCV DNN,
避免 OpenCV >= 5.0 的依赖 (NX 系统 OpenCV 仅 4.2, 无法解析 YOLO26 Split 节点)。
GPU 内存管理用 ctypes 直接调 libcudart.so, 不依赖 pycuda。

接口与 yolo_detector.YoloDetector 完全一致:
  detect_all / find_target / box_width_to_mm / draw_overlay / set_center / set_roi
detect_all 每帧最多返回一个目标: 有效物块中检测框中心Y最大的物块。
find_target 仅检查该最下面物块的颜色, 不改选上方物块。

模型: best.engine (Ultralytics YOLO26n → ONNX → TensorRT FP16, 固定 320x320 输入)
  输出格式与 ONNX 一致: [1, 10, 2100] (4 xywh + 6 类别分数, sigmoid 后)
"""

import math
import os
import ctypes

import cv2
import numpy as np

try:
    import tensorrt as trt
    _TRT_AVAILABLE = True
except ImportError:
    _TRT_AVAILABLE = False

# TRT 8.4 内部用 np.bool (新版 numpy 已移除), 补回兼容
if not hasattr(np, 'bool'):
    np.bool = np.bool_

# CUDA Runtime via ctypes (无需 pycuda)
_cudart = None
try:
    _cudart = ctypes.CDLL('libcudart.so')
    # 函数签名
    _cudart.cudaMalloc.restype = ctypes.c_int
    _cudart.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
    _cudart.cudaFree.restype = ctypes.c_int
    _cudart.cudaFree.argtypes = [ctypes.c_void_p]
    # cudaMemcpyHostToDevice=1, DeviceToHost=2
    _cudart.cudaMemcpy.restype = ctypes.c_int
    _cudart.cudaMemcpy.argtypes = [ctypes.c_void_p, ctypes.c_void_p,
                                    ctypes.c_size_t, ctypes.c_int]
except OSError:
    pass


from agv_vision.material_detector import COLOR_NAMES

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS_DIR = os.path.dirname(os.path.dirname(PROJECT_DIR))
DEFAULT_ENGINE_PATH = os.path.join(WS_DIR, 'best.engine')

CLASS_TO_COLOR = {0: 1, 1: 2, 2: 3, 3: 4, 4: 5, 5: 6}

DRAW_COLORS = {
    1: (0, 0, 255),
    2: (0, 255, 255),
    3: (255, 0, 0),
    4: (0, 255, 0),
    5: (50, 50, 50),
    6: (255, 200, 0),
}


def _check_cuda(err, msg):
    if err != 0:
        raise RuntimeError(f'{msg} (cuda error {err})')


class TrtDetector:
    """物块 YOLO 检测器 (best.engine, TensorRT 后端, 无需 pycuda)"""

    def __init__(self, model_path=None, conf=0.25, iou=0.45,
                 input_size=320, center_x=160, center_y=120,
                 roi=None, min_area=200, max_area=80000):
        model_path = os.fspath(model_path or DEFAULT_ENGINE_PATH)
        if not model_path.lower().endswith('.engine'):
            raise ValueError('仅支持 TensorRT .engine 模型, 请传入 best.engine')
        if not _TRT_AVAILABLE:
            raise RuntimeError('TensorRT 未安装, TrtDetector 不可用。')
        if _cudart is None:
            raise RuntimeError('libcudart.so 加载失败, TrtDetector 不可用。')

        if not os.path.exists(model_path):
            raise FileNotFoundError(f'TRT 模型不存在: {model_path}')

        self.logger = trt.Logger(trt.Logger.WARNING)
        runtime = trt.Runtime(self.logger)
        with open(model_path, 'rb') as f:
            engine = runtime.deserialize_cuda_engine(f.read())

        if engine is None:
            raise RuntimeError(f'TRT 引擎反序列化失败: {model_path}')

        self.runtime = runtime
        self.engine = engine
        self.context = engine.create_execution_context()
        if self.context is None:
            raise RuntimeError('无法创建 TensorRT execution context')

        # 枚举 I/O binding, 用 ctypes 分配 GPU 内存
        self.bindings = []       # GPU 指针列表 (传给 execute_v2)
        self.io_info = []        # 每个 binding 的元数据
        self._device_ptrs = []   # 保存指针用于析构

        for i in range(engine.num_bindings):
            name = engine[i]
            shape = tuple(engine.get_binding_shape(name))
            dtype = trt.nptype(engine.get_binding_dtype(name))
            vol = int(np.prod(shape))
            nbytes = vol * np.dtype(dtype).itemsize

            # host: pagelocked numpy array
            host_mem = np.zeros(vol, dtype=dtype)

            # device: cudaMalloc
            dev_ptr = ctypes.c_void_p()
            err = _cudart.cudaMalloc(ctypes.byref(dev_ptr), nbytes)
            _check_cuda(err, f'cudaMalloc({name})')

            self.bindings.append(dev_ptr.value)
            self._device_ptrs.append(dev_ptr)
            self.io_info.append({
                'name': name,
                'shape': shape,
                'dtype': dtype,
                'host': host_mem,
                'dev_ptr': dev_ptr,
                'nbytes': nbytes,
                'is_input': engine.binding_is_input(name),
            })

        inputs = [b for b in self.io_info if b['is_input']]
        outputs = [b for b in self.io_info if not b['is_input']]
        if not inputs or not outputs:
            raise RuntimeError('TRT 引擎缺少输入或输出 binding')

        in_shape = inputs[0]['shape']
        self.trt_input_h = in_shape[2] if len(in_shape) == 4 else input_size
        self.trt_input_w = in_shape[3] if len(in_shape) == 4 else input_size
        self.output_info = outputs[0]

        self.model_path = model_path
        self.conf = conf
        self.iou = iou
        self.input_size = max(self.trt_input_w, self.trt_input_h)
        self.center_x = center_x
        self.center_y = center_y
        self.roi = roi
        self.min_area = min_area
        self.max_area = max_area

    def __del__(self):
        for ptr in getattr(self, '_device_ptrs', []):
            try:
                _cudart.cudaFree(ptr)
            except Exception:
                pass

    # ---------------- 配置 ----------------

    def set_center(self, x, y):
        self.center_x = x
        self.center_y = y

    def set_roi(self, roi):
        self.roi = roi

    # ---------------- 检测 ----------------

    def detect_all(self, frame):
        """每帧0或1个目标, 先过滤无效框/面积, 再按原始中心Y取最下面。"""
        roi_x, roi_y = 0, 0
        work = frame
        if self.roi:
            rx, ry, rw, rh = self.roi
            height, width = frame.shape[:2]
            if rx < 0 or ry < 0 or rw <= 0 or rh <= 0 or rx+rw > width or ry+rh > height:
                raise ValueError('检测 ROI 超出实际图像')
            work = frame[ry:ry + rh, rx:rx + rw]
            roi_x, roi_y = rx, ry

        boxes, class_ids, confs = self._infer(work)

        materials = []
        for (x1, y1, x2, y2), cls_idx, cf in zip(boxes, class_ids, confs):
            color_id = CLASS_TO_COLOR.get(int(cls_idx))
            if color_id is None:
                continue

            x1 += roi_x
            y1 += roi_y
            x2 += roi_x
            y2 += roi_y
            if not all(math.isfinite(float(v)) for v in (x1, y1, x2, y2, cf)):
                continue
            bw, bh = float(x2 - x1), float(y2 - y1)
            if bw < 1 or bh < 1:
                continue

            area = math.pi / 4.0 * bw * bh
            if area < self.min_area or area > self.max_area:
                continue

            cx = int(round((x1 + x2) / 2.0))
            cy = int(round((y1 + y2) / 2.0))
            offset_x = float(cx - self.center_x)
            offset_y = float(cy - self.center_y)

            materials.append({
                'color_id': color_id,
                'color_name': COLOR_NAMES.get(color_id, 'unknown'),
                'cx': cx,
                'cy': cy,
                'area': area,
                'offset_x': offset_x,
                'offset_y': offset_y,
                'distance': math.hypot(offset_x, offset_y),
                'box': (float(x1), float(y1), float(x2), float(y2)),
                'conf': float(cf),
                '_center_y': (y1 + y2) / 2.0,
            })

        if not materials:
            return []
        # 不按面积或置信度换成上方目标; 同一Y用置信度、面积、X确定稳定次序。
        target = max(materials, key=lambda m: (m['_center_y'], m['conf'], m['area'], -m['cx']))
        target.pop('_center_y')
        return [target]

    def find_target(self, frame, target_color_id):
        targets = [m for m in self.detect_all(frame)
                   if m['color_id'] == target_color_id]
        if not targets:
            return None
        return targets[0]

    # ---------------- 坐标换算 ----------------

    def box_width_to_mm(self, box, converter):
        if box is None:
            return None
        x1, y1, x2, y2 = box
        w_px = float(x2 - x1)
        if w_px < 1.0:
            return None
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        return converter.material_pixel_to_mm(cx, cy, w_px)

    # ---------------- 内部: TRT 推理 + 后处理 ----------------

    def _infer(self, img):
        h, w = img.shape[:2]
        size_h = self.trt_input_h
        size_w = self.trt_input_w

        # letterbox
        scale = min(size_w / w, size_h / h)
        nw, nh = int(round(w * scale)), int(round(h * scale))
        canvas = np.full((size_h, size_w, 3), 114, dtype=np.uint8)
        pad_x, pad_y = (size_w - nw) // 2, (size_h - nh) // 2
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = cv2.resize(
            img, (nw, nh), interpolation=cv2.INTER_LINEAR)

        # BGR → RGB, 归一化, NCHW
        blob = cv2.dnn.blobFromImage(
            canvas, 1.0 / 255.0, (size_w, size_h), swapRB=True, crop=False)

        # 找到输入 binding
        inp = [b for b in self.io_info if b['is_input']][0]
        np.copyto(inp['host'], blob.ravel())

        # host → device
        err = _cudart.cudaMemcpy(
            inp['dev_ptr'], inp['host'].ctypes.data_as(ctypes.c_void_p),
            inp['nbytes'], 1)  # HostToDevice=1
        _check_cuda(err, 'cudaMemcpy H2D')

        # 同步推理 (无需 stream)
        if not self.context.execute_v2(self.bindings):
            raise RuntimeError('TensorRT 推理执行失败, 不输出旧坐标')

        # device → host
        out = self.output_info
        err = _cudart.cudaMemcpy(
            out['host'].ctypes.data_as(ctypes.c_void_p), out['dev_ptr'],
            out['nbytes'], 2)  # DeviceToHost=2
        _check_cuda(err, 'cudaMemcpy D2H')

        # 解析输出
        raw = out['host'].reshape(out['shape'])
        if raw.shape[1] < raw.shape[-1]:
            pred = raw[0].T
        else:
            pred = raw[0]

        scores = pred[:, 4:]
        cls_ids = scores.argmax(axis=1)
        confs = scores.max(axis=1)
        mask = confs > self.conf
        if not mask.any():
            return [], [], []

        kept = pred[mask, :4]
        kept_cls = cls_ids[mask]
        kept_conf = confs[mask]

        xyxy = np.stack([
            kept[:, 0] - kept[:, 2] / 2.0,
            kept[:, 1] - kept[:, 3] / 2.0,
            kept[:, 0] + kept[:, 2] / 2.0,
            kept[:, 1] + kept[:, 3] / 2.0,
        ], axis=1)

        keep_idx = []
        for c in np.unique(kept_cls):
            idx = np.where(kept_cls == c)[0]
            sub = self._nms(xyxy[idx], kept_conf[idx], self.iou)
            keep_idx.extend(idx[sub].tolist())
        if not keep_idx:
            return [], [], []

        keep_idx = np.array(keep_idx)
        boxes = xyxy[keep_idx]
        class_ids = kept_cls[keep_idx]
        final_confs = kept_conf[keep_idx]

        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - pad_x) / scale
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - pad_y) / scale

        boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, w - 1)
        boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, h - 1)

        order = final_confs.argsort()[::-1]
        return (boxes[order].tolist(),
                class_ids[order].tolist(),
                final_confs[order].tolist())

    @staticmethod
    def _nms(boxes, scores, iou_thresh):
        x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
        areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
        order = scores.argsort()[::-1]

        keep = []
        while order.size > 0:
            i = order[0]
            keep.append(i)
            if order.size == 1:
                break
            xx1 = np.maximum(x1[i], x1[order[1:]])
            yy1 = np.maximum(y1[i], y1[order[1:]])
            xx2 = np.minimum(x2[i], x2[order[1:]])
            yy2 = np.minimum(y2[i], y2[order[1:]])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-9)
            order = order[1:][iou <= iou_thresh]

        return np.array(keep, dtype=int)

    # ---------------- 绘制 ----------------

    def draw_overlay(self, frame, materials, target_color_id=None,
                     missing_slots=None):
        ccx, ccy = int(round(self.center_x)), int(round(self.center_y))
        cv2.line(frame, (ccx - 15, ccy), (ccx + 15, ccy), (0, 255, 0), 1)
        cv2.line(frame, (ccx, ccy - 15), (ccx, ccy + 15), (0, 255, 0), 1)

        for mat in materials:
            cid = mat['color_id']
            color_bgr = DRAW_COLORS.get(cid, (200, 200, 200))
            is_target = (target_color_id is not None and cid == target_color_id)

            x1, y1, x2, y2 = [int(round(v)) for v in mat['box']]

            thickness = 3 if is_target else 1
            cv2.rectangle(frame, (x1, y1), (x2, y2), color_bgr, thickness)
            cv2.circle(frame, (mat['cx'], mat['cy']), 4, color_bgr, -1)

            label = f"{mat['color_name']}({cid}) {mat['conf']:.2f}"
            if is_target:
                label += " *"
            cv2.putText(frame, label, (x1, y1 - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_bgr, 1)

            if is_target:
                cv2.line(frame, (ccx, ccy), (mat['cx'], mat['cy']),
                         (0, 255, 255), 2)


def create_detector(model_path=None, conf=0.25, iou=0.45,
                    input_size=320, center_x=160, center_y=120,
                    roi=None, min_area=200, max_area=80000):
    """统一使用TensorRT; 缺少环境或模型时明确报错, 不退回ONNX/PyTorch。"""
    return TrtDetector(model_path, conf=conf, iou=iou,
                       input_size=input_size, center_x=center_x,
                       center_y=center_y, roi=roi,
                       min_area=min_area, max_area=max_area)
