#!/usr/bin/env python3
"""
物块 YOLO 检测节点 - 替代 MaterialDetector 的 HSV 识别逻辑

模型: best.onnx (Ultralytics YOLO26n 导出, 输入 1x3x320x320, 输出 [1, 10, 2100])
  - 输出 10 通道 = 4(xywh, 输入尺度像素) + 6 类别分数 (sigmoid 后)
  - 模型类别 {0:'1', 1:'2', ..., 5:'6'} -> 颜色编号 1-6
    (1=红, 2=黄, 3=蓝, 4=绿, 5=黑, 6=浅蓝, 与 material_detector.COLOR_NAMES 一致)

推理后端: OpenCV DNN (无需 ultralytics/onnxruntime)。
注意: 需 OpenCV >= 5.0 (旧版如 4.5.4 无法解析 YOLO26 的 Split 节点),
      本机用 conda env project 的 python 运行。

接口与 MaterialDetector 保持兼容:
  detect_all(frame)          检测全部物块, 返回 dict 列表
  find_target(frame, id)     指定颜色的最大物块或 None
  box_width_to_mm(box, cvt)  检测框 -> (x,y,z)mm (替代 contour_width_to_mm)
  draw_overlay(frame, mats)  绘制检测框/质心/标签/准心

detect_all 返回字段:
  {
    'color_id': int,        # 颜色编号 1-6
    'color_name': str,      # 颜色名称
    'cx': int, 'cy': int,   # 检测框中心 (原图坐标)
    'area': float,          # 等效轮廓面积 (内切椭圆 π/4·w·h, 与 HSV 轮廓面积可比)
    'offset_x/y': float,    # 相对准心偏移 (像素)
    'distance': float,      # 偏移距离 (像素)
    'box': (x1,y1,x2,y2),   # 检测框 (原图坐标)
    'conf': float,          # 置信度
  }
"""

import math
import os

import cv2
import numpy as np

from agv_vision.material_detector import COLOR_NAMES

# 项目根目录下的 best.onnx
PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL_PATH = os.environ.get('AGV_YOLO_MODEL', os.path.join(PROJECT_DIR, 'best.onnx'))

# ONNX 类别索引 -> 颜色编号 (模型 names: {0:'1', 1:'2', 2:'3', 3:'4', 4:'5', 5:'6'})
CLASS_TO_COLOR = {0: 1, 1: 2, 2: 3, 3: 4, 4: 5, 5: 6}

# 颜色编号 -> 绘制用 BGR (与 material_detector.draw_overlay 一致)
DRAW_COLORS = {
    1: (0, 0, 255),     # 红
    2: (0, 255, 255),   # 黄
    3: (255, 0, 0),     # 蓝
    4: (0, 255, 0),     # 绿
    5: (50, 50, 50),    # 黑
    6: (255, 200, 0),   # 浅蓝
}


class YoloDetector:
    """物块 YOLO 检测器 (best.onnx, OpenCV DNN 后端)"""

    def __init__(self, model_path=None, conf=0.25, iou=0.45,
                 input_size=320, center_x=160, center_y=120,
                 roi=None, min_area=200, max_area=80000):
        """
        :param model_path: best.onnx 路径 (默认项目根目录 best.onnx)
        :param conf: 置信度阈值
        :param iou: NMS IoU 阈值
        :param input_size: 模型输入尺寸 (320)
        :param center_x/y: 画面准心 (用于计算偏移)
        :param roi: 检测区域 [x, y, w, h] 或 None=全图
        :param min_area/max_area: 检测框等效面积过滤 (与 HSV 轮廓面积同量纲)
        """
        model_path = os.fspath(model_path or DEFAULT_MODEL_PATH)
        if not os.path.exists(model_path):
            raise FileNotFoundError(f'YOLO 模型不存在: {model_path}')
        self.backend = 'tensorrt' if model_path.lower().endswith('.engine') else 'opencv'
        if self.backend == 'tensorrt':
            from agv_vision.tensorrt_backend import TensorRTRunner
            self.net = TensorRTRunner(model_path)
            input_size = self.net.input_shape[-1]
        else:
            try:
                self.net = cv2.dnn.readNetFromONNX(model_path)
            except Exception as e:
                raise RuntimeError(
                    f'YOLO 模型加载失败 (OpenCV {cv2.__version__}): {e}\n'
                    '  当前ONNX需要兼容的OpenCV DNN；NX可指定TensorRT .engine模型'
                ) from e

        self.model_path = model_path
        self.conf = conf
        self.iou = iou
        self.input_size = input_size
        self.center_x = center_x
        self.center_y = center_y
        self.roi = roi
        self.min_area = min_area
        self.max_area = max_area
        self._canvas = None
        self._canvas_shape = None

    # ---------------- 配置 ----------------

    def set_center(self, x, y):
        """设置画面准心"""
        self.center_x = x
        self.center_y = y

    def set_roi(self, roi):
        """设置ROI检测区域 [x, y, w, h] 或 None"""
        self.roi = roi

    # ---------------- 检测 ----------------

    def detect_all(self, frame):
        """
        检测画面中所有物块 (YOLO, 替代 HSV detect_all)

        :param frame: BGR图像
        :return: list of dict (字段见模块注释)
        """
        # ROI 裁切
        roi_x, roi_y = 0, 0
        work = frame
        if self.roi:
            rx, ry, rw, rh = self.roi
            work = frame[ry:ry + rh, rx:rx + rw]
            roi_x, roi_y = rx, ry

        boxes, class_ids, confs = self._infer(work)

        materials = []
        for (x1, y1, x2, y2), cls_idx, cf in zip(boxes, class_ids, confs):
            color_id = CLASS_TO_COLOR.get(int(cls_idx))
            if color_id is None:
                continue

            # 检测框 -> 原图坐标
            x1 += roi_x
            y1 += roi_y
            x2 += roi_x
            y2 += roi_y
            bw, bh = float(x2 - x1), float(y2 - y1)
            if bw < 1 or bh < 1:
                continue

            # 等效轮廓面积: 内切椭圆 π/4·w·h (圆的轮廓面积 ≈ π/4·外接框面积)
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
            })

        return materials

    def find_target(self, frame, target_color_id):
        """
        在画面中查找指定颜色的物料

        :param frame: BGR图像
        :param target_color_id: 目标颜色编号 (1-6)
        :return: dict (物料信息) 或 None (未找到)
        """
        targets = [m for m in self.detect_all(frame)
                   if m['color_id'] == target_color_id]
        if not targets:
            return None
        # 选择面积最大的 (最可靠的检测)
        return max(targets, key=lambda m: m['area'])

    # ---------------- 坐标换算 ----------------

    def box_width_to_mm(self, box, converter):
        """
        用检测框水平像素宽度估算深度, 换算三维坐标 (x,y,z) mm

        与原 MaterialDetector.contour_width_to_mm 语义一致:
          pixel_diameter = 框宽度 (对应原 boundingRect 最右-最左)
          Z = f_avg * material_diameter_mm / pixel_diameter, X/Y 用框中心换算

        :param box: (x1, y1, x2, y2) 检测框
        :param converter: CoordConverter 实例
        :return: (x_mm, y_mm, z_mm) 或 None
        """
        if box is None:
            return None
        x1, y1, x2, y2 = box
        w_px = float(x2 - x1)
        if w_px < 1.0:
            return None
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        return converter.material_pixel_to_mm(cx, cy, w_px)

    # ---------------- 内部: 推理 + 后处理 ----------------

    def _infer(self, img):
        """
        对一张 BGR 图做 YOLO 推理 + NMS

        :param img: BGR 图像
        :return: (boxes, class_ids, confs) 原图坐标系
        """
        h, w = img.shape[:2]
        size = self.input_size

        # letterbox: 等比缩放 + 灰边填充到 size x size (复用画布缓冲)
        scale = size / max(h, w)
        nw, nh = int(round(w * scale)), int(round(h * scale))
        pad_x, pad_y = (size - nw) // 2, (size - nh) // 2
        if self._canvas is None or self._canvas_shape != (h, w, size):
            self._canvas = np.full((size, size, 3), 114, dtype=np.uint8)
            self._canvas_shape = (h, w, size)
        canvas = self._canvas
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = cv2.resize(
            img, (nw, nh), interpolation=cv2.INTER_LINEAR)

        blob = cv2.dnn.blobFromImage(
            canvas, 1.0 / 255.0, (size, size), swapRB=True, crop=False)
        if getattr(self, 'backend', 'opencv') == 'tensorrt':
            out = self.net.infer(blob)[0]
        else:
            self.net.setInput(blob)
            out = self.net.forward()[0]        # (4+nc, N)
        pred = out.T                        # (N, 4+nc)

        # 置信度过滤
        scores = pred[:, 4:]                # (N, nc) sigmoid 后分数
        cls_ids = scores.argmax(axis=1)
        confs = scores.max(axis=1)
        mask = confs > self.conf
        if not mask.any():
            return [], [], []
        kept = pred[mask, :4]
        kept_cls = cls_ids[mask]
        kept_conf = confs[mask]

        # xywh -> xyxy (letterbox 坐标)
        xyxy = np.stack([
            kept[:, 0] - kept[:, 2] / 2.0,
            kept[:, 1] - kept[:, 3] / 2.0,
            kept[:, 0] + kept[:, 2] / 2.0,
            kept[:, 1] + kept[:, 3] / 2.0,
        ], axis=1)

        # 逐类 NMS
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

        # letterbox 坐标 -> 原图坐标
        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - pad_x) / scale
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - pad_y) / scale

        # 裁到原图范围内
        boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, w - 1)
        boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, h - 1)

        order = final_confs.argsort()[::-1]
        return (boxes[order].tolist(),
                class_ids[order].tolist(),
                final_confs[order].tolist())

    @staticmethod
    def _nms(boxes, scores, iou_thresh):
        """单类 NMS, 返回保留的索引数组 (按分数降序)"""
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
        """
        绘制 YOLO 检测结果 (原地修改)

        :param frame: 图像
        :param materials: detect_all() 返回的列表
        :param target_color_id: 当前目标颜色编号 (高亮显示)
        :param missing_slots: 兼容参数 (未使用)
        """
        # 绘制准心
        ccx, ccy = int(round(self.center_x)), int(round(self.center_y))
        cv2.line(frame, (ccx - 15, ccy), (ccx + 15, ccy), (0, 255, 0), 1)
        cv2.line(frame, (ccx, ccy - 15), (ccx, ccy + 15), (0, 255, 0), 1)

        for mat in materials:
            cid = mat['color_id']
            color_bgr = DRAW_COLORS.get(cid, (200, 200, 200))
            is_target = (target_color_id is not None and cid == target_color_id)

            x1, y1, x2, y2 = [int(round(v)) for v in mat['box']]

            # 绘制检测框 (目标加粗)
            thickness = 3 if is_target else 1
            cv2.rectangle(frame, (x1, y1), (x2, y2), color_bgr, thickness)

            # 绘制质心
            cv2.circle(frame, (mat['cx'], mat['cy']), 4, color_bgr, -1)

            # 标签 (颜色名 + 置信度)
            label = f"{mat['color_name']}({cid}) {mat['conf']:.2f}"
            if is_target:
                label += " *"
            cv2.putText(frame, label, (x1, y1 - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_bgr, 1)

            # 如果是目标，画线连到准心
            if is_target:
                cv2.line(frame, (ccx, ccy), (mat['cx'], mat['cy']),
                         (0, 255, 255), 2)
