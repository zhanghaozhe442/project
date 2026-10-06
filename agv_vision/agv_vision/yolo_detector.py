#!/usr/bin/env python3
"""旧导入名兼容层: 识别统一使用TensorRT，不再加载ONNX。"""
from agv_vision.trt_detector import (
    TrtDetector, create_detector, DEFAULT_ENGINE_PATH, CLASS_TO_COLOR, DRAW_COLORS,
)

YoloDetector = TrtDetector
DEFAULT_MODEL_PATH = DEFAULT_ENGINE_PATH
