"""NX部署自检：导入、GPU零图推理和数字模型加载；不打开相机或串口。"""

import importlib
import json
import os
from pathlib import Path
import platform
import sys
import time

import cv2
import numpy as np

from agv_vision.yolo_detector import YoloDetector
from agv_vision.ring_identity_cache import RingIdentityVision
from agv_vision.ring_detector import RingDetector
from agv_vision.qr_detector import QRDetector


def main():
    result = dict(host=platform.node(), python=sys.executable, version=sys.version,
                  opencv=cv2.__version__, numpy=np.__version__)
    for name in ('rclpy', 'cv_bridge', 'serial', 'onnxruntime', 'tensorrt', 'agv_interfaces.msg'):
        module = importlib.import_module(name)
        result[name] = str(getattr(module, '__version__', 'available'))
    detector = YoloDetector(model_path=os.environ['AGV_YOLO_MODEL'])
    try:
        image = np.zeros((detector.input_size, detector.input_size, 3), np.uint8)
        started = time.monotonic()
        detector.detect_all(image)
        result['yolo'] = dict(model=detector.model_path, backend=detector.backend,
                              warmup_sec=time.monotonic() - started)
    finally:
        if detector.backend == 'tensorrt':
            detector.net.close()
    identity = RingIdentityVision()
    try:
        identity.reader.load()
        result['ring_model'] = str(identity.reader.model_dir)
    finally:
        identity.close()
    ring = RingDetector()
    result['ring_zero_frame'] = bool(ring.process_frame(np.zeros((480, 640, 3), np.uint8)).get('detected'))
    QRDetector()
    result['qr_initialized'] = True
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
