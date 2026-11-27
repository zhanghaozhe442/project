#!/usr/bin/env python3
"""从原有 best.onnx 恢复的权重出发，加入负样本微调 YOLO26n (imgsz=320, 6类, end2end=False)。"""

from pathlib import Path
import sys
import torch
from ultralytics import YOLO

ROOT = Path('/home/zhanghaozhe/agv_vision')
TRAIN_DIR = ROOT / 'training'
INIT_PT = TRAIN_DIR / 'best_from_onnx.pt'
DATA_YAML = TRAIN_DIR / 'dataset' / 'data.yaml'


def main():
    model = YOLO(str(INIT_PT))
    # 确保与原 best.onnx 一致：关闭 end2end，输出 [1, 10, 2100]
    model.model.end2end = False
    if hasattr(model.model.model[-1], 'end2end'):
        model.model.model[-1].end2end = False

    results = model.train(
        data=str(DATA_YAML),
        project=str(TRAIN_DIR / 'runs'),
        name='robust_v2',
        exist_ok=True,
        end2end=False,
        epochs=150,
        patience=45,
        imgsz=320,
        batch=16,
        device=0,
        workers=4,
        optimizer='AdamW',
        lr0=0.0006,
        lrf=0.05,
        cls=0.8,
        weight_decay=0.0005,
        warmup_epochs=3.0,
        cos_lr=True,
        # 颜色敏感任务：严格限制色相抖动(防止 blue/lightblue 混淆)，加强亮度与几何鲁棒性
        hsv_h=0.008,
        hsv_s=0.35,
        hsv_v=0.40,
        degrees=15.0,
        translate=0.15,
        scale=0.50,
        fliplr=0.50,
        flipud=0.20,
        mosaic=0.80,
        close_mosaic=20,
        mixup=0.0,
        erasing=0.20,
        seed=42,
        verbose=True,
    )

    best_pt = TRAIN_DIR / 'runs' / 'robust_v2' / 'weights' / 'best.pt'
    print(f'\n[Export] Loading best checkpoint: {best_pt}')
    best_model = YOLO(str(best_pt))
    best_model.model.end2end = False
    if hasattr(best_model.model.model[-1], 'end2end'):
        best_model.model.model[-1].end2end = False

    onnx_path = best_model.export(
        format='onnx',
        imgsz=320,
        batch=1,
        dynamic=False,
        simplify=True,
    )
    print(f'[Export] Exported ONNX: {onnx_path}')

    # 验证 ONNX 输出形状与 OpenCV DNN / ONNX Runtime 兼容性
    import onnxruntime as ort
    import cv2
    sess = ort.InferenceSession(str(onnx_path), providers=['CPUExecutionProvider'])
    inp = sess.get_inputs()[0]
    out = sess.get_outputs()[0]
    print(f'[Verify ORT] input={inp.name} {inp.shape} {inp.type} -> output={out.name} {out.shape}')
    assert inp.shape == [1, 3, 320, 320], f'Unexpected input shape: {inp.shape}'
    assert out.shape[:2] == [1, 10], f'Unexpected output shape: {out.shape}'

    net = cv2.dnn.readNetFromONNX(str(onnx_path))
    print(f'[Verify OpenCV DNN] Loaded successfully with OpenCV {cv2.__version__}')


if __name__ == '__main__':
    main()
