#!/usr/bin/env python3
"""独立检查现有物块 ONNX：图片/文件夹/视频/摄像头，不使用 ROS 或串口。

示例（建议使用 conda project 环境）：
  python predict.py --source 0
  python predict.py --source photo.jpg --no-show
  python predict.py --source photos/ --conf 0.25 --no-show
  python predict.py --source video.mp4 --save-video --no-show
  python predict.py --source 2 --web
"""

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from agv_vision.yolo_detector import YoloDetector, DRAW_COLORS
from agv_vision.material_detector import COLOR_NAMES

IMAGE_SUFFIXES = {'.jpg', '.jpeg', '.png', '.bmp', '.webp', '.tif', '.tiff'}


class RuntimeNet:
    """把 ONNX Runtime 接到项目已有的 letterbox、解码及逐类 NMS。"""

    def __init__(self, model):
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = min(4, max(1, os.cpu_count() or 1))
        self.session = ort.InferenceSession(
            str(model), sess_options=options, providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if (len(inputs) != 1 or inputs[0].shape != [1, 3, 320, 320]
                or inputs[0].type != 'tensor(float)' or len(outputs) != 1
                or len(outputs[0].shape) != 3 or outputs[0].shape[:2] != [1, 10]):
            raise ValueError('本脚本适用于现有六类模型：输入 float32 [1,3,320,320]，输出 [1,10,N]')
        self.input_name = inputs[0].name
        self.blob = None

    def setInput(self, blob):
        self.blob = blob

    def forward(self):
        return self.session.run(None, {self.input_name: self.blob})[0]


class OnnxPredictor(YoloDetector):
    def __init__(self, model, conf, iou, backend):
        if backend == 'auto':
            try:
                import onnxruntime  # noqa: F401
            except ImportError:
                backend = 'opencv'
            else:
                backend = 'onnxruntime'
        self.runtime_name = backend
        if backend == 'opencv':
            super().__init__(str(model), conf=conf, iou=iou,
                             min_area=0, max_area=float('inf'))
        else:
            self.net = RuntimeNet(model)
            # RuntimeNet 提供与 OpenCV DNN 一致的接口，复用父类预处理和后处理。
            self.backend = 'opencv'
            self.input_size = 320
            self.model_path, self.conf, self.iou = str(model), conf, iou
            self.center_x = self.center_y = 160
            self.roi, self.min_area, self.max_area = None, 0, float('inf')
            self._canvas = self._canvas_shape = None

    def predict(self, frame):
        start = time.perf_counter()
        boxes, classes, scores = self._infer(frame)
        detections = [dict(class_id=int(cls), color_id=int(cls) + 1,
                           name=COLOR_NAMES.get(int(cls) + 1, str(cls)),
                           confidence=float(score), xyxy=[float(v) for v in box])
                      for box, cls, score in zip(boxes, classes, scores)]
        return detections, (time.perf_counter() - start) * 1000


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', type=Path, default=ROOT / 'best.onnx')
    parser.add_argument('--source', default='0', help='摄像头编号、图片、图片文件夹或视频路径')
    parser.add_argument('--backend', choices=('auto', 'onnxruntime', 'opencv'), default='auto')
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--iou', type=float, default=0.45)
    parser.add_argument('--width', type=int, default=640, help='摄像头请求宽度')
    parser.add_argument('--height', type=int, default=480, help='摄像头请求高度')
    parser.add_argument('--no-show', action='store_true', help='不打开窗口或浏览器预览')
    parser.add_argument('--web', action='store_true', help='使用浏览器预览；无桌面时自动启用')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--output', type=Path, help='输出目录；默认 predict_results/时间戳')
    parser.add_argument('--save-video', action='store_true', help='保存带检测框的视频')
    parser.add_argument('--max-frames', type=int, default=0, help='最多处理帧数；0不限')
    args = parser.parse_args(argv)
    if not args.model.is_file() or args.model.suffix.lower() != '.onnx':
        parser.error('--model 必须指向已有的 .onnx 文件')
    if not all(math.isfinite(v) and 0 < v <= 1 for v in (args.conf, args.iou)):
        parser.error('--conf 和 --iou 必须是 (0,1] 内的有限数值')
    if min(args.width, args.height) <= 0 or args.max_frames < 0:
        parser.error('宽高必须为正数，max-frames 不得为负数')
    if not 1 <= args.port <= 65535:
        parser.error('--port 必须在 1～65535')
    return args


def annotate(frame, detections, elapsed_ms, fps=None):
    display = frame.copy()
    height, width = frame.shape[:2]
    for item in detections:
        color = DRAW_COLORS.get(item['color_id'], (0, 255, 255))
        x1, y1, x2, y2 = [int(round(v)) for v in item['xyxy']]
        cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
        label = '%s(%d) %.2f' % (item['name'], item['color_id'], item['confidence'])
        (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .5, 1)
        top = max(0, y1 - th - baseline - 6)
        cv2.rectangle(display, (x1, top), (min(width - 1, x1 + tw + 6),
                      min(height - 1, top + th + baseline + 6)), (20, 20, 20), -1)
        cv2.putText(display, label, (x1 + 3, top + th + 2),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1, cv2.LINE_AA)
    label = 'ONNX %.1f ms | objects=%d' % (elapsed_ms, len(detections))
    if fps is not None:
        label += ' | FPS %.1f' % fps
    # 信息栏位于原图之外，保留位于上边缘的目标和置信度标签。
    display = cv2.copyMakeBorder(display, 32, 0, 0, 0, cv2.BORDER_CONSTANT,
                                value=(20, 20, 20))
    cv2.putText(display, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .5,
                (0, 255, 255), 1, cv2.LINE_AA)
    return display


def run(args):
    camera = args.source.isdecimal()
    source = Path(args.source).expanduser()
    if not camera and not source.exists():
        raise FileNotFoundError('输入不存在: ' + str(source))
    images = (sorted(p for p in source.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES)
              if source.is_dir() else [source] if source.suffix.lower() in IMAGE_SUFFIXES else [])
    if source.is_dir() and not images:
        raise ValueError('文件夹中没有支持的图片')
    output = args.output or Path(__file__).parent / 'predict_results' / time.strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=True)
    predictor = OnnxPredictor(args.model, args.conf, args.iou, args.backend)
    print('模型: %s | 后端: %s | OpenCV: %s' % (args.model, predictor.runtime_name, cv2.__version__))
    print('类别: 1=red 2=yellow 3=blue 4=green 5=black 6=lightblue；已关闭业务面积过滤')
    print('输出: %s' % output.resolve())

    cap = writer = viewer = None
    window = False
    count = 0
    durations = []
    ticks = deque(maxlen=30)
    try:
        if not args.no_show:
            from web_view import WebViewer, display_available
            window = display_available() and not args.web
            if not window:
                viewer = WebViewer('ONNX model prediction', port=args.port)
        if not images:
            cap = cv2.VideoCapture(int(args.source) if camera else str(source),
                                   cv2.CAP_V4L2 if camera and sys.platform.startswith('linux')
                                   else cv2.CAP_ANY)
            if not cap.isOpened():
                raise RuntimeError('无法打开输入: %s；摄像头可尝试 --source 2' % args.source)
            if camera:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        last_log = 0.0
        with (output / 'detections.jsonl').open('w', encoding='utf-8') as report:
            while not args.max_frames or count < args.max_frames:
                if images:
                    if count >= len(images):
                        break
                    name = str(images[count])
                    frame = cv2.imread(name)
                    if frame is None:
                        raise RuntimeError('无法读取图片: ' + name)
                else:
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        if camera:
                            raise RuntimeError('摄像头读取失败')
                        break
                    name = args.source
                ticks.append(time.perf_counter())
                fps = ((len(ticks) - 1) / (ticks[-1] - ticks[0])
                       if len(ticks) >= 2 and ticks[-1] > ticks[0] else None)
                detections, elapsed = predictor.predict(frame)
                durations.append(elapsed)
                display = annotate(frame, detections, elapsed, fps if not images else None)
                record = dict(source=name, frame=count, inference_ms=round(elapsed, 3),
                              width=frame.shape[1], height=frame.shape[0], detections=detections)
                report.write(json.dumps(record, ensure_ascii=False) + '\n')
                report.flush()
                if images:
                    destination = output / ('%04d_%s.jpg' % (count, images[count].stem))
                    if not cv2.imwrite(str(destination), display):
                        raise RuntimeError('无法保存图片: ' + str(destination))
                if args.save_video and not images:
                    if writer is None:
                        rate = cap.get(cv2.CAP_PROP_FPS)
                        rate = rate if math.isfinite(rate) and 0 < rate <= 240 else 30.
                        writer = cv2.VideoWriter(str(output / 'prediction.mp4'),
                                                 cv2.VideoWriter_fourcc(*'mp4v'), rate,
                                                 (display.shape[1], display.shape[0]))
                        if not writer.isOpened():
                            raise RuntimeError('无法创建输出视频')
                    writer.write(display)
                now = time.monotonic()
                if images or now - last_log >= 1.0:
                    labels = ', '.join('%s %.2f' % (d['name'], d['confidence']) for d in detections)
                    print('[%d] %.1f ms%s | %s' % (
                        count, elapsed, ' | %.1f FPS' % fps if fps and not images else '',
                        labels or '无检测目标'), flush=True)
                    last_log = now
                count += 1
                if viewer is not None:
                    viewer.update(display)
                if window:
                    cv2.imshow('ONNX prediction: q/Esc quit, any key next image', display)
                    key = cv2.waitKey(0 if images else 1) & 0xff
                else:
                    key = 0xff
                if viewer is not None:
                    key = ord(viewer.get_key() or '\x00')
                if key in (ord('q'), 27):
                    break
            if viewer is not None and images and count:
                print('图片推理完成，浏览器保留最后一张结果；按页面 q 或 Ctrl+C 退出。', flush=True)
                while viewer.get_key() != 'q':
                    time.sleep(.1)
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()
        if viewer is not None:
            viewer.close()
        if window:
            cv2.destroyAllWindows()
        if durations:
            steady = durations[1:] or durations
            timing_label = '平均推理（不含首帧）' if len(durations) > 1 else '首帧推理'
            print('完成 %d 帧 | %s %.1f ms | 结果 %s' %
                  (count, timing_label, sum(steady) / len(steady), output.resolve()))


def main():
    args = parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        print('\n已停止')
    except (ImportError, OSError, RuntimeError, ValueError, cv2.error) as error:
        print('错误: %s\n建议使用项目环境: conda run -n project python predict.py ...' % error,
              file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
