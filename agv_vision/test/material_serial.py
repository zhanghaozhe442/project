#!/usr/bin/env python3
"""
物块识别 + 串口发送 (全部物块, 多块发送) - 带 ROI, YOLO 可选

识别管线:
  yolo=1 (默认): TensorRT best.engine 识别物块, 仅选最下面的物块
  yolo=0:        只用原 HSV 颜色逻辑 (MaterialDetector.detect_all) 检测全部物块
  之后: contour_width_to_mm (最右-最左像素宽度) 换算三维坐标并发 RawData(0x33)

用法:
  python material_serial.py [摄像头索引] [串口设备] [0=仅HSV|1=YOLO+HSV]
  例: python material_serial.py            # YOLO+HSV, 摄像头自动
      python material_serial.py 0          # 仅 HSV
      python material_serial.py 3 /dev/ttyUSB0 1

只处理画面上方 3/5 区域，忽略下方区域
"""

import cv2
import numpy as np
import math
import sys
import time
import os

# 添加项目路径
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.material_detector import MaterialDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol

# 保留旧函数名供历史脚本使用, 模型识别统一走TensorRT。
WS_DIR = os.path.dirname(os.path.dirname(PROJECT_DIR))
YOLO_MODEL_PATH = os.path.join(WS_DIR, 'best.engine')
YOLO_CONF = 0.125

INT16_MIN = -32768
INT16_MAX = 32767

# 颜色映射 (BGR格式)
COLOR_MAP = {
    'red': (0, 0, 255),
    'green': (0, 255, 0),
    'blue': (255, 0, 0),
    'yellow': (0, 255, 255),
    'orange': (0, 165, 255),
    'purple': (255, 0, 255),
    'pink': (255, 192, 203),
    'black': (0, 0, 0),
    'white': (255, 255, 255),
    'gray': (128, 128, 128),
}


def clamp_int16(v):
    return max(INT16_MIN, min(INT16_MAX, int(round(v))))


def apply_roi(frame, roi_ratio=3/5):
    """
    应用 ROI，只保留画面上方 roi_ratio 部分
    Args:
        frame: 输入图像
        roi_ratio: 保留比例 (默认 3/5)
    Returns:
        roi_frame: ROI 区域图像
        roi_offset: ROI 在原始图像中的偏移量 (y_start)
    """
    h, w = frame.shape[:2]
    roi_height = int(h * roi_ratio)
    roi_frame = frame[0:roi_height, 0:w]
    return roi_frame, 0  # 偏移量为 0，因为从顶部开始


def get_color_rgb(color_name):
    """根据颜色名称获取 BGR 颜色值"""
    return COLOR_MAP.get(color_name.lower(), (255, 255, 255))


def load_yolo_model(path=YOLO_MODEL_PATH):
    """加载TensorRT，失败明确报错，不退回其他模型后端。"""
    from agv_vision.trt_detector import TrtDetector
    print(f'✅ 加载 TensorRT 模型: {path}')
    return TrtDetector(model_path=path, conf=YOLO_CONF, min_area=100)


def yolo_detect_boxes(model, img, conf=YOLO_CONF):
    """
    先用 YOLO 定位所有 circle(物块) 的像素框

    :param model: YOLO 模型 (None 则直接返回空)
    :param img: BGR 图像 (roi 坐标系)
    :param conf: 置信度阈值
    :return: [(x1, y1, x2, y2), ...] roi 坐标系的检测框
    """
    if model is None:
        return []
    return [material['box'] for material in model.detect_all(img)]


def detect_materials_in_boxes(detector, img, boxes, pad_ratio=0.05):
    """
    对每个 YOLO 框区域运行原 HSV 逻辑精检物块

    :param detector: MaterialDetector
    :param img: BGR 图像 (roi 坐标系)
    :param boxes: [(x1,y1,x2,y2), ...] roi 坐标系检测框
    :return: materials 列表, 轮廓/质心已偏移回 roi 坐标系
    """
    h, w = img.shape[:2]
    materials = []

    for (x1, y1, x2, y2) in boxes:
        # 轻微外扩, 避免把物块裁掉边缘
        pw = (x2 - x1) * pad_ratio
        ph = (y2 - y1) * pad_ratio
        rx1 = max(0, int(x1 - pw))
        ry1 = max(0, int(y1 - ph))
        rx2 = min(w, int(x2 + pw))
        ry2 = min(h, int(y2 + ph))
        if rx2 - rx1 < 10 or ry2 - ry1 < 10:
            continue

        crop = img[ry1:ry2, rx1:rx2]
        crop_mats = detector.detect_all(crop)

        # 轮廓/质心从 crop 坐标偏移回 roi 坐标
        dx, dy = rx1, ry1
        for m in crop_mats:
            m = dict(m)
            m['contour'] = m['contour'] + np.array([dx, dy])
            m['cx'] += dx
            m['cy'] += dy
            m['offset_x'] = m['cx'] - detector.center_x
            m['offset_y'] = m['cy'] - detector.center_y
            m['distance'] = math.hypot(m['offset_x'], m['offset_y'])
            materials.append(m)

    return materials


def list_video_indices():
    """列出当前 /dev/video* 的索引 (升序)"""
    idxs = []
    try:
        for name in os.listdir('/sys/class/video4linux'):
            if name.startswith('video'):
                idxs.append(int(name[len('video'):]))
    except OSError:
        pass
    return sorted(idxs)


def _is_integrated(idx):
    """该 video 节点是否内置摄像头 (Integrated)"""
    try:
        with open(f'/sys/class/video4linux/video{idx}/name') as f:
            return 'integrated' in f.read().lower()
    except OSError:
        return False


def find_usb_camera_indices():
    """从 /dev/v4l/by-id 找 USB 摄像头采集节点 (video-index0) 的索引"""
    idxs = []
    try:
        entries = os.listdir('/dev/v4l/by-id')
    except OSError:
        return idxs
    for name in sorted(entries):
        if name.startswith('usb') and name.endswith('-video-index0'):
            try:
                target = os.readlink(os.path.join('/dev/v4l/by-id', name))
                idxs.append(int(os.path.basename(target)[len('video'):]))
            except Exception:
                continue
    return idxs


RESOLUTION = (320, 240)


def set_camera_resolution(cap, w=640, h=480):
    """
    把摄像头设成指定分辨率 (默认 640x480, 由 RESOLUTION 传入实际值)。

    很多 USB 相机只有 MJPEG 才支持较高分辨率, 先指定 MJPG 格式再设宽高,
    等驱动生效后返回实际分辨率。

    :return: (实际w, 实际h)
    """
    try:
        cap.set(cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
    except Exception:
        pass
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    time.sleep(0.3)

    rw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or w
    rh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or h
    return rw, rh


class _VideoFileCapture:
    """按视频FPS读取，保留VideoCapture的get/set/release接口。"""
    def __init__(self, cap):
        self.cap = cap
        fps = cap.get(cv2.CAP_PROP_FPS)
        self.period = 1.0 / (fps if math.isfinite(fps) and fps > 0 else 30.0)
        self.next_frame = None

    def read(self):
        now = time.monotonic()
        if self.next_frame is not None and self.next_frame > now:
            time.sleep(self.next_frame - now)
        self.next_frame = time.monotonic() + self.period
        return self.cap.read()

    def get(self, prop): return self.cap.get(prop)
    def set(self, prop, value): return self.cap.set(prop, value)
    def release(self): return self.cap.release()
    def isOpened(self): return self.cap.isOpened()


def open_camera(preferred=None):
    """
    自动打开能真正出图的摄像头 (Linux V4L2)。

    候选顺序: 指定索引 -> 外接USB摄像头 -> 内置摄像头 -> 其余 /dev/video*。
    每个候选都做 VideoCapture + 真正 read 一帧验证
    (有些节点能 open 但取不到帧, 如 metadata 子设备, 直接跳过)。

    :param preferred: 用户指定的首选索引 (可 None)
    :return: (cap, used_index) 或 (None, -1)
    """
    if isinstance(preferred, (str, os.PathLike)):
        filename = os.fspath(preferred)
        if not os.path.isfile(filename):
            print('❌ 视频文件不存在: ' + filename)
            return None, -1
        cap = cv2.VideoCapture(filename)
        if not cap.isOpened():
            cap.release()
            return None, -1
        return _VideoFileCapture(cap), filename
    if sys.platform.startswith('win'):
        for idx in (([preferred] if preferred is not None else []) + [1, 0]):
            cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
            if cap.isOpened():
                return cap, idx
        return None, -1

    usb_idxs = find_usb_camera_indices()
    external = [i for i in usb_idxs if not _is_integrated(i)]
    builtin = [i for i in usb_idxs if _is_integrated(i)]
    others = [i for i in list_video_indices()
              if i not in usb_idxs and i != preferred]

    candidates = []
    for idx in ([preferred] if preferred is not None else []) \
            + external + builtin + others:
        if idx not in candidates:
            candidates.append(idx)

    for idx in candidates:
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f'  - /dev/video{idx}: 无法打开')
            continue

        cap.set(cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        set_camera_resolution(cap, *RESOLUTION)

        # 真正取一帧验证 (metadata 子设备能 open 但取不到帧)
        got = False
        for _ in range(3):
            ok, frame = cap.read()
            if ok and frame is not None and frame.size > 0:
                got = True
                break
        if got:
            print(f'  - /dev/video{idx}: ✅ 可用')
            return cap, idx

        cap.release()
        print(f'  - /dev/video{idx}: 能打开但取不到帧, 跳过')

    return None, -1


def parse_args(argv):
    """
    命令行参数解析 (宽松, 顺序任意):

      python material_serial.py                 yolo+hsv, 摄像头自动
      python material_serial.py 0               仅HSV (关YOLO)
      python material_serial.py 1               yolo+hsv
      python material_serial.py 3 /dev/ttyUSB0  指定摄像头/串口
      python material_serial.py 3 /dev/ttyUSB0 0
      也支持: --camera 3  --port /dev/ttyUSB0  --yolo 0

    :return: (camera_index|None, port|None, yolo 0/1)
    """
    camera = None
    port = None
    yolo = 0
    i = 0
    while i < len(argv):
        t = argv[i]
        if t in ('--camera', '-c'):
            if i + 1 < len(argv):
                camera = int(argv[i + 1])
            i += 2
            continue
        if t in ('--port', '-p'):
            if i + 1 < len(argv):
                port = argv[i + 1]
            i += 2
            continue
        if t in ('--yolo', '-y'):
            if i + 1 < len(argv) and argv[i + 1] in ('0', '1'):
                yolo = int(argv[i + 1])
            i += 2
            continue
        if t in ('0', '1'):
            yolo = int(t)
        elif t.isdigit():
            if camera is None:
                camera = int(t)
        elif port is None:
            port = t
        i += 1
    return camera, port, yolo


def main():
    # 参数: 摄像头索引(可选) / 串口设备(可选) / yolo开关(0或1, 默认1=yolo+hsv)
    preferred, port_arg, yolo_enable = parse_args(sys.argv[1:])
    port = port_arg or ('COM3' if sys.platform.startswith('win')
                        else '/dev/ttyUSB1')

    # 初始化
    # 320x240 时像素面积约为 640x480 的 1/4, 轮廓面积阈值同步缩小
    res_scale = RESOLUTION[0] * RESOLUTION[1] / (640.0 * 480.0)
    detector = MaterialDetector(config={
        'min_area': max(100, int(800 * res_scale)),
    })
    converter = CoordConverter()

    # YOLO 可选: 1 = yolo 定位 + HSV 精检; 0 = 仅 HSV
    if yolo_enable:
        model = load_yolo_model()
        print('模式: TensorRT，仅最下面物块')
    else:
        model = None
        print('模式: 仅 HSV (YOLO 关闭)')

    # 打开摄像头: 自动检测 (USB优先, 真正读到帧才算成功)
    cap, cam_idx = open_camera(preferred)
    if cap is None:
        found = list_video_indices()
        print('❌ 找不到能出图的摄像头')
        print(f'   已检测到设备节点: /dev/video{found}')
        print('   用法: python material_serial.py [摄像头索引] [串口设备] '
              '[0=仅HSV|1=YOLO+HSV]')
        return
    print(f'✅ 使用摄像头: 索引 {cam_idx}')

    # 设置分辨率
    w, h = set_camera_resolution(cap, *RESOLUTION)

    # 设置 ROI 参数
    ROI_RATIO = 3/5
    roi_height = int(h * ROI_RATIO)

    detector.set_center(w // 2, roi_height // 2)
    print(f'✅ 摄像头: {cam_idx} {w}x{h}')
    print(f'✅ ROI 区域: 上方 {roi_height} 像素 (占 {ROI_RATIO*100:.0f}%)')

    # 串口
    stm32 = STM32Protocol(port=port, baud=115200)
    if stm32.connect():
        print(f'✅ 串口已连接: {port}')
    else:
        print(f'⚠️  串口连接失败: {port} (仅显示, 不发串口)')

    print('\n只对准最下面物块，发送 RawData(0x33), 按 q 退出, 按 s 截图')
    print('-' * 60)

    # 主循环
    frame_count = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            frame_count += 1
            if frame_count < 5:
                print(f"⚠️  读取帧失败 ({frame_count}/5)，重试...")
                continue
            else:
                print('❌ 连续读取失败，退出')
                break
        
        frame_count = 0

        # 应用 ROI - 只取上方 3/5
        roi_frame, roi_offset = apply_roi(frame, ROI_RATIO)
        
        # 在 ROI 区域绘制分割线（用于可视化）
        h_full, w_full = frame.shape[:2]
        roi_height_line = int(h_full * ROI_RATIO)
        cv2.line(frame, (0, roi_height_line), (w_full, roi_height_line), (0, 255, 255), 2)
        cv2.putText(frame, 'ROI (3/5)', (10, roi_height_line - 10), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if model is not None:
            materials = model.detect_all(roi_frame)
            yolo_boxes = [material['box'] for material in materials]
            for material in materials:
                x1, y1, x2, y2 = material['box']
                material['contour'] = np.array([[[x1, y1]], [[x2, y1]],
                                                [[x2, y2]], [[x1, y2]]], dtype=np.int32)
        else:
            materials = detector.detect_all(roi_frame)
            materials = [max(materials, key=lambda m: m['cy'])] if materials else []
            yolo_boxes = []

        # 绘制 YOLO 框 (绿色)
        for (bx1, by1, bx2, by2) in yolo_boxes:
            cv2.rectangle(frame, (int(bx1), int(by1)),
                          (int(bx2), int(by2)), (0, 255, 0), 2)
            cv2.putText(frame, 'circle', (int(bx1), max(0, int(by1) - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # 逐个计算坐标并发串口 (坐标画在画面上, 不打印终端)
        found_mm = []   # [(m, x, y, z), ...]
        for m in materials:
            xyz = (model.box_width_to_mm(m['box'], converter) if model is not None else
                   detector.contour_width_to_mm(m['contour'], converter))
            if xyz is None:
                continue
            x, y, z = xyz
            if stm32.is_connected:
                stm32.rawdata_send(clamp_int16(x), clamp_int16(y),
                                   clamp_int16(z))
            found_mm.append((m, x, y, z))

        # 绘制检测结果到原始帧 (轮廓 + 名称 + 三维坐标)
        for (m, x, y, z) in found_mm:
            try:
                color_name = m.get('color_name', 'white')
                color_rgb = get_color_rgb(color_name)
                contour = m['contour']
                cv2.drawContours(frame, [contour], -1, color_rgb, 2)

                xr, yr, wr, hr = cv2.boundingRect(contour)
                # 名称
                cv2.putText(frame,
                            f'{color_name}({m["color_id"]})',
                            (xr, max(0, yr - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, color_rgb, 1)
                # 三维坐标 (mm)
                cv2.putText(frame,
                            f'({x:5.0f},{y:5.0f},{z:5.0f})mm',
                            (xr, min(h - 4, yr + hr + 14)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            (0, 0, 0), 1)
            except Exception:
                # 如果绘制失败，跳过该物块
                pass

        # 检测数量提示 (画面上)
        cv2.putText(frame, f'found: {len(found_mm)}', (6, h - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)

        # 显示结果
        cv2.imshow('Material Detection - ROI 3/5', frame)

        # 按键
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            path = os.path.join(SCRIPT_DIR,
                                f'snapshot_{time.strftime("%H%M%S")}.png')
            cv2.imwrite(path, frame)
            print(f'\n✅ 截图已保存: {path}')

    # 清理
    cap.release()
    cv2.destroyAllWindows()
    stm32.disconnect()
    print('\n✅ 程序退出')


if __name__ == '__main__':
    main()
