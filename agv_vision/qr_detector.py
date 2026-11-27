#!/usr/bin/env python3
"""
二维码检测器 - 多层抗反光鲁棒管线

针对局部强反光导致定位角(1:1:3:1:1)破损、光学晕染(Blooming)吞噬黑块、局部阈值漂移及传感器过曝，采用五层协同策略：
1. 硬件层(V4L2)：扫码期间自动关闭背光补偿，并在检测到高光过曝且持续未命中时自动循环低曝光包围(Exposure Bracketing)
2. 定位层(CNN)：优先 WeChatQRCode；无 contrib 时通过内置 cv2.dnn 加载 WeChat SSD 检测网络定位二维码 ROI（缓存复用保高帧率）
3. 图像复原层：暗通道+Gamma压制高光雾、3x3形态学腐蚀修复光学晕染变细的定位黑条、高光掩膜修复(Inpaint)、快速Sauvola局部二值化、多帧时域最小值去移动反光
4. 几何校正层：四边形凸包透视校正 + 抗反光二值化兜底
5. 确认层：滑动窗口多帧确认，兼顾防误读与抗闪烁
"""

from collections import deque
import glob
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

try:
    from pyzbar import pyzbar
    from pyzbar.pyzbar import ZBarSymbol
    _PYZBAR_QR_SYMBOLS = [ZBarSymbol.QRCODE]
except ImportError:  # pragma: no cover - optional in environments without zbar
    pyzbar = None
    _PYZBAR_QR_SYMBOLS = None

from agv_vision.task_code import parse_task_code

_DEFAULT_WECHAT_MODEL_DIR = Path(__file__).resolve().parent / 'models' / 'wechat_qrcode'
_WECHAT_MODEL_FILES = (
    'detect.prototxt',
    'detect.caffemodel',
    'sr.prototxt',
    'sr.caffemodel',
)

# 预计算 Gamma 2.3 查找表（压制未完全死白的高光雾，恢复灰化黑码点对比度，耗时 <0.1ms）
_GAMMA_23_LUT = np.array(
    [np.clip(((i / 255.0) ** 2.3) * 255.0, 0, 255) for i in range(256)],
    dtype=np.uint8,
)
_KERNEL_3X3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
_KERNEL_15X15 = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15))


class _V4L2AntiGlareController:
    """Linux V4L2 扫码相机异步抗反光曝光控制器（仅作用于扫码相机，零阻塞主线程）。"""

    # 曝光包围序列：(模式, exposure_absolute)；包含 auto 保证暗光环境同样可扫
    _BRACKET_STEPS = (
        ('manual', 55),
        ('manual', 28),
        ('manual', 95),
        ('auto', None),
    )

    def __init__(self, camera_device=None, enabled=True):
        self._v4l2_ctl = shutil.which('v4l2-ctl') if (enabled and sys.platform.startswith('linux')) else None
        self.device = self._resolve_device(camera_device) if self._v4l2_ctl else None
        self._step_idx = 0
        self._last_adjust_t = 0.0
        self._backlight_cleared = False
        self._manual_active = False
        self._busy_lock = threading.Lock()

    @staticmethod
    def _resolve_device(camera_device):
        if camera_device:
            p = str(camera_device)
            return p if os.path.exists(p) else None
        env_dev = os.environ.get('AGV_QR_V4L2_DEVICE', '').strip()
        if env_dev and os.path.exists(env_dev):
            return env_dev
        # 默认仅匹配 NX 独立扫码相机 by-id 软链，绝不触碰主相机(BCKJ)
        for pattern in (
            '/dev/v4l/by-id/*USB_2.0_Camera*index0',
            '/dev/v4l/by-id/*QR*index0',
        ):
            matches = sorted(glob.glob(pattern))
            if matches:
                return matches[0]
        return None

    def _apply_async(self, ctrl_expr: str):
        if not self.device or not self._v4l2_ctl:
            return
        if not self._busy_lock.acquire(blocking=False):
            return

        def _worker():
            try:
                subprocess.run(
                    [self._v4l2_ctl, '-d', self.device, f'--set-ctrl={ctrl_expr}'],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=0.35,
                    check=False,
                )
            except Exception:
                pass
            finally:
                self._busy_lock.release()

        threading.Thread(target=_worker, daemon=True).start()

    def on_start_scan(self):
        self._step_idx = 0
        self._last_adjust_t = time.monotonic()
        self._backlight_cleared = False
        self._manual_active = False

    def maybe_adjust(self, gray: np.ndarray, scan_elapsed: float):
        """在真实相机画面存在强反光且持续未扫出时，按 0.45s 周期步进低曝光包围。"""
        if not self.device or gray.shape[0] < 200 or gray.shape[1] < 200:
            return
        now = time.monotonic()
        if not self._backlight_cleared:
            self._backlight_cleared = True
            self._apply_async('backlight_compensation=0')
            self._last_adjust_t = now
            return

        if scan_elapsed < 0.42 or (now - self._last_adjust_t) < 0.45:
            return

        # 采样检测是否存在高光过曝区（降采样统计，耗时 <0.05ms）
        sample = gray[::8, ::8]
        bright_ratio = float(np.mean(sample >= 240))
        if bright_ratio < 0.008 and not self._manual_active:
            return

        mode, exp_val = self._BRACKET_STEPS[self._step_idx % len(self._BRACKET_STEPS)]
        self._step_idx += 1
        self._last_adjust_t = now
        if mode == 'manual':
            self._manual_active = True
            self._apply_async(f'backlight_compensation=0,exposure_auto=1,exposure_absolute={exp_val}')
        else:
            self._manual_active = False
            self._apply_async('backlight_compensation=0,exposure_auto=3')

    def on_stop_scan(self):
        if self._manual_active:
            self._manual_active = False
            self._apply_async('backlight_compensation=0,exposure_auto=3')


class QRDetector:
    """二维码检测器，支持 WeChatQRCode / WeChat-CNN ROI + 多层反光复原 + 硬件低曝光抑制"""

    def __init__(
        self,
        timeout_sec=6.0,
        min_consecutive=2,
        confirm_window=6,
        wechat_model_dir=None,
        camera_device=None,
        enable_hw_antiglare=True,
    ):
        """
        :param timeout_sec: 扫码超时时间(秒)
        :param min_consecutive: 确认所需命中次数(防止误读)
        :param confirm_window: 滑动窗口大小，容忍反光闪烁导致的单帧漏检
        :param wechat_model_dir: WeChatQRCode 模型目录；为 None 时自动查找内置 models/wechat_qrcode
        :param camera_device: 可选 V4L2 设备路径（用于硬件抗反光曝光控制）
        :param enable_hw_antiglare: 是否启用扫码相机 V4L2 自动抗反光曝光抑制
        """
        self.qr_detector = cv2.QRCodeDetector()
        self.wechat_detector = self._init_wechat_detector(wechat_model_dir)
        self.dnn_detect_net, self.dnn_sr_net = (
            (None, None)
            if self.wechat_detector is not None
            else self._init_wechat_dnn_nets(wechat_model_dir)
        )
        self.timeout_sec = timeout_sec
        self.min_consecutive = min_consecutive
        self.confirm_window = max(int(confirm_window), int(min_consecutive))
        self._clahe = cv2.createCLAHE(clipLimit=2.8, tileGridSize=(8, 8))
        self._hw_antiglare = _V4L2AntiGlareController(
            camera_device=camera_device,
            enabled=enable_hw_antiglare,
        )

        # 状态
        self._recent_results = deque(maxlen=self.confirm_window)
        self._temporal_grays = deque(maxlen=3)
        self._cached_rois = []
        self.last_roi = None
        self._scan_start_time = None
        self._scanning = False
        self._frame_idx = 0

        # 透视变换目标尺寸
        self._warp_size = 360

    @staticmethod
    def _init_wechat_detector(model_dir=None):
        """加载 OpenCV WeChatQRCode 检测器；模型缺失或环境不支持时返回 None。"""
        if not hasattr(cv2, 'wechat_qrcode_WeChatQRCode'):
            return None
        base_dir = Path(model_dir) if model_dir is not None else _DEFAULT_WECHAT_MODEL_DIR
        paths = [base_dir / name for name in _WECHAT_MODEL_FILES]
        if not all(p.is_file() for p in paths):
            return None
        try:
            return cv2.wechat_qrcode_WeChatQRCode(*(str(p) for p in paths))
        except Exception:
            return None

    @staticmethod
    def _init_wechat_dnn_nets(model_dir=None):
        """无 opencv-contrib 时，使用标准 cv2.dnn 加载 WeChat SSD 二维码定位与超分网络。"""
        if not hasattr(cv2, 'dnn'):
            return None, None
        base_dir = Path(model_dir) if model_dir is not None else _DEFAULT_WECHAT_MODEL_DIR
        paths = [base_dir / name for name in _WECHAT_MODEL_FILES]
        if not all(p.is_file() for p in paths):
            return None, None
        try:
            det_net = cv2.dnn.readNetFromCaffe(str(paths[0]), str(paths[1]))
            sr_net = cv2.dnn.readNetFromCaffe(str(paths[2]), str(paths[3]))
            return det_net, sr_net
        except Exception:
            return None, None

    @property
    def engine_description(self) -> str:
        hw_tag = ' + V4L2抗过曝' if self._hw_antiglare.device else ''
        if self.wechat_detector is not None:
            return f'WeChatQRCode + 多层抗反光{hw_tag}'
        if self.dnn_detect_net is not None and pyzbar is not None:
            return f'WeChatCNN-ROI + pyzbar 多层抗反光{hw_tag}'
        if pyzbar is not None:
            return f'pyzbar (QRCODE-only + 多层抗反光{hw_tag})'
        return f'OpenCV QRCodeDetector + 抗反光{hw_tag}'

    def start_scan(self):
        """开始扫码流程"""
        self._scanning = True
        self._scan_start_time = time.time()
        self._recent_results.clear()
        self._temporal_grays.clear()
        self._cached_rois = []
        self.last_roi = None
        self._frame_idx = 0
        self._hw_antiglare.on_start_scan()

    def stop_scan(self):
        """停止扫码"""
        self._scanning = False
        self._hw_antiglare.on_stop_scan()

    @property
    def is_scanning(self):
        return self._scanning

    @property
    def is_timeout(self):
        if not self._scanning or self._scan_start_time is None:
            return False
        if self.timeout_sec is None or self.timeout_sec <= 0:
            return False
        return (time.time() - self._scan_start_time) > self.timeout_sec

    def _decode_wechat(self, img):
        """使用 OpenCV WeChatQRCode 解码单张图像，未加载模型时返回 None。"""
        if self.wechat_detector is None:
            return None
        try:
            texts, _ = self.wechat_detector.detectAndDecode(img)
        except Exception:
            return None
        for text in texts or ():
            cleaned = str(text).strip()
            if cleaned:
                return cleaned
        return None

    def _decode_pyzbar(self, img):
        """使用 pyzbar 仅解码 QRCode（关闭一维条码扫描大幅提速），未安装 pyzbar 时返回 None。"""
        if pyzbar is None:
            return None
        barcodes = pyzbar.decode(img, symbols=_PYZBAR_QR_SYMBOLS)
        for bc in barcodes:
            decoded = bc.data.decode('utf-8', errors='ignore').strip()
            if decoded and len(decoded) >= 3:
                return decoded
        return None

    def _decode_image(self, img):
        """解码单张图像：优先 WeChatQRCode，其次 pyzbar，最后降级原生 QRCodeDetector。"""
        if self.wechat_detector is not None:
            decoded = self._decode_wechat(img)
            if decoded:
                return decoded
            return self._decode_pyzbar(img)
        if pyzbar is not None:
            return self._decode_pyzbar(img)
        data, _, _ = self.qr_detector.detectAndDecode(img)
        return data or None

    # ==================== 核心抗反光算子 ====================

    @staticmethod
    def _dark_gamma_gray(frame_or_gray: np.ndarray) -> np.ndarray:
        """
        暗通道 + Gamma 2.3 压缩（OpenCV SIMD 加速）：
        局部反光往往在 RGB 三通道不均匀饱和，取逐像素最小通道 min(B,G,R) 并做非线性压暗，
        能显著拉回被高光雾抬亮的黑色码点与定位框。
        """
        if frame_or_gray.ndim == 3:
            b, g, r = cv2.split(frame_or_gray)
            dark = cv2.min(cv2.min(b, g), r)
        else:
            dark = frame_or_gray
        return cv2.LUT(dark, _GAMMA_23_LUT)

    @staticmethod
    def _restore_black_modules(gray_or_bin: np.ndarray) -> np.ndarray:
        """
        反光学晕染(Anti-Blooming)形态学黑块复原：
        强反光会向四周渗光 1~2px，导致二维码 1:1:3:1:1 定位框黑条变细、白条变宽而无法定位。
        3x3 灰度/二值腐蚀可将黑条向外加粗 1px，恢复标准宽度比例。
        """
        return cv2.erode(gray_or_bin, _KERNEL_3X3, iterations=1)

    @staticmethod
    def _illumination_normalize(gray: np.ndarray) -> np.ndarray:
        """低分辨率背景估计 + 除法归一化，压制镜面高光并拉平光照梯度（适配嵌入式高帧率）。"""
        h, w = gray.shape[:2]
        small_w, small_h = max(32, w // 4), max(32, h // 4)
        # 估计背景前先限制极端死白峰值，避免局部反光把邻近背景均值抬得过高
        clamped = cv2.min(gray, 235)
        small = cv2.resize(clamped, (small_w, small_h), interpolation=cv2.INTER_AREA)
        sigma = max(4.0, min(small_h, small_w) / 16.0)
        bg_small = cv2.GaussianBlur(small, (0, 0), sigmaX=sigma)
        bg = cv2.resize(bg_small, (w, h), interpolation=cv2.INTER_LINEAR)
        return cv2.divide(gray, cv2.max(bg, 1), scale=200)

    @staticmethod
    def _white_envelope_binarize(gray: np.ndarray) -> np.ndarray:
        """
        局部白底包络差分二值化（OpenCV SIMD 加速，专克局部强反光遮盖定位角）：
        即使强反光把黑色码点从 20 抬高到 210（普通阈值/Otsu 全部误判为全白 255），
        只要未 100% 死白饱和（局部白纸包络 250 - 码点 210 = 40 >= 动态门限），即可精准还原黑块与定位框。
        """
        blurred = cv2.GaussianBlur(gray, (3, 3), 0)
        white_env = cv2.dilate(blurred, _KERNEL_15X15)
        deficit = cv2.subtract(white_env, blurred)
        # 动态门限：max(18, 0.12 * white_env)，直接用 cv2.compare 输出 uint8 二值图避免 int64 分配
        min_drop = cv2.max(cv2.convertScaleAbs(white_env, alpha=0.12, beta=0), 18)
        return cv2.compare(deficit, min_drop, cv2.CMP_LT)

    @staticmethod
    def _sauvola_binarize(gray: np.ndarray, window: int = 25, k: float = 0.22) -> np.ndarray:
        """
        快速盒滤波 Sauvola 局部自适应二值化（ROI 上耗时 <1ms）：
        相比高斯均值自适应阈值，Sauvola 引入局部标准差自适应调节阈值，
        能有效防止局部 255 强反光斑将邻近泛灰的黑色码点误判为白色。
        """
        h, w = gray.shape[:2]
        win = min(window, max(7, (min(h, w) // 3) | 1))
        if win % 2 == 0:
            win += 1
        gf = gray.astype(np.float32)
        mean = cv2.boxFilter(gf, cv2.CV_32F, (win, win), borderType=cv2.BORDER_REPLICATE)
        sq_mean = cv2.boxFilter(gf * gf, cv2.CV_32F, (win, win), borderType=cv2.BORDER_REPLICATE)
        var = np.maximum(sq_mean - mean * mean, 0.0)
        std = np.sqrt(var)
        thresh = mean * (1.0 + k * (std / 128.0 - 1.0))
        return np.where(gf > thresh, 255, 0).astype(np.uint8)

    @staticmethod
    def _inpaint_specular_roi(roi_bgr_or_gray: np.ndarray, roi_gray: np.ndarray):
        """对小范围死白镜面高光斑执行掩膜内插修复(Inpaint)，消除高光硬边缘伪影。"""
        if roi_bgr_or_gray.ndim == 3:
            b, g, r = cv2.split(roi_bgr_or_gray)
            max_c = np.maximum(np.maximum(b, g), r)
            min_c = np.minimum(np.minimum(b, g), r)
            mask = ((roi_gray >= 242) & ((max_c - min_c) <= 32)).astype(np.uint8) * 255
        else:
            mask = (roi_gray >= 245).astype(np.uint8) * 255

        ratio = float(np.count_nonzero(mask)) / float(mask.size)
        if ratio < 0.002 or ratio > 0.30:
            return None
        mask = cv2.dilate(mask, _KERNEL_3X3, iterations=1)
        return cv2.inpaint(roi_gray, mask, 3, cv2.INPAINT_TELEA)

    def _update_temporal_min(self, gray: np.ndarray):
        """维护最近 3 帧灰度缓存；当画面基本静止或微动时，逐像素取最小值可擦除移动反光斑。"""
        if self._temporal_grays and self._temporal_grays[-1].shape != gray.shape:
            self._temporal_grays.clear()
        self._temporal_grays.append(gray)
        if len(self._temporal_grays) < 2:
            return None
        g_prev = self._temporal_grays[-2]
        # 降采样计算帧间平均灰度差，运动过大时不合成以防重影模糊
        diff = float(np.mean(cv2.absdiff(gray[::8, ::8], g_prev[::8, ::8])))
        if diff > 24.0:
            return None
        if len(self._temporal_grays) == 3:
            return cv2.min(cv2.min(self._temporal_grays[0], self._temporal_grays[1]), gray)
        return cv2.min(g_prev, gray)

    def _detect_qr_rois_dnn(self, gray: np.ndarray):
        """使用 WeChat SSD Caffe 网络检测二维码候选框，支持局部反光遮挡下的稳健定位。"""
        if self.dnn_detect_net is None:
            return []
        h, w = gray.shape[:2]
        if h < 48 or w < 48:
            return []
        try:
            blob = cv2.dnn.blobFromImage(gray, 1.0 / 255.0, (224, 224))
            self.dnn_detect_net.setInput(blob)
            out = self.dnn_detect_net.forward()
        except Exception:
            return []

        dets = out[0, 0]
        rois = []
        for row in dets:
            conf = float(row[2])
            if conf < 0.20:
                continue
            bw = float(row[5] - row[3]) * w
            bh = float(row[6] - row[4]) * h
            if bw < 24 or bh < 24:
                continue
            # 外扩 22% 留足二维码静区(Quiet Zone)与边缘定位框
            pad_x = max(10, int(bw * 0.22))
            pad_y = max(10, int(bh * 0.22))
            x1 = max(0, int(row[3] * w) - pad_x)
            y1 = max(0, int(row[4] * h) - pad_y)
            x2 = min(w, int(row[5] * w) + pad_x)
            y2 = min(h, int(row[6] * h) + pad_y)
            if (x2 - x1) >= 28 and (y2 - y1) >= 28:
                rois.append((conf, x1, y1, x2, y2))
        rois.sort(key=lambda item: item[0], reverse=True)
        return [(x1, y1, x2, y2) for _, x1, y1, x2, y2 in rois[:2]]

    def _super_resolve_roi(self, roi_gray: np.ndarray):
        """对远距离小尺寸二维码 ROI 运行 WeChat 2x 超分网络。"""
        if self.dnn_sr_net is None:
            return None
        rh, rw = roi_gray.shape[:2]
        if max(rh, rw) > 115 or min(rh, rw) < 24:
            return None
        try:
            blob = cv2.dnn.blobFromImage(roi_gray, 1.0 / 255.0, (rw, rh))
            self.dnn_sr_net.setInput(blob)
            sr = self.dnn_sr_net.forward()[0, 0]
            return np.clip(sr * 255.0, 0, 255).astype(np.uint8)
        except Exception:
            return None

    def _decode_antiglare_roi(self, frame: np.ndarray, gray: np.ndarray, roi, temporal_min, frame_idx: int):
        """
        对裁剪出的小尺寸二维码 ROI 依次执行多路抗反光复原并解码：
        在 ~160x160 ROI 上单次 pyzbar 仅需 ~2ms，因此可在单帧内串联多路互补算子而保持高帧率。
        """
        x1, y1, x2, y2 = roi
        roi_gray = gray[y1:y2, x1:x2]
        if roi_gray.size == 0:
            return None
        roi_bgr = frame[y1:y2, x1:x2] if frame.ndim == 3 else roi_gray

        # 1. 原灰度裁剪（去除暗背景干扰）
        decoded = self._decode_pyzbar(roi_gray)
        if decoded:
            return decoded

        # 2. 局部白底包络差分二值化（王牌抗反光：即使黑码点被反光抬高至 210 仍能精准还原定位框）
        env_bin = self._white_envelope_binarize(roi_gray)
        for cand in (env_bin, self._restore_black_modules(env_bin)):
            decoded = self._decode_pyzbar(cand)
            if decoded:
                return decoded

        # 3. 暗通道 + Gamma 压暗 + 白底包络（专克彩色/偏暖灯光镜面反光）
        dark_gamma = self._dark_gamma_gray(roi_bgr)
        decoded = self._decode_pyzbar(dark_gamma) or self._decode_pyzbar(self._white_envelope_binarize(dark_gamma))
        if decoded:
            return decoded

        # 4. 光照除法归一化 + 3x3 腐蚀黑块加粗（专克反光晕染导致的 1:1:3:1:1 定位框黑条变细）
        norm = self._illumination_normalize(roi_gray)
        norm_eroded = self._restore_black_modules(norm)
        decoded = self._decode_pyzbar(norm_eroded)
        if decoded:
            return decoded

        # 5. Sauvola 局部标准差自适应二值化
        sauvola = self._sauvola_binarize(dark_gamma)
        decoded = self._decode_pyzbar(sauvola)
        if decoded:
            return decoded

        # 6. 时域多帧最小值去移动闪光
        if temporal_min is not None:
            t_roi = temporal_min[y1:y2, x1:x2]
            decoded = self._decode_pyzbar(self._white_envelope_binarize(t_roi))
            if decoded:
                return decoded

        # 7. 远距离小尺寸二维码超分兜底
        if frame_idx % 2 == 1:
            sr_roi = self._super_resolve_roi(dark_gamma)
            if sr_roi is not None:
                decoded = self._decode_pyzbar(sr_roi) or self._decode_pyzbar(self._white_envelope_binarize(sr_roi))
                if decoded:
                    return decoded

        return None

    def _glare_variants(self, gray):
        """生成针对反光与光照不均的 4 路增强图像变体。"""
        clahe = self._clahe.apply(gray)
        norm = self._illumination_normalize(gray)
        norm_eroded = self._restore_black_modules(norm)
        sauvola = self._sauvola_binarize(clahe)
        return (clahe, norm, norm_eroded, sauvola)

    def _glare_variant_for_frame(self, gray, frame_idx, frame=None, temporal_min=None):
        """按帧轮询生成单张反光补偿图，兼顾高帧率与多策略覆盖。"""
        if self.wechat_detector is not None:
            # WeChatQRCode 输入连续灰度图或白底包络二值图
            mode = frame_idx % 4
            if mode == 0:
                return self._clahe.apply(gray)
            if mode == 1:
                return self._white_envelope_binarize(gray)
            if mode == 2:
                dark = self._dark_gamma_gray(frame if frame is not None else gray)
                return self._restore_black_modules(dark)
            if temporal_min is not None:
                return self._white_envelope_binarize(temporal_min)
            return self._restore_black_modules(self._illumination_normalize(gray))

        # pyzbar / 降级路径
        mode = frame_idx % 4
        if mode == 0:
            dark = self._dark_gamma_gray(frame if frame is not None else gray)
            return self._restore_black_modules(dark)
        norm = self._illumination_normalize(gray)
        if mode == 1:
            return self._restore_black_modules(norm)
        if mode == 2:
            return self._sauvola_binarize(norm)
        _, norm_bin = cv2.threshold(norm, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        return self._restore_black_modules(norm_bin)

    def process_frame(self, frame):
        """
        处理一帧图像，尝试识别二维码

        :param frame: BGR图像 (numpy array)
        :return: (success: bool, data: str or None)
        """
        if not self._scanning:
            return False, None

        if self.is_timeout:
            self.stop_scan()
            return False, None

        frame_idx = self._frame_idx
        self._frame_idx += 1
        scan_elapsed = (time.time() - self._scan_start_time) if self._scan_start_time else 0.0

        # === 主路径 1: 已加载原生 WeChatQRCode ===
        if self.wechat_detector is not None:
            decoded = self._decode_wechat(frame)
            if decoded:
                return self._confirm(decoded), decoded

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
            temporal_min = self._update_temporal_min(gray)
            decoded = self._decode_pyzbar(gray)
            if decoded:
                return self._confirm(decoded), decoded

            variant = self._glare_variant_for_frame(gray, frame_idx, frame=frame, temporal_min=temporal_min)
            decoded = self._decode_image(variant)
            if decoded:
                return self._confirm(decoded), decoded

            self._hw_antiglare.maybe_adjust(gray, scan_elapsed)
            self._recent_results.append(None)
            return False, None

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        temporal_min = self._update_temporal_min(gray)

        # === 主路径 2: Jetson NX 高鲁棒路径 (WeChat SSD CNN ROI 定位 + 多路反光复原 + pyzbar) ===
        if pyzbar is not None:
            if self.dnn_detect_net is not None:
                # 严格每 5 帧运行一次轻量 SSD ROI 检测（均摊耗时仅 ~2.4ms/帧，空帧保持 >25 FPS）
                if frame_idx % 5 == 0:
                    det_src = gray if (frame_idx % 10 == 0) else self._dark_gamma_gray(frame)
                    self._cached_rois = self._detect_qr_rois_dnn(det_src)
                    self.last_roi = self._cached_rois[0] if self._cached_rois else None

                for roi in self._cached_rois:
                    decoded = self._decode_antiglare_roi(frame, gray, roi, temporal_min, frame_idx)
                    if decoded:
                        return self._confirm(decoded), decoded

                # 若当前已锁定二维码 ROI，仅每 4 帧额外跑一次全图透视兜底，其余帧省去全图扫描保高帧率
                if self._cached_rois and (frame_idx % 4 != 3):
                    self._hw_antiglare.maybe_adjust(gray, scan_elapsed)
                    self._recent_results.append(None)
                    return False, None

            # 全图快速轮询兜底（仅传连续灰度图，避免全图二值噪点导致 pyzbar 线扫耗时激增）
            mode = frame_idx % 5
            if mode == 4:
                decoded = self._advanced_pipeline(gray, frame)
            else:
                if mode == 0:
                    target = gray
                elif mode == 1:
                    target = self._clahe.apply(gray)
                elif mode == 2:
                    target = self._dark_gamma_gray(frame)
                else:
                    src_gray = temporal_min if temporal_min is not None else gray
                    target = self._illumination_normalize(src_gray)
                # 当 DNN 已启用且未检出小目标时，全图兜底仅需 0.75x 分辨率即可覆盖近距大码，耗时减半保 >25 FPS
                if self.dnn_detect_net is not None and target.shape[1] > 480:
                    nh = int(target.shape[0] * 0.75)
                    nw = int(target.shape[1] * 0.75)
                    target = cv2.resize(target, (nw, nh), interpolation=cv2.INTER_AREA)
                decoded = self._decode_pyzbar(target)

            if decoded:
                return self._confirm(decoded), decoded

            self._hw_antiglare.maybe_adjust(gray, scan_elapsed)
            self._recent_results.append(None)
            return False, None

        # === 兜底路径: 仅原生 OpenCV QRCodeDetector ===
        data, _, _ = self.qr_detector.detectAndDecode(frame)
        if data:
            return self._confirm(data), data

        variant = self._glare_variant_for_frame(gray, frame_idx, frame=frame, temporal_min=temporal_min)
        decoded = self._decode_image(variant)
        if decoded:
            return self._confirm(decoded), decoded

        if frame_idx % 3 == 2:
            result = self._advanced_pipeline(gray, frame)
            if result:
                return self._confirm(result), result

        self._hw_antiglare.maybe_adjust(gray, scan_elapsed)
        self._recent_results.append(None)
        return False, None

    def _confirm(self, data):
        """
        滑动窗口确认机制 - 防止移动中误读，同时容忍反光闪烁导致的偶发漏检
        在最近 confirm_window 帧内命中 min_consecutive 次相同内容即确认成功
        """
        self._recent_results.append(data)
        if self._recent_results.count(data) >= self.min_consecutive:
            self.stop_scan()
            return True
        return False

    def _advanced_pipeline(self, gray, original_frame):
        """
        完整几何透视预处理管线 - 应对大角度倾斜、模糊与局部反光

        流程: 光照归一化 → 自适应二值化 → 闭运算 → 轮廓凸包筛选 → 四边形透视变换 → 抗反光复原解码
        """
        h, w = gray.shape
        norm_gray = self._illumination_normalize(gray)

        # 1. 自适应阈值 + 全局阈值结合 (同时参考光照归一化图)
        _, binary_global = cv2.threshold(gray, 50, 255, cv2.THRESH_BINARY_INV)
        binary_adaptive = cv2.adaptiveThreshold(
            norm_gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, blockSize=51, C=10
        )
        binary = cv2.bitwise_or(binary_global, binary_adaptive)

        # 2. 闭运算 - 填充二维码内部间隙
        kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (21, 21))
        closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel_close)

        # 3. 查找轮廓
        contours, _ = cv2.findContours(
            closed, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE
        )
        if not contours:
            return None

        min_area = h * w * 0.005
        sorted_contours = sorted(contours, key=cv2.contourArea, reverse=True)

        checked_quads = 0
        for contour in sorted_contours:
            if checked_quads >= 2:
                break
            area = cv2.contourArea(contour)
            if area < min_area:
                continue

            hull = cv2.convexHull(contour)
            epsilon = 0.02 * cv2.arcLength(hull, True)
            approx = cv2.approxPolyDP(hull, epsilon, True)

            if len(approx) != 4:
                continue
            checked_quads += 1

            vertices = np.array([np.squeeze(p) for p in approx], dtype=np.float32)
            try:
                ordered = self._order_vertices(vertices)
            except Exception:
                continue

            margin = 25
            dst_pts = np.float32([
                [margin, margin],
                [self._warp_size - margin, margin],
                [self._warp_size - margin, self._warp_size - margin],
                [margin, self._warp_size - margin],
            ])
            M = cv2.getPerspectiveTransform(ordered, dst_pts)
            warped = cv2.warpPerspective(gray, M, (self._warp_size, self._warp_size))

            warped_env = self._white_envelope_binarize(warped)
            warped_norm_eroded = self._restore_black_modules(self._illumination_normalize(warped))
            for img_to_decode in (warped, warped_env, warped_norm_eroded):
                decoded = self._decode_image(img_to_decode)
                if decoded:
                    return decoded

        return None

    @staticmethod
    def _order_vertices(pts):
        """将四个顶点排序为: 左上→右上→右下→左下"""
        rect = np.zeros((4, 2), dtype=np.float32)
        s = pts.sum(axis=1)
        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        d = np.diff(pts, axis=1).flatten()
        rect[1] = pts[np.argmin(d)]
        rect[3] = pts[np.argmax(d)]
        return rect

    @staticmethod
    def parse_qr_data(raw_data):
        """解析四组任务码；位置组逐项对应颜色，第二批暂存沿用第一批位置。"""
        return parse_task_code(raw_data)


# === 颜色编号映射 ===
COLOR_MAP = {
    1: 'red',
    2: 'yellow',
    3: 'blue',
    4: 'green',
    5: 'black',
    6: 'lightblue'
}
