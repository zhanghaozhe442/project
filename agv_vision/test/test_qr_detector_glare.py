import unittest
from unittest.mock import MagicMock

import cv2
import numpy as np

try:
    from agv_vision.qr_detector_wechat import QRDetector
except ImportError:
    from agv_vision.qr_detector import QRDetector


class QRDetectorGlareTests(unittest.TestCase):
    def test_sliding_window_tolerates_intermittent_miss(self):
        det = QRDetector(timeout_sec=6.0, min_consecutive=2, confirm_window=5, enable_hw_antiglare=False)
        det.start_scan()
        det.wechat_detector = MagicMock()
        # 第一帧原图命中，第二帧原图+反光变体均漏检，第三帧原图再次命中
        det.wechat_detector.detectAndDecode.side_effect = [
            (('412+321+214+312',), []),
            ((), []),
            ((), []),
            (('412+321+214+312',), []),
        ]

        frame = np.zeros((120, 120, 3), dtype=np.uint8)

        ok1, d1 = det.process_frame(frame)
        self.assertFalse(ok1)
        self.assertEqual(d1, '412+321+214+312')
        self.assertTrue(det.is_scanning)

        ok2, d2 = det.process_frame(frame)
        self.assertFalse(ok2)
        self.assertIsNone(d2)
        self.assertTrue(det.is_scanning)

        ok3, d3 = det.process_frame(frame)
        self.assertTrue(ok3)
        self.assertEqual(d3, '412+321+214+312')
        self.assertFalse(det.is_scanning)

    def test_sliding_window_expires_old_hit(self):
        det = QRDetector(timeout_sec=6.0, min_consecutive=2, confirm_window=4, enable_hw_antiglare=False)
        det.start_scan()
        self.assertFalse(det._confirm('123+456+789+012'))
        for _ in range(3):
            det._recent_results.append(None)
        # 此时窗口长度为4: [None, None, None, ...]，旧命中已滑出窗口
        self.assertFalse(det._confirm('123+456+789+012'))
        self.assertTrue(det.is_scanning)
        # 窗口内再次命中即可确认
        self.assertTrue(det._confirm('123+456+789+012'))
        self.assertFalse(det.is_scanning)

    def test_illumination_normalize_suppresses_glare_gradient(self):
        # 构造带强烈左亮右暗反光梯度的棋盘格图像
        h, w = 160, 160
        xx = np.linspace(240, 70, w, dtype=np.float32)
        gradient = np.tile(xx, (h, 1))
        pattern = np.ones((h, w), dtype=np.float32)
        pattern[40:120, 40:120] = 0.55
        glare_img = np.clip(gradient * pattern, 0, 255).astype(np.uint8)

        norm = QRDetector._illumination_normalize(glare_img)
        self.assertEqual(norm.shape, glare_img.shape)
        self.assertEqual(norm.dtype, np.uint8)

        # 归一化后，左侧高光背景与右侧暗背景的亮度差应显著缩小
        raw_bg_diff = abs(float(glare_img[10, 10]) - float(glare_img[10, 150]))
        norm_bg_diff = abs(float(norm[10, 10]) - float(norm[10, 150]))
        self.assertLess(norm_bg_diff, raw_bg_diff * 0.25)

        det = QRDetector(enable_hw_antiglare=False)
        variants = det._glare_variants(glare_img)
        self.assertEqual(len(variants), 4)
        for v in variants:
            self.assertEqual(v.shape, glare_img.shape)
            self.assertEqual(v.dtype, np.uint8)

    def test_process_frame_recovers_via_glare_variant(self):
        det = QRDetector(timeout_sec=6.0, min_consecutive=1, confirm_window=3, enable_hw_antiglare=False)
        det.start_scan()
        det.wechat_detector = MagicMock()
        # 原图识别失败，当帧轮询的反光补偿变体（CLAHE）识别成功
        det.wechat_detector.detectAndDecode.side_effect = [
            ((), []),
            (('412+321+214+312',), []),
        ]
        frame = np.full((120, 120, 3), 200, dtype=np.uint8)

        ok, data = det.process_frame(frame)
        self.assertTrue(ok)
        self.assertEqual(data, '412+321+214+312')

    def test_dark_gamma_and_sauvola_recover_washed_out_modules(self):
        # 模拟彩色/偏暖灯光反光：R/G 通道被抬到 230+，B 通道仍保留暗码点对比度
        bgr = np.full((120, 120, 3), 245, dtype=np.uint8)
        # 模拟黑色定位框在高光雾下：B=120, G=215, R=230（普通灰度=202，极易被判白）
        bgr[30:90, 30:90] = (120, 215, 230)
        bgr[42:78, 42:78] = (245, 248, 250)
        bgr[52:68, 52:68] = (115, 210, 228)

        dark_gamma = QRDetector._dark_gamma_gray(bgr)
        # 暗码点经暗通道+Gamma压暗后应显著低于背景
        self.assertLess(int(dark_gamma[34, 34]), 60)
        self.assertGreater(int(dark_gamma[10, 10]), 220)

        sauvola = QRDetector._sauvola_binarize(dark_gamma)
        self.assertEqual(int(sauvola[34, 34]), 0)
        self.assertEqual(int(sauvola[10, 10]), 255)

    def test_anti_blooming_erosion_restores_thinned_finder_bar(self):
        # 模拟反光晕染(Blooming)把 4px 黑条吞噬成 2px 的定位图案
        img = np.full((60, 60), 255, dtype=np.uint8)
        img[20:40, 25:27] = 0  # 被侵蚀到仅剩 2px 宽
        restored = QRDetector._restore_black_modules(img)
        # 3x3 腐蚀后黑条宽度恢复为 4px (24..28)
        black_width = int(np.sum(restored[30, :] == 0))
        self.assertEqual(black_width, 4)

    def test_temporal_min_strips_moving_glare_spot(self):
        det = QRDetector(enable_hw_antiglare=False)
        det.start_scan()
        base = np.full((120, 120), 220, dtype=np.uint8)
        base[40:80, 40:80] = 25  # 黑色码块

        f1 = base.copy()
        cv2.circle(f1, (50, 50), 8, 250, -1)  # 第1帧反光落在(50,50)
        f2 = base.copy()
        cv2.circle(f2, (68, 68), 8, 250, -1)  # 第2帧反光移到(68,68)

        self.assertIsNone(det._update_temporal_min(f1))
        tmin = det._update_temporal_min(f2)
        self.assertIsNotNone(tmin)
        # 两处移动反光斑均被时域最小值完全消除，恢复为黑块灰度 25
        self.assertEqual(int(tmin[50, 50]), 25)
        self.assertEqual(int(tmin[68, 68]), 25)

    def test_white_envelope_recovers_severely_washed_out_finder(self):
        # 模拟局部强反光把定位角黑块抬高到 205（白底 250），普通 Otsu 全图判白(255)
        img = np.full((120, 120), 235, dtype=np.uint8)
        img[20:80, 20:80] = 250
        img[30:70, 30:70] = 205  # 被强反光冲淡到 205 的黑框
        img[38:62, 38:62] = 250
        img[44:56, 44:56] = 205

        env_bin = QRDetector._white_envelope_binarize(img)
        self.assertEqual(int(env_bin[33, 33]), 0)
        self.assertEqual(int(env_bin[50, 50]), 0)
        self.assertEqual(int(env_bin[24, 24]), 255)

    def test_wechat_dnn_fallback_loads_and_detects_qr_roi(self):
        det_net, sr_net = QRDetector._init_wechat_dnn_nets()
        self.assertIsNotNone(det_net)
        self.assertIsNotNone(sr_net)

        det = QRDetector(enable_hw_antiglare=False)
        det.wechat_detector = None
        det.dnn_detect_net, det.dnn_sr_net = det_net, sr_net

        canvas = np.full((320, 420), 230, dtype=np.uint8)
        qr = np.full((150, 150), 245, dtype=np.uint8)
        for ox, oy in ((10, 10), (105, 10), (10, 105)):
            cv2.rectangle(qr, (ox, oy), (ox + 35, oy + 35), 15, -1)
            cv2.rectangle(qr, (ox + 5, oy + 5), (ox + 30, oy + 30), 245, -1)
            cv2.rectangle(qr, (ox + 10, oy + 10), (ox + 25, oy + 25), 15, -1)
        rng = np.random.default_rng(42)
        for r in range(50, 140, 5):
            for c in range(50, 140, 5):
                if rng.random() < 0.5:
                    qr[r:r + 5, c:c + 5] = 15
        canvas[85:235, 135:285] = qr
        rois = det._detect_qr_rois_dnn(canvas)
        self.assertGreaterEqual(len(rois), 1)


if __name__ == '__main__':
    unittest.main()
