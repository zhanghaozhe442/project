#!/usr/bin/env python3
"""
二维码检测器 - 完整预处理管线
支持移动中扫码，包含透视变换、二值化、闭运算等增强处理

策略: OpenCV快速识别 → 失败则启动完整管线:
  灰度 → 阈值分割 → 闭运算 → 轮廓查找 → 凸包 → 多边形逼近 → 顶点排序 → 透视变换 → zbar解码
"""

import cv2
import numpy as np
import time
from pyzbar import pyzbar
from agv_vision.task_code import parse_task_code


class QRDetector:
    """二维码检测器，支持快速和深度两种模式"""

    def __init__(self, timeout_sec=6.0, min_consecutive=2):
        """
        :param timeout_sec: 扫码超时时间(秒)
        :param min_consecutive: 连续确认次数(防止误读)q
        """
        self.qr_detector = cv2.QRCodeDetector()
        self.timeout_sec = timeout_sec
        self.min_consecutive = min_consecutive

        # 状态
        self._last_data = None
        self._consecutive_count = 0
        self._scan_start_time = None
        self._scanning = False

        # 透视变换目标尺寸
        self._warp_size = 500

    def start_scan(self):
        """开始扫码流程"""
        self._scanning = True
        self._scan_start_time = time.time()
        self._last_data = None
        self._consecutive_count = 0

    def stop_scan(self):
        """停止扫码"""
        self._scanning = False

    @property
    def is_scanning(self):
        return self._scanning

    @property
    def is_timeout(self):
        if not self._scanning or self._scan_start_time is None:
            return False
        return (time.time() - self._scan_start_time) > self.timeout_sec

    def process_frame(self, frame):
        """
        处理一帧图像，尝试识别二维码

        :param frame: BGR图像 (numpy array)
        :return: (success: bool, data: str or None)
        """
        if not self._scanning:
            return False, None

        if self.is_timeout:
            self._scanning = False
            return False, None

        # === 第一级: OpenCV 快速识别 ===
        data, bbox, _ = self.qr_detector.detectAndDecode(frame)
        if data:
            return self._confirm(data), data

        # === 第二级: pyzbar 直接尝试 ===
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        barcodes = pyzbar.decode(gray)
        if barcodes:
            for bc in barcodes:
                decoded = bc.data.decode("utf-8")
                if decoded and len(decoded) >= 3:
                    return self._confirm(decoded), decoded

        # === 第三级: 完整预处理管线 ===
        result = self._advanced_pipeline(gray, frame)
        if result:
            return self._confirm(result), result

        # 未识别到，重置连续计数
        self._last_data = None
        self._consecutive_count = 0
        return False, None

    def _confirm(self, data):
        """
        连续确认机制 - 防止移动中误读
        需要连续N次读到相同内容才算成功
        """
        if data == self._last_data:
            self._consecutive_count += 1
        else:
            self._last_data = data
            self._consecutive_count = 1

        if self._consecutive_count >= self.min_consecutive:
            self._scanning = False
            return True
        return False

    def _advanced_pipeline(self, gray, original_frame):
        """
        完整预处理管线 - 应对模糊、倾斜、光照不均等情况

        流程: 二值化 → 闭运算 → 轮廓查找筛选 → 凸包 → 多边形逼近
              → 顶点排序 → 透视变换 → zbar解码
        """
        h, w = gray.shape

        # 1. 自适应阈值 + 全局阈值结合
        # 全局阈值(低阈值，捕获暗区域)
        _, binary_global = cv2.threshold(gray, 50, 255, cv2.THRESH_BINARY_INV)

        # 自适应阈值(处理光照不均)
        binary_adaptive = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, blockSize=51, C=10
        )

        # 合并两种阈值结果
        binary = cv2.bitwise_or(binary_global, binary_adaptive)

        # 2. 闭运算 - 填充二维码内部间隙
        kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (21, 21))
        closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel_close)

        # 3. 查找轮廓
        contours, hierarchy = cv2.findContours(
            closed, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE
        )
        if not contours:
            return None

        # 按面积降序排列
        min_area = h * w * 0.005  # 最小面积阈值(画面的0.5%)
        sorted_contours = sorted(
            contours, key=cv2.contourArea, reverse=True
        )

        for contour in sorted_contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue

            # 4. 计算凸包
            hull = cv2.convexHull(contour)

            # 5. 多边形逼近
            epsilon = 0.02 * cv2.arcLength(hull, True)
            approx = cv2.approxPolyDP(hull, epsilon, True)

            # 四边形 = 可能是二维码
            if len(approx) != 4:
                continue

            # 6. 顶点排序 (左上→右上→右下→左下)
            vertices = np.array([np.squeeze(p) for p in approx], dtype=np.float32)
            try:
                ordered = self._order_vertices(vertices)
            except Exception:
                continue

            # 7. 透视变换 - 校正为正视图
            margin = 25
            dst_pts = np.float32([
                [margin, margin],
                [self._warp_size - margin, margin],
                [self._warp_size - margin, self._warp_size - margin],
                [margin, self._warp_size - margin]
            ])
            M = cv2.getPerspectiveTransform(ordered, dst_pts)
            warped = cv2.warpPerspective(gray, M, (self._warp_size, self._warp_size))

            # 8. 对校正后的图像再做一次二值化
            _, warped_bin = cv2.threshold(
                warped, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU
            )

            # 9. zbar解码 (尝试原图和二值化图)
            for img_to_decode in [warped, warped_bin]:
                barcodes = pyzbar.decode(img_to_decode)
                if barcodes:
                    for bc in barcodes:
                        decoded = bc.data.decode("utf-8")
                        if decoded and len(decoded) >= 3:
                            return decoded

            # 也尝试用原始 warped 直接 decode
            barcodes = pyzbar.decode(warped)
            if barcodes:
                for bc in barcodes:
                    decoded = bc.data.decode("utf-8")
                    if decoded and len(decoded) >= 3:
                        return decoded

        return None

    @staticmethod
    def _order_vertices(pts):
        """
        将四个顶点排序为: 左上→右上→右下→左下
        基于坐标之和/差的方法
        """
        rect = np.zeros((4, 2), dtype=np.float32)

        # 按 x+y 排序
        s = pts.sum(axis=1)
        rect[0] = pts[np.argmin(s)]  # 左上: x+y 最小
        rect[2] = pts[np.argmax(s)]  # 右下: x+y 最大

        # 按 y-x 排序
        d = np.diff(pts, axis=1).flatten()
        rect[1] = pts[np.argmin(d)]  # 右上: y-x 最小 (即 x大y小)
        rect[3] = pts[np.argmax(d)]  # 左下: y-x 最大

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
