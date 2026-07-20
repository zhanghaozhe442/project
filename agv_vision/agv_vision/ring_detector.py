#!/usr/bin/env python3
"""
同心圆环检测器 - 用于AGV精确定位

检测地面上的同心圆环，计算圆心偏移量，供STM32底盘进行微调。
支持: HoughCircles检测 → 同心圆过滤 → 颜色识别 → 稳定性验证
"""

import cv2
import numpy as np
import time
import math


class RingDetector:
    """同心圆环检测器"""

    def __init__(self, config=None):
        """
        :param config: 配置字典，可包含以下键:
            - center_x, center_y: 画面准心坐标
            - min_radius, max_radius: 圆环半径范围(像素)
            - hough_param1, hough_param2: HoughCircles参数
            - min_dist: 圆心最小间距
            - stability_frames: 稳定判定帧数
            - stability_threshold: 稳定判定像素阈值
            - color_detect: 是否启用颜色识别
        """
        cfg = config or {}

        # 画面中心 (准心位置)
        self.center_x = cfg.get('center_x', 320)
        self.center_y = cfg.get('center_y', 240)

        # HoughCircles 参数
        self.min_radius = cfg.get('min_radius', 20)
        self.max_radius = cfg.get('max_radius', 180)
        self.hough_param1 = cfg.get('hough_param1', 100)
        self.hough_param2 = cfg.get('hough_param2', 0.85)
        self.min_dist = cfg.get('min_dist', 30)

        # 稳定性验证
        self.stability_frames = cfg.get('stability_frames', 8)
        self.stability_threshold = cfg.get('stability_threshold', 5.0)

        # 颜色检测
        self.color_detect = cfg.get('color_detect', True)

        # HSV 颜色阈值 (可根据实际环境调整)
        self.hsv_ranges = {
            'red': [
                (np.array([0, 80, 80]), np.array([10, 255, 255])),
                (np.array([156, 80, 80]), np.array([180, 255, 255])),
            ],
            'green': [
                (np.array([35, 50, 50]), np.array([85, 255, 255])),
            ],
            'blue': [
                (np.array([90, 60, 60]), np.array([135, 255, 255])),
            ],
            'yellow': [
                (np.array([15, 80, 80]), np.array([35, 255, 255])),
            ],
            'black': [
                (np.array([0, 0, 0]), np.array([180, 255, 50])),
            ],
        }

        # 形态学核
        self.kernel = np.ones((5, 5), np.uint8)

        # 稳定性跟踪状态
        self._history_x = []
        self._history_y = []
        self._history_r = []
        self._stable = False
        self._locked_center = None
        self._locked_radius = None

        # 蓝色补偿 (经验值，蓝色在HSV空间中检测偏差)
        self.blue_offset_x = -2
        self.blue_offset_y = 2

    def set_center(self, x, y):
        """设置画面准心位置"""
        self.center_x = x
        self.center_y = y

    def reset_stability(self):
        """重置稳定性跟踪"""
        self._history_x.clear()
        self._history_y.clear()
        self._history_r.clear()
        self._stable = False
        self._locked_center = None
        self._locked_radius = None

    def process_frame(self, frame, detect_color=True):
        """
        处理一帧，检测同心圆环

        :param frame: BGR图像
        :param detect_color: 是否检测圆环颜色
        :return: dict 包含检测结果
            {
                'detected': bool,
                'center_x': float,    # 圆心X
                'center_y': float,    # 圆心Y
                'radius': float,      # 最大圆半径
                'offset_x': float,    # 相对准心X偏移
                'offset_y': float,    # 相对准心Y偏移
                'distance': float,    # 偏移距离
                'ring_count': int,    # 同心圆环数量
                'color': str,         # 检测到的颜色
                'stable': bool,       # 是否稳定
                'circles': list,      # 所有检测到的圆 [(x,y,r), ...]
            }
        """
        result = {
            'detected': False,
            'center_x': 0.0,
            'center_y': 0.0,
            'radius': 0.0,
            'offset_x': 0.0,
            'offset_y': 0.0,
            'distance': 0.0,
            'ring_count': 0,
            'color': 'unknown',
            'stable': False,
            'circles': [],
        }

        # 转灰度 + 高斯模糊降噪
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (9, 9), 2)

        # HoughCircles 检测
        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT_ALT,
            dp=1.5,
            minDist=self.min_dist,
            param1=self.hough_param1,
            param2=self.hough_param2,
            minRadius=self.min_radius,
            maxRadius=self.max_radius
        )

        if circles is None:
            self.reset_stability()
            return result

        # 整理圆数据
        raw_circles = [(int(c[0]), int(c[1]), int(c[2])) for c in circles[0]]

        # 过滤同心圆: 按圆心位置聚类，保留最大的圆
        concentric_groups = self._group_concentric(raw_circles)

        if not concentric_groups:
            self.reset_stability()
            return result

        # 选择最佳圆环组 (优先选最大的、最靠近画面中心的)
        best_group = self._select_best_group(concentric_groups, frame.shape)

        if not best_group:
            self.reset_stability()
            return result

        # 取最大圆作为定位基准
        largest_circle = max(best_group, key=lambda c: c[2])
        cx, cy, r = largest_circle
        ring_count = len(best_group)

        # 颜色检测
        color = 'unknown'
        if detect_color and self.color_detect:
            color = self._detect_ring_color(frame, cx, cy, r)

            # 蓝色补偿
            if color == 'blue':
                cx += self.blue_offset_x
                cy += self.blue_offset_y

        # 计算偏移
        offset_x = cx - self.center_x
        offset_y = cy - self.center_y
        distance = math.sqrt(offset_x ** 2 + offset_y ** 2)

        # 更新稳定性跟踪
        self._update_stability(cx, cy, r)

        result.update({
            'detected': True,
            'center_x': float(cx),
            'center_y': float(cy),
            'radius': float(r),
            'offset_x': float(offset_x),
            'offset_y': float(offset_y),
            'distance': float(distance),
            'ring_count': ring_count,
            'color': color,
            'stable': self._stable,
            'circles': best_group,
        })

        return result

    def _group_concentric(self, circles, center_threshold=30):
        """
        将检测到的圆按同心关系分组
        同心圆的圆心应该非常接近
        """
        if not circles:
            return []

        groups = []
        used = [False] * len(circles)

        for i, (x1, y1, r1) in enumerate(circles):
            if used[i]:
                continue
            group = [(x1, y1, r1)]
            used[i] = True

            for j in range(i + 1, len(circles)):
                if used[j]:
                    continue
                x2, y2, r2 = circles[j]
                # 圆心距离小于阈值 → 视为同心
                dist = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
                if dist < center_threshold:
                    group.append((x2, y2, r2))
                    used[j] = True

            groups.append(group)

        return groups

    def _select_best_group(self, groups, frame_shape):
        """
        选择最佳同心圆组:
        优先选择环数多 + 靠近画面中心 + 半径大的组
        """
        h, w = frame_shape[:2]
        frame_center_x, frame_center_y = w / 2, h / 2

        best_score = -1
        best_group = None

        for group in groups:
            if len(group) < 1:
                continue

            # 取最大圆的参数
            largest = max(group, key=lambda c: c[2])
            cx, cy, r = largest

            # 评分: 环数权重高 + 距画面中心近 + 半径大
            dist_to_center = math.sqrt(
                (cx - frame_center_x) ** 2 + (cy - frame_center_y) ** 2
            )
            score = len(group) * 100 + r * 2 - dist_to_center * 0.5

            if score > best_score:
                best_score = score
                best_group = group

        return best_group

    def _detect_ring_color(self, frame, cx, cy, radius):
        """
        在圆环ROI区域内检测主色调
        使用圆环区域(非圆心区域)的颜色来判断
        """
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 创建圆环ROI蒙版 (取圆环边缘区域)
        h, w = frame.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)

        # 外圆
        cv2.circle(mask, (cx, cy), radius, 255, -1)
        # 挖去内圆 (保留圆环带)
        inner_r = max(int(radius * 0.6), 5)
        cv2.circle(mask, (cx, cy), inner_r, 0, -1)

        # 如果有多个同心圆，也检测中间环
        roi_pixels = cv2.bitwise_and(hsv, hsv, mask=mask)
        roi_mask = mask > 0

        if not np.any(roi_mask):
            # 蒙版为空，退化到整个圆区域
            cv2.circle(mask, (cx, cy), radius, 255, -1)
            roi_pixels = cv2.bitwise_and(hsv, hsv, mask=mask)
            roi_mask = mask > 0

        if not np.any(roi_mask):
            return 'unknown'

        # 对每种颜色计算匹配像素数
        color_scores = {}
        for color_name, ranges in self.hsv_ranges.items():
            total_pixels = 0
            for lower, upper in ranges:
                color_mask = cv2.inRange(hsv, lower, upper)
                combined = cv2.bitwise_and(color_mask, mask)
                # 形态学去噪
                combined = cv2.morphologyEx(combined, cv2.MORPH_OPEN, self.kernel)
                total_pixels += cv2.countNonZero(combined)
            color_scores[color_name] = total_pixels

        # 选择像素最多的颜色
        if color_scores:
            best_color = max(color_scores, key=color_scores.get)
            # 最低阈值: 至少要有足够的像素才算有效
            min_pixels = max(30, int(np.sum(roi_mask) * 0.05))
            if color_scores[best_color] >= min_pixels:
                return best_color

        return 'unknown'

    def _update_stability(self, cx, cy, r):
        """更新位置稳定性跟踪"""
        self._history_x.append(cx)
        self._history_y.append(cy)
        self._history_r.append(r)

        # 保持最近N帧
        max_len = self.stability_frames * 2
        if len(self._history_x) > max_len:
            self._history_x = self._history_x[-max_len:]
            self._history_y = self._history_y[-max_len:]
            self._history_r = self._history_r[-max_len:]

        # 判定稳定性: 最近N帧的位置标准差 < 阈值
        if len(self._history_x) >= self.stability_frames:
            recent_x = self._history_x[-self.stability_frames:]
            recent_y = self._history_y[-self.stability_frames:]

            std_x = np.std(recent_x)
            std_y = np.std(recent_y)

            if std_x < self.stability_threshold and std_y < self.stability_threshold:
                self._stable = True
                self._locked_center = (
                    np.mean(recent_x),
                    np.mean(recent_y)
                )
                self._locked_radius = np.mean(
                    self._history_r[-self.stability_frames:]
                )
            else:
                self._stable = False
                self._locked_center = None

    def get_locked_position(self):
        """获取锁定的稳定圆心位置"""
        return self._locked_center, self._locked_radius

    def draw_overlay(self, frame, result):
        """
        在帧上绘制检测结果

        :param frame: 要绘制的图像(会被原地修改)
        :param result: process_frame()返回的结果字典
        """
        # 绘制准心
        cv2.line(frame,
                 (self.center_x - 20, self.center_y),
                 (self.center_x + 20, self.center_y),
                 (0, 255, 0), 1)
        cv2.line(frame,
                 (self.center_x, self.center_y - 20),
                 (self.center_x, self.center_y + 20),
                 (0, 255, 0), 1)

        if not result['detected']:
            cv2.putText(frame, "No ring detected", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            return

        # 绘制所有检测到的同心圆
        colors_draw = {
            'red': (0, 0, 255),
            'green': (0, 255, 0),
            'blue': (255, 0, 0),
            'yellow': (0, 255, 255),
            'black': (50, 50, 50),
            'unknown': (255, 255, 0),
        }
        draw_color = colors_draw.get(result['color'], (255, 255, 0))

        for (x, y, r) in result['circles']:
            cv2.circle(frame, (x, y), r, draw_color, 2)

        # 绘制圆心
        cx, cy = int(result['center_x']), int(result['center_y'])
        cv2.circle(frame, (cx, cy), 3, (0, 255, 255), -1)

        # 绘制偏移线
        cv2.line(frame, (self.center_x, self.center_y), (cx, cy), (0, 255, 255), 2)

        # 文本信息
        info_y = 30
        cv2.putText(frame,
                     f"Ring x{result['ring_count']} {result['color']}",
                     (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, draw_color, 2)
        info_y += 25
        cv2.putText(frame,
                     f"Offset: ({result['offset_x']:.1f}, {result['offset_y']:.1f}) d={result['distance']:.1f}",
                     (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        if result['stable']:
            info_y += 25
            cv2.putText(frame, "LOCKED", (10, info_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
