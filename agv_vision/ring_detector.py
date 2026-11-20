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
import warnings


class RingDetector:
    """同心圆环检测器"""

    def __init__(self, config=None):
        """
        :param config: 配置字典，可包含以下键:
            - center_x, center_y: 画面准心坐标
            - min_radius, max_radius: 圆环半径范围(像素)
            - hough_param1, hough_param2: HoughCircles参数
            - hough_method: auto (默认), alt 或 gradient
            - hough_gradient_param2: 旧版圆心累加器阈值 (默认30)
            - hough_gradient_support: 旧版圆周边缘覆盖率 (默认0.65)
            - min_dist: 圆心最小间距
            - stability_frames: 稳定判定帧数
            - stability_threshold: 稳定判定像素阈值
            - color_detect: 是否启用颜色识别
        """
        cfg = config or {}

        # 画面中心 (准心位置)
        #  根据实际情况改
        self.center_x = cfg.get('center_x', 320)
        self.center_y = cfg.get('center_y', 240)

        # HoughCircles 参数
        self.min_radius = cfg.get('min_radius', 20)
        self.max_radius = cfg.get('max_radius', 180)
        self.hough_param1 = cfg.get('hough_param1', 100)
        self.hough_param2 = cfg.get('hough_param2', 0.85)
        self.min_dist = cfg.get('min_dist', 30)
        self.hough_scale = float(cfg.get('hough_scale', 1.0))
        if not (0.25 <= self.hough_scale <= 1.0):
            raise ValueError('hough_scale must be between 0.25 and 1.0')

        # ALT 的 param2 是 0~1 的圆度；经典算法的 param2 是累加器票数。
        # 分开配置，不能把原来的 0.85 直接传给 HOUGH_GRADIENT。
        self.hough_gradient_param2 = cfg.get('hough_gradient_param2', 30.0)
        self.hough_gradient_support = cfg.get('hough_gradient_support', 0.65)
        requested_method = cfg.get('hough_method', 'auto').lower()
        if requested_method not in ('auto', 'alt', 'gradient'):
            raise ValueError('hough_method must be auto, alt or gradient')
        has_alt = hasattr(cv2, 'HOUGH_GRADIENT_ALT')
        if requested_method == 'alt' and not has_alt:
            raise ValueError('This OpenCV has no HOUGH_GRADIENT_ALT; use auto or gradient')
        self.hough_method = (
            'alt' if requested_method != 'gradient' and has_alt else 'gradient'
        )
        if requested_method == 'auto' and not has_alt:
            warnings.warn(
                'OpenCV %s: HOUGH_GRADIENT_ALT unavailable; using '
                'HOUGH_GRADIENT with concentric-edge verification (param2=%s)'
                % (cv2.__version__, self.hough_gradient_param2),
                RuntimeWarning, stacklevel=2,
            )

        # 稳定性验证
        self.stability_frames = cfg.get('stability_frames', 8)
        self.stability_threshold = cfg.get('stability_threshold', 5.0)

        # 颜色检测 (圆环为黑色, 仅做黑色标注用于可视化/状态)
        self.color_detect = cfg.get('color_detect', True)

        # 黑环判定阈值: 灰度值低于此值视为黑色像素 (可按光照环境调整)
        self.black_thresh = cfg.get('black_thresh', 60)
        # 环带ROI内黑色像素占比超过此值才标注为 'black'
        self.black_ratio = cfg.get('black_ratio', 0.3)

        # 噪声过滤: 一组同心圆少于该圈数视为噪声(孤立误检圆)丢弃
        # 真实环靶标应检出多圈同心圆; 若真环常只检出2圈可调到2
        self.min_group_circles = cfg.get('min_group_circles', 3)

        # 稳定性跟踪状态
        self._history_x = []
        self._history_y = []
        self._history_r = []
        self._history_angle = []
        self._stable = False
        self._locked_center = None
        self._locked_radius = None
        self._locked_angle = None

    def set_center(self, x, y):
        """设置画面准心位置"""
        self.center_x = x
        self.center_y = y

    def reset_stability(self):
        """重置稳定性跟踪"""
        self._history_x.clear()
        self._history_y.clear()
        self._history_r.clear()
        self._history_angle.clear()
        self._stable = False
        self._locked_center = None
        self._locked_radius = None
        self._locked_angle = None

    def process_frame(self, frame, detect_color=True):
        """
        处理一帧，检测同心圆环

        优先尝试检测3个圆环目标并计算偏航角;
        若检测到的环不足3个，退化为单环模式(仅偏移，无角度)。

        :param frame: BGR图像
        :param detect_color: 是否检测圆环颜色
        :return: dict 包含检测结果
            {
                'detected': bool,
                'center_x': float,    # 质心X (3环质心 或 单环圆心)
                'center_y': float,    # 质心Y
                'radius': float,      # 最大圆半径
                'min_radius': float,  # 最内圈半径 (深度估算用, 内圈最稳定)
                'offset_x': float,    # 相对准心X偏移
                'offset_y': float,    # 相对准心Y偏移
                'distance': float,    # 偏移距离
                'ring_count': int,    # 检测到的环目标数量
                'color': str,         # 检测到的颜色
                'stable': bool,       # 是否稳定
                'circles': list,      # 所有检测到的圆 [(x,y,r), ...]
                'yaw_angle': float,   # 偏航角(度), 正=右偏
                'centers_3': list,    # 三个环的圆心 [(x,y), ...] 按x排序
                'centers_2': list,    # 两个环的圆心 [(x,y), ...] 按x排序(两环模式)
                'colors_2': list,     # 两个环的颜色(两环模式)
            }
        """
        result = {
            'detected': False,
            'center_x': 0.0,
            'center_y': 0.0,
            'radius': 0.0,
            'min_radius': 0.0,
            'offset_x': 0.0,
            'offset_y': 0.0,
            'distance': 0.0,
            'ring_count': 0,
            'color': 'unknown',
            'stable': False,
            'circles': [],
            'yaw_angle': 0.0,
            'centers_3': [],
        }

        # 转灰度 + 高斯模糊降噪（支持降采样加速 Hough 圆检测）
        need_color = bool(detect_color and self.color_detect)
        if self.hough_scale < 1.0:
            s = self.hough_scale
            sw = max(16, int(round(frame.shape[1] * s)))
            sh = max(16, int(round(frame.shape[0] * s)))
            if need_color:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                small = cv2.resize(gray, (sw, sh), interpolation=cv2.INTER_AREA)
            else:
                gray = None
                small_bgr = cv2.resize(frame, (sw, sh), interpolation=cv2.INTER_AREA)
                small = cv2.cvtColor(small_bgr, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(small, (5, 5), 1.5)
            raw_circles = self._detect_circles(blurred, scale=s)
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (9, 9), 2)
            raw_circles = self._detect_circles(blurred, scale=1.0)
        if not raw_circles:
            self.reset_stability()
            return result

        # 按圆心位置聚类分组
        concentric_groups = self._group_concentric(raw_circles)

        if not concentric_groups:
            self.reset_stability()
            return result

        # 选择最佳 N 个环目标 (按评分排序)
        ring_groups = self._select_ring_groups(
            concentric_groups, frame.shape, max_groups=3
        )

        if not ring_groups:
            self.reset_stability()
            return result

        # --- 三环模式 ---
        if len(ring_groups) >= 3:
            return self._process_three_rings(
                gray, ring_groups[:3], detect_color, result
            )

        # --- 两环模式 ---
        if len(ring_groups) == 2:
            return self._process_two_rings(
                gray, ring_groups[:2], detect_color, result
            )

        # --- 单环退化模式 ---
        best_group = ring_groups[0]
        largest_circle = max(best_group, key=lambda c: c[2])
        smallest_circle = min(best_group, key=lambda c: c[2])
        cx, cy, r = largest_circle
        min_r = smallest_circle[2]
        ring_count = len(best_group)

        color = 'unknown'
        if detect_color and self.color_detect:
            color = self._detect_ring_color(gray, cx, cy, r)

        offset_x = cx - self.center_x
        offset_y = cy - self.center_y
        distance = math.sqrt(offset_x ** 2 + offset_y ** 2)

        self._update_stability(cx, cy, r)

        result.update({
            'detected': True,
            'center_x': float(cx),
            'center_y': float(cy),
            'radius': float(r),
            'min_radius': float(min_r),
            'offset_x': float(offset_x),
            'offset_y': float(offset_y),
            'distance': float(distance),
            'ring_count': ring_count,
            'color': color,
            'stable': self._stable,
            'circles': best_group,
        })

        return result

    def _process_three_rings(self, gray, ring_groups, detect_color, result):
        """
        三环模式: 取3个环目标的圆心，计算质心偏移和偏航角。

        圆心按 x 坐标排序: left, center, right。
        偏航角 = atan2(right.y - left.y, right.x - left.x)，
        水平时 angle=0，正值表示车体右偏(顺时针)。

        :param gray: 灰度图 (复用process_frame已计算的灰度, 供黑环标注)
        """
        # 每个 group 取最大圆的圆心
        centers = []
        all_circles = []
        colors_3 = []

        for group in ring_groups:
            largest = max(group, key=lambda c: c[2])
            cx, cy, r = largest
            all_circles.extend(group)

            if detect_color and self.color_detect:
                color = self._detect_ring_color(gray, cx, cy, r)
                colors_3.append(color)
            else:
                colors_3.append('unknown')

            centers.append((float(cx), float(cy)))

        # 按 x 坐标排序: left, center, right
        indexed = sorted(enumerate(centers), key=lambda p: p[1][0])
        sorted_centers = [p[1] for p in indexed]
        sorted_colors = [colors_3[p[0]] for p in indexed]

        left, mid, right = sorted_centers

        # 质心 (作为位置偏移基准)
        centroid_x = (left[0] + mid[0] + right[0]) / 3.0
        centroid_y = (left[1] + mid[1] + right[1]) / 3.0

        offset_x = centroid_x - self.center_x
        offset_y = centroid_y - self.center_y
        distance = math.sqrt(offset_x ** 2 + offset_y ** 2)

        # 偏航角: 左→右 连线与水平线的夹角
        angle = self._compute_angle(left, right)

        # 取最大半径作为参考 (可视化)
        max_r = max(c[2] for group in ring_groups for c in group)
        # 取最小半径 (最内圈, 用于深度估算, 内圈识别最稳定)
        min_r = min(c[2] for group in ring_groups for c in group)

        # 更新稳定性 (含角度)
        self._update_stability(centroid_x, centroid_y, max_r, angle)

        result.update({
            'detected': True,
            'center_x': centroid_x,
            'center_y': centroid_y,
            'radius': float(max_r),
            'min_radius': float(min_r),
            'offset_x': float(offset_x),
            'offset_y': float(offset_y),
            'distance': float(distance),
            'ring_count': 3,
            'color': sorted_colors[1],  # 中间环的颜色
            'stable': self._stable,
            'circles': all_circles,
            'yaw_angle': float(angle),
            'centers_3': sorted_centers,
            'colors_3': sorted_colors,
        })

        return result

    def _process_two_rings(self, gray, ring_groups, detect_color, result):
        """
        两环模式: 取2个环目标的圆心，以两环圆心中点作为位置基准，
        并用两环连线计算偏航角。

        圆心按 x 坐标排序: left, right。
        偏航角 = atan2(right.y - left.y, right.x - left.x)，
        水平时 angle=0，正值表示车体右偏(顺时针)。

        :param gray: 灰度图 (复用process_frame已计算的灰度, 供黑环标注)
        """
        centers = []
        all_circles = []
        colors_2 = []

        for group in ring_groups:
            largest = max(group, key=lambda c: c[2])
            cx, cy, r = largest
            all_circles.extend(group)

            if detect_color and self.color_detect:
                color = self._detect_ring_color(gray, cx, cy, r)
                colors_2.append(color)
            else:
                colors_2.append('unknown')

            centers.append((float(cx), float(cy)))

        # 按 x 坐标排序: left, right
        indexed = sorted(enumerate(centers), key=lambda p: p[1][0])
        sorted_centers = [p[1] for p in indexed]
        sorted_colors = [colors_2[p[0]] for p in indexed]

        left, right = sorted_centers

        # 两环圆心中点 (作为位置偏移基准)
        mid_x = (left[0] + right[0]) / 2.0
        mid_y = (left[1] + right[1]) / 2.0

        offset_x = mid_x - self.center_x
        offset_y = mid_y - self.center_y
        distance = math.sqrt(offset_x ** 2 + offset_y ** 2)

        # 偏航角: 左→右 连线与水平线的夹角
        angle = self._compute_angle(left, right)

        max_r = max(c[2] for group in ring_groups for c in group)
        min_r = min(c[2] for group in ring_groups for c in group)

        # 更新稳定性 (含角度)
        self._update_stability(mid_x, mid_y, max_r, angle)

        result.update({
            'detected': True,
            'center_x': mid_x,
            'center_y': mid_y,
            'radius': float(max_r),
            'min_radius': float(min_r),
            'offset_x': float(offset_x),
            'offset_y': float(offset_y),
            'distance': float(distance),
            'ring_count': 2,
            'color': sorted_colors[0],  # 左环颜色
            'stable': self._stable,
            'circles': all_circles,
            'yaw_angle': float(angle),
            'centers_2': sorted_centers,
            'colors_2': sorted_colors,
        })

        return result

    def _detect_circles(self, blurred, scale=1.0):
        """新版保留 ALT；旧版先找圆心，再验证同心圆的各条真实边缘。"""
        min_dist = max(4, int(round(self.min_dist * scale)))
        min_radius = max(4, int(round(self.min_radius * scale)))
        max_radius = max(min_radius + 4, int(round(self.max_radius * scale))) if self.max_radius > 0 else 0
        inv = 1.0 / scale

        if self.hough_method == 'alt':
            circles = cv2.HoughCircles(
                blurred, cv2.HOUGH_GRADIENT_ALT, dp=1.5,
                minDist=min_dist, param1=self.hough_param1,
                param2=self.hough_param2, minRadius=min_radius,
                maxRadius=max_radius,
            )
            if circles is None:
                return []
            return [(int(round(c[0] * inv)), int(round(c[1] * inv)), int(round(c[2] * inv)))
                    for c in circles[0]]

        # 经典 Hough 每个圆心通常只返回一个半径，不能直接用于多圈过滤。
        candidates = cv2.HoughCircles(
            blurred, cv2.HOUGH_GRADIENT, dp=1.5,
            minDist=min_dist, param1=self.hough_param1,
            param2=self.hough_gradient_param2, minRadius=min_radius,
            maxRadius=max_radius,
        )
        if candidates is None:
            return []
        edges = cv2.Canny(blurred, self.hough_param1 / 2, self.hough_param1)
        # 容许 Hough 圆心和像素取整引入的少量误差。
        edges = cv2.dilate(edges, np.ones((3, 3), dtype=np.uint8))
        search_max_r = max_radius if max_radius > 0 else max(blurred.shape)
        radii = np.arange(max(1, min_radius), search_max_r + 1, dtype=np.float32)
        angles = np.arange(180, dtype=np.float32) * (2 * np.pi / 180)
        radial_x = radii[:, None] * np.cos(angles)
        radial_y = radii[:, None] * np.sin(angles)
        raw_circles = []
        for cx, cy, _ in candidates[0]:
            sampled = cv2.remap(
                edges, radial_x + cx, radial_y + cy, cv2.INTER_NEAREST,
                borderMode=cv2.BORDER_CONSTANT,
            )
            support = np.mean(sampled > 0, axis=1)
            # 一条边缘会占据相邻几个半径，只取覆盖率最高的一个。
            # 不复制 Hough 半径凑圈数，实心圆/孤立圆仍由 min_group_circles 过滤。
            supported = np.flatnonzero(support >= self.hough_gradient_support)
            if supported.size == 0:
                continue
            bands = np.split(supported, np.flatnonzero(np.diff(supported) > 1) + 1)
            for band in bands:
                best = band[np.argmax(support[band])]
                raw_circles.append((int(round(cx * inv)), int(round(cy * inv)),
                                    int(round(radii[best] * inv))))
        return raw_circles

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

    def _select_ring_groups(self, groups, frame_shape, max_groups=3):
        """
        选择多个环目标组，按评分排序。

        评分规则同 _select_best_group: 同心圆数量多、半径大、靠近画面中心的组优先。
        噪声过滤: 同心圆数量 < min_group_circles 的组视为噪声(孤立误检圆)丢弃,
        避免噪声单圆被计入环数、污染质心与偏航角。
        返回按评分降序排列的前 max_groups 个组。
        """
        h, w = frame_shape[:2]
        fcx, fcy = w / 2, h / 2

        scored = []
        for group in groups:
            if not group:
                continue
            # 噪声过滤: 同心圆圈数不足视为误检, 丢弃
            if len(group) < self.min_group_circles:
                continue
            largest = max(group, key=lambda c: c[2])
            cx, cy, r = largest
            dist = math.sqrt((cx - fcx) ** 2 + (cy - fcy) ** 2)
            score = len(group) * 100 + r * 2 - dist * 0.5
            scored.append((score, group))

        scored.sort(key=lambda p: p[0], reverse=True)
        return [g for _, g in scored[:max_groups]]

    def _compute_angle(self, left, right):
        """
        计算 left→right 连线与图像水平方向的夹角(度)。

        :param left:  (x, y) 左侧环圆心
        :param right: (x, y) 右侧环圆心
        :return: 角度(度), 正=顺时针(右偏), 负=逆时针(左偏)
        """
        dx = right[0] - left[0]
        dy = right[1] - left[1]
        if abs(dx) < 1.0:
            return 0.0
        return math.degrees(math.atan2(dy, dx))

    def _detect_ring_color(self, gray, cx, cy, radius):
        """
        黑环标注: 圆环实际为黑色, 仅判断环带ROI内暗像素占比。

        复用 process_frame 已计算的灰度图, 无需色彩空间转换。
        环带 = 外圆挖去内圆(0.6倍半径)。暗像素(gray < black_thresh)
        占比超过 black_ratio 标注为 'black', 否则 'unknown'。

        :param gray: 灰度图
        :return: 'black' 或 'unknown' (仅用于可视化/状态, 不参与定位逻辑)
        """
        h, w = gray.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)

        # 外圆
        cv2.circle(mask, (cx, cy), radius, 255, -1)
        # 挖去内圆 (保留圆环带)
        inner_r = max(int(radius * 0.6), 5)
        cv2.circle(mask, (cx, cy), inner_r, 0, -1)

        roi_mask = mask > 0
        roi_count = np.count_nonzero(roi_mask)
        if roi_count == 0:
            # 环带为空, 退化到整个圆区域
            cv2.circle(mask, (cx, cy), radius, 255, -1)
            roi_mask = mask > 0
            roi_count = np.count_nonzero(roi_mask)
        if roi_count == 0:
            return 'unknown'

        # 暗像素占比
        dark = (gray < self.black_thresh) & roi_mask
        ratio = np.count_nonzero(dark) / roi_count

        return 'black' if ratio >= self.black_ratio else 'unknown'

    def _update_stability(self, cx, cy, r, angle=None):
        """更新位置稳定性跟踪 (含可选角度)"""
        self._history_x.append(cx)
        self._history_y.append(cy)
        self._history_r.append(r)
        if angle is not None:
            self._history_angle.append(angle)

        # 保持最近N帧
        max_len = self.stability_frames * 2
        if len(self._history_x) > max_len:
            self._history_x = self._history_x[-max_len:]
            self._history_y = self._history_y[-max_len:]
            self._history_r = self._history_r[-max_len:]
        if len(self._history_angle) > max_len:
            self._history_angle = self._history_angle[-max_len:]

        # 判定稳定性: 最近N帧的位置标准差 < 阈值
        if len(self._history_x) >= self.stability_frames:
            recent_x = self._history_x[-self.stability_frames:]
            recent_y = self._history_y[-self.stability_frames:]

            std_x = np.std(recent_x)
            std_y = np.std(recent_y)

            # 角度稳定性 (阈值 2.0 度)
            angle_stable = True
            if len(self._history_angle) >= self.stability_frames:
                recent_a = self._history_angle[-self.stability_frames:]
                std_a = np.std(recent_a)
                angle_stable = std_a < 2.0

            if (std_x < self.stability_threshold
                    and std_y < self.stability_threshold
                    and angle_stable):
                self._stable = True
                self._locked_center = (
                    np.mean(recent_x),
                    np.mean(recent_y)
                )
                self._locked_radius = np.mean(
                    self._history_r[-self.stability_frames:]
                )
                if len(self._history_angle) >= self.stability_frames:
                    self._locked_angle = np.mean(
                        self._history_angle[-self.stability_frames:]
                    )
            else:
                self._stable = False
                self._locked_center = None
                self._locked_angle = None

    def get_locked_position(self):
        """获取锁定的稳定圆心位置"""
        return self._locked_center, self._locked_radius

    def draw_overlay(self, frame, result, labels=None):
        """
        在帧上绘制检测结果

        :param frame: 要绘制的图像(会被原地修改)
        :param result: process_frame()返回的结果字典
        :param labels: 各环实际代号列表 (按x从左到右, 与centers_3/centers_2
                       对应; 未提供或长度不符时退回 L/C/R 标注)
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

        # 颜色映射
        colors_draw = {
            'red': (0, 0, 255),
            'green': (0, 255, 0),
            'blue': (255, 0, 0),
            'yellow': (0, 255, 255),
            'black': (50, 50, 50),
            'unknown': (255, 255, 0),
        }
        draw_color = colors_draw.get(result['color'], (255, 255, 0))

        # --- 三环模式可视化 ---
        centers_3 = result.get('centers_3', [])
        colors_3 = result.get('colors_3', [])
        centers_2 = result.get('centers_2', [])
        colors_2 = result.get('colors_2', [])

        if len(centers_3) == 3:
            # 绘制三个环的圆心 (不同颜色标记)
            ring_colors_draw = [
                colors_draw.get(c, (255, 255, 0)) for c in colors_3
            ] if len(colors_3) == 3 else [(0, 255, 255)] * 3

            for i, (px, py) in enumerate(centers_3):
                ix, iy = int(px), int(py)
                cv2.circle(frame, (ix, iy), 5, ring_colors_draw[i], -1)
                # 标签: 实际环号代号 (未提供或长度不符时退回 L/C/R)
                label = (labels[i] if labels and len(labels) == 3
                         else ['L', 'C', 'R'][i])
                cv2.putText(frame, label, (ix + 8, iy - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            ring_colors_draw[i], 1)

            # 连线: left → center → right
            for i in range(len(centers_3) - 1):
                p1 = (int(centers_3[i][0]), int(centers_3[i][1]))
                p2 = (int(centers_3[i + 1][0]), int(centers_3[i + 1][1]))
                cv2.line(frame, p1, p2, (255, 255, 255), 2)

            # 角度指示线 (从质心向右延伸, 倾斜角度=yaw_angle)
            cx_q, cy_q = result['center_x'], result['center_y']
            angle_rad = math.radians(result.get('yaw_angle', 0.0))
            line_len = 80
            end_x = int(cx_q + line_len * math.cos(angle_rad))
            end_y = int(cy_q + line_len * math.sin(angle_rad))
            cv2.line(frame, (int(cx_q), int(cy_q)), (end_x, end_y),
                     (0, 0, 255), 2)

        elif len(centers_2) == 2:
            # 绘制两个环的圆心 (L/R 标签)
            ring_colors_draw = [
                colors_draw.get(c, (255, 255, 0)) for c in colors_2
            ] if len(colors_2) == 2 else [(0, 255, 255)] * 2

            for i, (px, py) in enumerate(centers_2):
                ix, iy = int(px), int(py)
                cv2.circle(frame, (ix, iy), 5, ring_colors_draw[i], -1)
                # 标签: 实际环号代号 (未提供或长度不符时退回 L/R)
                label = (labels[i] if labels and len(labels) == 2
                         else ['L', 'R'][i])
                cv2.putText(frame, label, (ix + 8, iy - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            ring_colors_draw[i], 1)

            # 连线: left → right
            p1 = (int(centers_2[0][0]), int(centers_2[0][1]))
            p2 = (int(centers_2[1][0]), int(centers_2[1][1]))
            cv2.line(frame, p1, p2, (255, 255, 255), 2)

            # 角度指示线 (从中点向右延伸, 倾斜角度=yaw_angle)
            cx_q, cy_q = result['center_x'], result['center_y']
            angle_rad = math.radians(result.get('yaw_angle', 0.0))
            line_len = 80
            end_x = int(cx_q + line_len * math.cos(angle_rad))
            end_y = int(cy_q + line_len * math.sin(angle_rad))
            cv2.line(frame, (int(cx_q), int(cy_q)), (end_x, end_y),
                     (0, 0, 255), 2)

        # 绘制所有同心圆轮廓
        for (x, y, r) in result['circles']:
            cv2.circle(frame, (x, y), r, draw_color, 1)

        # 绘制质心/圆心
        cx, cy = int(result['center_x']), int(result['center_y'])
        cv2.circle(frame, (cx, cy), 3, (0, 255, 255), -1)

        # 偏移线 (准心 → 质心)
        cv2.line(frame, (int(round(self.center_x)), int(round(self.center_y))),
                 (cx, cy), (0, 255, 255), 2)

        # 文本信息
        info_y = 30
        cv2.putText(frame,
                    f"Ring x{result['ring_count']} {result['color']}",
                    (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    draw_color, 2)
        info_y += 25
        cv2.putText(frame,
                    f"Offset: ({result['offset_x']:.1f}, "
                    f"{result['offset_y']:.1f}) d={result['distance']:.1f}",
                    (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1)

        if (result.get('yaw_angle', 0.0) != 0.0
                or len(centers_3) == 3 or len(centers_2) == 2):
            info_y += 25
            angle_color = (0, 255, 0) if abs(result['yaw_angle']) < 3.0 \
                else (0, 0, 255)
            cv2.putText(frame,
                        f"Angle: {result['yaw_angle']:.2f} deg",
                        (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        angle_color, 2)

        if result['stable']:
            info_y += 25
            cv2.putText(frame, "LOCKED", (10, info_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
