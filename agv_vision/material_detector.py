#!/usr/bin/env python3
"""
物块颜色识别器 - 检测转盘上物料的颜色和位置

检测流程:
  1. 转HSV → 对6种颜色分别做阈值分割
  2. 形态学去噪 (开运算去小噪点 + 闭运算填空洞)
  3. 轮廓查找 → 按面积筛选 → 计算质心
  4. 对每个轮廓判定颜色 (取匹配像素最多的颜色)
  5. 与任务码对比，找到目标颜色物料的位置

颜色编号 (对应比赛规则):
  1=红, 2=黄, 3=蓝, 4=绿, 5=黑, 6=浅蓝
"""

import cv2
import numpy as np
import math


# 颜色编号 → 名称
COLOR_NAMES = {
    1: 'red',
    2: 'yellow',
    3: 'blue',
    4: 'green',
    5: 'black',
    6: 'lightblue',
}

# 名称 → 编号
NAME_TO_ID = {v: k for k, v in COLOR_NAMES.items()}


class MaterialSlotTracker:
    """
    物块槽位固定ID跟踪器

    对检测到的物块维护固定槽位号 (1..max_id):
    - 每个物块有固定槽位ID, 不随位置变化重新分配
    - 1号消失 → 剩余物块仍为 2,3; 3号消失 → 剩余为 1,2
    - 消失后重现 → 恢复原编号
    - 同时检测到 max_id 个物块时, 强制从左到右分配为 1,2,3
    - 可见槽位ID必须从左到右递增: 如从左到右为 2,1 时强制输出为 1,2
    - 可见为两环且ID为 1,3 时, 强制改为 1,2
    """

    def __init__(self, max_id=3, match_dist=90.0,
                 lost_frames=8, ghost_frames=30):
        self.max_id = max_id
        self.match_dist = match_dist
        self.lost_frames = lost_frames
        self.ghost_frames = ghost_frames

        # 活跃轨迹: [{'id', 'x', 'y', 'missed'}, ...]
        self.active = []
        # 幽灵记忆: [{'id', 'x', 'y', 'age'}, ...]
        self.ghosts = []

    def reset(self):
        """重置跟踪状态"""
        self.active = []
        self.ghosts = []

    def update(self, materials):
        """
        用当前帧检测到的物块更新槽位跟踪

        :param materials: detect_all() 返回的物块dict列表 (含 'cx','cy')
        :return: 物块列表, 每个物块额外带 'slot_id' 字段
        """
        dets = [(float(m['cx']), float(m['cy'])) for m in materials]
        n_det = len(dets)
        n_act = len(self.active)

        # ---- 1) 最近邻匹配 (全局最优) ----
        matched_det = [-1] * n_det
        matched_act = [False] * n_act

        pairs = []
        for i, t in enumerate(self.active):
            for j, d in enumerate(dets):
                dist = math.hypot(t['x'] - d[0], t['y'] - d[1])
                if dist < self.match_dist:
                    pairs.append((dist, i, j))
        pairs.sort(key=lambda p: p[0])

        for _dist, i, j in pairs:
            if matched_act[i] or matched_det[j] != -1:
                continue
            matched_act[i] = True
            matched_det[j] = i

        # ---- 2) 更新已匹配轨迹 / 处理丢失轨迹 ----
        new_active = []
        for i, t in enumerate(self.active):
            if matched_act[i]:
                j = next(j for j, mi in enumerate(matched_det) if mi == i)
                x, y = dets[j]
                new_active.append({'id': t['id'], 'x': x, 'y': y, 'missed': 0})
            else:
                t['missed'] += 1
                if t['missed'] >= self.lost_frames:
                    # 确认丢失 -> 转为幽灵记忆 (保留原 ID)
                    self.ghosts.append({'id': t['id'], 'x': t['x'],
                                        'y': t['y'], 'age': 0})
                else:
                    # 还在容忍期内, 保留轨迹(位置沿用上帧)
                    new_active.append(t)

        # ---- 3) 处理未匹配的检测点 (新出现的物块) ----
        unmatched_dets = []
        for j, d in enumerate(dets):
            if matched_det[j] == -1:
                unmatched_dets.append((j, d))

        if unmatched_dets:
            # 按x坐标从左到右排序
            unmatched_dets.sort(key=lambda item: item[1][0])
            used = {t['id'] for t in new_active}

            for j, d in unmatched_dets:
                # 3a) 尝试按位置收回幽灵记忆 (恢复原 ID)
                best_ghost = None
                best_dist = None
                for g in self.ghosts:
                    gd = math.hypot(g['x'] - d[0], g['y'] - d[1])
                    if gd < self.match_dist and (best_dist is None or gd < best_dist):
                        best_dist = gd
                        best_ghost = g
                if best_ghost is not None:
                    self.ghosts.remove(best_ghost)
                    new_active.append({'id': best_ghost['id'],
                                       'x': d[0], 'y': d[1], 'missed': 0})
                    used.add(best_ghost['id'])
                    continue

                # 3b) 全新物块 -> 分配最小的空闲ID
                free_ids = [i for i in range(1, self.max_id + 1) if i not in used]
                if free_ids:
                    new_id = min(free_ids)
                    new_active.append({'id': new_id, 'x': d[0],
                                       'y': d[1], 'missed': 0})
                    used.add(new_id)

        # ---- 3.5) 强制刷新: 同时检测到 max_id 个物块, 从左到右重新分配 ----
        if len(dets) == self.max_id:
            sorted_dets = sorted(dets, key=lambda d: d[0])
            new_active = []
            for idx, d in enumerate(sorted_dets):
                new_active.append({'id': idx + 1, 'x': d[0],
                                   'y': d[1], 'missed': 0})
            # 三个物块都出现, 不再需要幽灵记忆
            self.ghosts = []

        # ---- 3.7) 顺序修正: 可见轨迹ID从左到右必须递增 ----
        # 匹配错位导致从左到右为 2,1 (或 3,1 / 3,2 等) 时,
        # 按x排序强制把升序ID重新分配给可见轨迹, 输出恢复 1,2
        new_active.sort(key=lambda t: t['x'])
        visible_ids = sorted(t['id'] for t in new_active)
        if visible_ids != [t['id'] for t in new_active]:
            for t, new_id in zip(new_active, visible_ids):
                t['id'] = new_id

        # ---- 3.8) 两环可见且为 1,3 时, 强制改为 1,2 ----
        # (3.7 已保证 new_active 按x从左到右排序, 直接左1右2)
        if len(new_active) == 2 and visible_ids == [1, 3]:
            for t, new_id in zip(new_active, (1, 2)):
                t['id'] = new_id

        # ---- 4) 幽灵老化, 超时释放 ----
        kept_ghosts = []
        for g in self.ghosts:
            g['age'] += 1
            if g['age'] < self.ghost_frames:
                kept_ghosts.append(g)
        self.ghosts = kept_ghosts

        self.active = new_active

        # ---- 把 slot_id 写回物块 dict (每个轨迹只匹配一次) ----
        remaining = list(self.active)
        result = []
        for m in materials:
            best_i = None
            best_d = float('inf')
            for i, t in enumerate(remaining):
                d = math.hypot(t['x'] - m['cx'], t['y'] - m['cy'])
                if d < best_d:
                    best_d = d
                    best_i = i
            if best_i is None:
                continue
            t = remaining.pop(best_i)
            m2 = dict(m)
            m2['slot_id'] = t['id']
            result.append(m2)
        return result

    def get_visible_slots(self):
        """返回当前可见的槽位列表 (升序)"""
        return sorted({t['id'] for t in self.active})

    def get_missing_slots(self):
        """返回当前缺失的槽位列表 (如 1号消失返回 [1])"""
        visible = {t['id'] for t in self.active}
        return [i for i in range(1, self.max_id + 1) if i not in visible]


class MaterialDetector:
    """物块颜色检测器"""

    def __init__(self, config=None):
        cfg = config or {}

        # 画面中心 (用于计算偏移)
        self.center_x = cfg.get('center_x', 320)
        self.center_y = cfg.get('center_y', 240)

        # ROI 检测区域 [x, y, w, h] (可选，None=全图)
        self.roi = cfg.get('roi', None)

        # 轮廓面积阈值
        self.min_area = cfg.get('min_area', 800)
        self.max_area = cfg.get('max_area', 80000)

        # 形态学核
        self.kernel_small = np.ones((3, 3), np.uint8)
        self.kernel_med = np.ones((5, 5), np.uint8)

        # HSV 颜色范围 (每种颜色可以有多个范围)
        self.hsv_ranges = {
            # 1=红 (红色在HSV中跨0度，需要两段)
            1: [
                (np.array([0, 80, 80]), np.array([10, 255, 255])),
                (np.array([156, 80, 80]), np.array([180, 255, 255])),
            ],
            # 2=黄
            # 2: [
            #     (np.array([15, 80, 80]), np.array([35, 255, 255])),
            # ],
            # 3=蓝
            3: [
                (np.array([95, 165, 56]), np.array([115, 255, 255])),
            ],
            # 4=绿
            4: [
                (np.array([35, 50, 50]), np.array([85, 255, 255])),
            ],
            # 5=黑 (低饱和 + 低亮度)
            #5: [
           #     (np.array([0, 64, 52]), np.array([180, 131, 140])),
            #],
            # 6=浅蓝 (高亮度 + 中等饱和度)
            6: [
                (np.array([95, 127, 198]), np.array([125, 255, 255])),
            ],
        }

        # 每种颜色形态学参数 (有些颜色需要更激进的去噪)
        self.morph_params = {
            1: {'open': 2, 'close': 2},  # 红
            2: {'open': 2, 'close': 2},  # 黄
            3: {'open': 2, 'close': 2},  # 蓝
            4: {'open': 2, 'close': 2},  # 绿
            5: {'open': 3, 'close': 3},  # 黑 (噪声多，加强去噪)
            6: {'open': 2, 'close': 2},  # 浅蓝
        }

        # 槽位跟踪配置
        self.slot_match_dist = cfg.get('slot_match_dist', 90.0)
        self.slot_lost_frames = cfg.get('slot_lost_frames', 8)
        self.slot_ghost_frames = cfg.get('slot_ghost_frames', 30)

        # 固定ID槽位跟踪器 (物块消失后保持原槽位号)
        self.slot_tracker = MaterialSlotTracker(
            max_id=3,
            match_dist=self.slot_match_dist,
            lost_frames=self.slot_lost_frames,
            ghost_frames=self.slot_ghost_frames,
        )

    def set_center(self, x, y):
        """设置画面准心"""
        self.center_x = x
        self.center_y = y

    def set_roi(self, roi):
        """
        设置ROI检测区域
        :param roi: [x, y, w, h] 或 None
        """
        self.roi = roi

    def detect_all(self, frame):
        """
        检测画面中所有物料

        :param frame: BGR图像
        :return: list of dict, 每个检测到的物料:
            {
                'color_id': int,       # 颜色编号 1-6
                'color_name': str,     # 颜色名称
                'cx': int,             # 质心X (原图坐标)
                'cy': int,             # 质心Y (原图坐标)
                'area': int,           # 轮廓面积
                'offset_x': float,     # 相对准心X偏移
                'offset_y': float,     # 相对准心Y偏移
                'distance': float,     # 偏移距离
                'contour': np.array,   # 轮廓点
            }
        """
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h_frame, w_frame = frame.shape[:2]

        # 如果有ROI，裁切处理区域
        roi_x, roi_y = 0, 0
        if self.roi:
            rx, ry, rw, rh = self.roi
            hsv_work = hsv[ry:ry+rh, rx:rx+rw]
            roi_x, roi_y = rx, ry
        else:
            hsv_work = hsv

        # 对每种颜色做阈值分割 + 轮廓检测
        all_materials = []
        # 记录已使用的像素区域 (避免同个物料被多颜色重复检测)
        used_mask = np.zeros(hsv_work.shape[:2], dtype=np.uint8)

        # 先检测彩色 (面积大的更可靠)，黑色放最后 (容易误检)
        for color_id in [1, 2, 3, 4, 6, 5]:
            color_mask = self._get_color_mask(hsv_work, color_id)
            if color_mask is None:
                continue

            # 去除已占用的区域
            color_mask = cv2.bitwise_and(color_mask, cv2.bitwise_not(used_mask))

            # 轮廓检测
            contours, _ = cv2.findContours(
                color_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_area or area > self.max_area:
                    continue

                # 计算质心
                M = cv2.moments(contour)
                if M['m00'] == 0:
                    continue
                cx = int(M['m10'] / M['m00']) + roi_x
                cy = int(M['m01'] / M['m00']) + roi_y

                # 验证: 在质心附近再次确认颜色 (防止边缘误判)
                verified_color = self._verify_color_at(hsv, cx, cy, color_id)
                if not verified_color:
                    continue

                # 计算偏移
                offset_x = cx - self.center_x
                offset_y = cy - self.center_y
                dist = math.sqrt(offset_x**2 + offset_y**2)

                all_materials.append({
                    'color_id': color_id,
                    'color_name': COLOR_NAMES.get(color_id, 'unknown'),
                    'cx': cx,
                    'cy': cy,
                    'area': area,
                    'offset_x': float(offset_x),
                    'offset_y': float(offset_y),
                    'distance': float(dist),
                    'contour': contour,
                })

                # 标记已使用区域 (以质心为圆心画圆)
                cv2.circle(used_mask, (cx - roi_x, cy - roi_y), 30, 255, -1)

        return all_materials

    def detect_slots(self, frame):
        """
        检测物块并按固定槽位跟踪, 物块消失后保持原槽位号

        放置 1,2,3 → missing=[] 且 slot_id=[1,2,3]
        1号消失 → missing=[1], 剩余物块 slot_id=[2,3]

        :param frame: BGR图像
        :return: (tracked, missing_slots)
            tracked: 物块列表, 每个带 'slot_id' 字段 (1/2/3)
            missing_slots: 缺失的槽位列表 (如 [1])
        """
        materials = self.detect_all(frame)
        tracked = self.slot_tracker.update(materials)
        return tracked, self.slot_tracker.get_missing_slots()

    def detect_single_color(self, frame, target_color_id):
        """
        

        :param frame: BGR图像
        :param target_color_id: 目标颜色编号 (1-6)
        :return: list of dict, 检测到的该颜色物料列表
        """
        if target_color_id not in self.hsv_ranges:
            return []

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # ROI裁切
        roi_x, roi_y = 0, 0
        if self.roi:
            rx, ry, rw, rh = self.roi
            hsv_work = hsv[ry:ry+rh, rx:rx+rw]
            roi_x, roi_y = rx, ry
        else:
            hsv_work = hsv

        # 只对目标颜色做阈值分割
        color_mask = self._get_color_mask(hsv_work, target_color_id)
        if color_mask is None:
            return []

        # 轮廓检测
        contours, _ = cv2.findContours(
            color_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        results = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_area or area > self.max_area:
                continue

            # 计算质心
            M = cv2.moments(contour)
            if M['m00'] == 0:
                continue
            cx = int(M['m10'] / M['m00']) + roi_x
            cy = int(M['m01'] / M['m00']) + roi_y

            # 验证质心处颜色
            if not self._verify_color_at(hsv, cx, cy, target_color_id):
                continue

            # 计算偏移
            offset_x = cx - self.center_x
            offset_y = cy - self.center_y
            dist = math.sqrt(offset_x**2 + offset_y**2)

            results.append({
                'color_id': target_color_id,
                'color_name': COLOR_NAMES.get(target_color_id, 'unknown'),
                'cx': cx,
                'cy': cy,
                'area': area,
                'offset_x': float(offset_x),
                'offset_y': float(offset_y),
                'distance': float(dist),
                'contour': contour,
            })

        return results

    def find_target(self, frame, target_color_id):
        """
        在画面中查找指定颜色的物料 (只检测目标颜色，高效)

        :param frame: BGR图像
        :param target_color_id: 目标颜色编号 (1-6)
        :return: dict (物料信息) 或 None (未找到)
        """
        targets = self.detect_single_color(frame, target_color_id)

        if not targets:
            return None

        # 选择面积最大的 (最可靠的检测)
        return max(targets, key=lambda m: m['area'])

    def contour_width_to_mm(self, contour, converter):
        """
        用轮廓水平像素宽度 (最右x - 最左x) 估算深度, 换算三维坐标 (x,y,z) mm

        与 material_serial / turntable_tune 预期一致:
          pixel_diameter = boundingRect 宽度 (最右-最左)
          Z = f_avg * material_diameter_mm / pixel_diameter, X/Y 用质心换算

        :param contour: OpenCV轮廓 (numpy array)
        :param converter: CoordConverter 实例
        :return: (x_mm, y_mm, z_mm) 或 None
        """
        if contour is None or len(contour) < 5:
            return None
        _x, _y, w_px, _h = cv2.boundingRect(contour)
        if w_px < 1.0:
            return None
        M = cv2.moments(contour)
        if M['m00'] == 0:
            return None
        cx = M['m10'] / M['m00']
        cy = M['m01'] / M['m00']
        return converter.material_pixel_to_mm(cx, cy, float(w_px))

    def _get_color_mask(self, hsv, color_id):
        """获取指定颜色的二值蒙版"""
        ranges = self.hsv_ranges.get(color_id)
        if not ranges:
            return None

        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            m = cv2.inRange(hsv, lower, upper)
            mask = cv2.bitwise_or(mask, m)

        # 形态学处理
        mp = self.morph_params.get(color_id, {'open': 2, 'close': 2})
        kernel = self.kernel_med if mp['open'] >= 3 else self.kernel_small

        if mp['open'] > 0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=mp['open'])
        if mp['close'] > 0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=mp['close'])

        return mask

    def _verify_color_at(self, hsv, cx, cy, expected_color_id, sample_radius=8):
        """
        在质心附近采样，验证颜色是否真的匹配
        防止轮廓边缘误判
        """
        h, w = hsv.shape[:2]
        x1 = max(0, cx - sample_radius)
        y1 = max(0, cy - sample_radius)
        x2 = min(w, cx + sample_radius)
        y2 = min(h, cy + sample_radius)

        if x1 >= x2 or y1 >= y2:
            return False

        roi = hsv[y1:y2, x1:x2]
        if roi.size == 0:
            return False

        # 对每种颜色计算采样区域内的匹配像素比例
        best_id = 0
        best_count = 0
        for cid, ranges in self.hsv_ranges.items():
            count = 0
            for lower, upper in ranges:
                m = cv2.inRange(roi, lower, upper)
                count += cv2.countNonZero(m)
            if count > best_count:
                best_count = count
                best_id = cid

        total_pixels = roi.shape[0] * roi.shape[1]
        # 匹配像素占比超过 20% 且确实是目标颜色
        if best_id == expected_color_id and best_count > total_pixels * 0.2:
            return True

        return False

    def draw_overlay(self, frame, materials, target_color_id=None,
                     missing_slots=None):
        """
        绘制检测结果

        :param frame: 图像 (原地修改)
        :param materials: detect_all() 返回的列表
        :param target_color_id: 当前目标颜色编号 (高亮显示)
        :param missing_slots: 缺失槽位列表 (如 [1], 可选)
        """
        # 绘制准心
        ccx, ccy = int(round(self.center_x)), int(round(self.center_y))
        cv2.line(frame,
                 (ccx - 15, ccy),
                 (ccx + 15, ccy), (0, 255, 0), 1)
        cv2.line(frame,
                 (ccx, ccy - 15),
                 (ccx, ccy + 15), (0, 255, 0), 1)

        # 缺失槽位提示
        if missing_slots:
            cv2.putText(frame, f'missing slots: {missing_slots}', (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

        # 颜色 → 绘制用BGR
        draw_colors = {
            1: (0, 0, 255),     # 红
            2: (0, 255, 255),   # 黄
            3: (255, 0, 0),     # 蓝
            4: (0, 255, 0),     # 绿
            5: (50, 50, 50),    # 黑
            6: (255, 200, 0),   # 浅蓝
        }

        for mat in materials:
            cid = mat['color_id']
            color_bgr = draw_colors.get(cid, (200, 200, 200))
            is_target = (target_color_id is not None and cid == target_color_id)

            # 绘制轮廓
            thickness = 3 if is_target else 1
            cv2.drawContours(frame, [mat['contour']], -1, color_bgr, thickness)

            # 绘制质心
            cv2.circle(frame, (mat['cx'], mat['cy']), 4, color_bgr, -1)

            # 标签
            label = f"{mat['color_name']}({cid})"
            if is_target:
                label += " *"  # 标记目标
            cv2.putText(frame, label,
                        (mat['cx'] - 30, mat['cy'] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_bgr, 1)

            # 槽位号徽标 (物块右上方)
            slot_id = mat.get('slot_id')
            if slot_id is not None:
                bx, by = mat['cx'] + 24, mat['cy'] - 28
                slot_color = {
                    1: (0, 0, 255),    # 红
                    2: (0, 255, 0),    # 绿
                    3: (255, 0, 0),    # 蓝
                }.get(slot_id, (200, 200, 200))
                cv2.circle(frame, (bx, by), 14, (30, 30, 30), -1)
                cv2.circle(frame, (bx, by), 14, slot_color, 2)
                cv2.putText(frame, str(slot_id), (bx - 6, by + 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, slot_color, 2)

            # 如果是目标，画线连到准心
            if is_target:
                cv2.line(frame,
                         (ccx, ccy),
                         (int(round(mat['cx'])), int(round(mat['cy']))),
                         (0, 255, 255), 2)
