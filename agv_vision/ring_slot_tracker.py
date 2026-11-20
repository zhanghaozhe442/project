"""三环物理编号跟踪：三环初始化、相机运动补偿、一对一全局匹配。

遮挡后的可见环保留原编号。预测坐标仅供关联，不作为检测结果发给下位机。
光流用于运动补偿；光流失败时仍可用连续检测和已有环位关联，不因缺环清空编号。
超出关联距离或连续丢失参考后，暂不输出无法确认的环号。
"""

from itertools import combinations, permutations
import math

import cv2
import numpy as np


class RingSlotTracker:
    def __init__(self, max_id=3, match_dist=90.0, lost_frames=8,
                 ghost_frames=30, bootstrap_frames=3):
        if max_id != 3 or match_dist <= 0 or min(lost_frames, ghost_frames, bootstrap_frames) < 1:
            raise ValueError('三环跟踪器需要 max_id=3 和正数阈值')
        self.max_id, self.match_dist = max_id, float(match_dist)
        self.lost_frames, self.ghost_frames = lost_frames, ghost_frames
        self.bootstrap_frames = int(bootstrap_frames)
        self.reset()

    def reset(self):
        self.active, self.ghosts = [], []
        self._anchors = None
        self._pose_valid = False
        self._gray = None
        self._gray_shape = None
        self._bootstrap = None
        self._bootstrap_count = 0
        self._uncertain_frames = 0
        self._missed = np.zeros(3, dtype=int)
        self._visible = []
        self.status = 'initializing: need all 3 rings'

    @property
    def initialized(self):
        return self._anchors is not None

    @staticmethod
    def _valid_layout(points):
        if len(points) != 3 or not np.isfinite(points).all():
            return False
        left, middle, right = points
        d1, d2 = np.linalg.norm(middle - left), np.linalg.norm(right - middle)
        if min(d1, d2) < 8 or max(d1, d2) > 2.5 * min(d1, d2):
            return False
        axis = right - left
        offset = middle - left
        perpendicular = abs(axis[0] * offset[1] - axis[1] * offset[0]) / np.linalg.norm(axis)
        return perpendicular <= 0.25 * min(d1, d2)

    def _initialize(self, points):
        order = np.argsort(points[:, 0], kind='stable') if len(points) else []
        ordered = points[order] if len(points) else points
        if not self._valid_layout(ordered):
            self._bootstrap, self._bootstrap_count = None, 0
            self.status = 'initializing: need all 3 collinear rings'
            return []
        consistent = False
        if self._bootstrap is not None:
            delta = ordered - self._bootstrap
            shift = np.median(delta, axis=0)
            spacing = min(np.linalg.norm(ordered[1] - ordered[0]),
                          np.linalg.norm(ordered[2] - ordered[1]))
            consistent = np.max(np.linalg.norm(delta - shift, axis=1)) <= spacing * 0.2
        self._bootstrap_count = self._bootstrap_count + 1 if consistent else 1
        self._bootstrap = ordered.copy()
        self.status = f'initializing: 3 rings {self._bootstrap_count}/{self.bootstrap_frames}'
        if self._bootstrap_count < self.bootstrap_frames:
            return []
        self._anchors = ordered.copy()
        self._pose_valid = True
        self._missed[:] = 0
        self._uncertain_frames = 0
        return [(int(index), slot) for slot, index in enumerate(order)]

    @staticmethod
    def _to_flow_gray(frame):
        h, w = frame.shape[:2]
        inv_scale = 2.0 if max(h, w) >= 480 else 1.0
        if inv_scale > 1.0:
            small = cv2.resize(frame, (max(16, w // 2), max(16, h // 2)),
                               interpolation=cv2.INTER_AREA)
            gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY) if small.ndim == 3 else small
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame.copy()
        return gray, (h, w), inv_scale

    def _camera_motion(self, frame):
        if frame is None:
            self._gray = None
            self._gray_shape = None
            return None
        gray, full_shape, inv_scale = self._to_flow_gray(frame)
        previous = self._gray
        previous_shape = getattr(self, '_gray_shape', None)
        self._gray = gray
        self._gray_shape = full_shape
        if previous is None:
            return None
        if previous_shape != full_shape or previous.shape != gray.shape:
            self.reset()
            self._gray = gray
            self._gray_shape = full_shape
            return None
        if np.array_equal(previous, gray):
            return np.array([[1., 0., 0.], [0., 1., 0.]])
        try:
            features = cv2.goodFeaturesToTrack(previous, maxCorners=60,
                                               qualityLevel=0.01, minDistance=7)
            if features is None or len(features) < 8:
                return None
            win = (15, 15) if inv_scale > 1.0 else (21, 21)
            moved, status, _ = cv2.calcOpticalFlowPyrLK(previous, gray, features, None,
                                                      winSize=win, maxLevel=3)
            if moved is None or status is None:
                return None
            backward, back_status, _ = cv2.calcOpticalFlowPyrLK(gray, previous, moved, None,
                                                              winSize=win, maxLevel=3)
            if backward is None or back_status is None:
                return None
            source, target = features.reshape(-1, 2), moved.reshape(-1, 2)
            valid = ((status.ravel() == 1) & (back_status.ravel() == 1)
                     & np.isfinite(target).all(axis=1)
                     & (np.linalg.norm(backward.reshape(-1, 2) - source, axis=1) <= 1.5))
            if np.count_nonzero(valid) < 8:
                return None
            matrix, inliers = cv2.estimateAffinePartial2D(
                source[valid], target[valid], method=cv2.RANSAC,
                ransacReprojThreshold=2., maxIters=300, confidence=0.99)
            if matrix is None or inliers is None or not np.isfinite(matrix).all():
                return None
            if inv_scale != 1.0:
                matrix = matrix.copy()
                matrix[:, 2] *= inv_scale
            scale = math.hypot(matrix[0, 0], matrix[1, 0])
            angle = abs(math.degrees(math.atan2(matrix[1, 0], matrix[0, 0])))
            if (np.count_nonzero(inliers) < 8 or np.mean(inliers) < 0.65
                    or not 0.85 <= scale <= 1.15 or angle > 15
                    or np.linalg.norm(matrix[:, 2]) > 0.25 * math.hypot(*full_shape)):
                return None
            return matrix
        except cv2.error:
            return None

    def _associate(self, points):
        spacing = min(np.linalg.norm(self._anchors[i] - self._anchors[j])
                      for i, j in combinations(range(3), 2))
        gate = min(self.match_dist, 0.4 * spacing)
        # 仅三个目标，穷举求真正的全局最优匹配，无需引入 SciPy。
        for count in range(min(len(points), 3), 0, -1):
            candidates = []
            for detections in combinations(range(len(points)), count):
                for slots in permutations(range(3), count):
                    errors = np.linalg.norm(points[list(detections)] - self._anchors[list(slots)], axis=1)
                    if np.all(errors <= gate):
                        candidates.append((float(np.dot(errors, errors)), list(zip(detections, slots))))
            if candidates:
                candidates.sort(key=lambda candidate: candidate[0])
                if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.02 * gate ** 2:
                    return []
                return candidates[0][1]
        return []

    def _result(self, materials, matches):
        self._visible = sorted(slot + 1 for _, slot in matches)
        if self._anchors is not None:
            self.active = [{'id': slot + 1, 'x': float(point[0]), 'y': float(point[1]),
                            'missed': int(self._missed[slot])}
                           for slot, point in enumerate(self._anchors)]
        return [dict(materials[index], slot_id=slot + 1) for index, slot in sorted(matches)]

    def _uncertain(self, materials, points):
        self._pose_valid = False
        self._uncertain_frames += 1
        self._missed += 1
        # 三环都重新可见时，用连续多帧重新建立参考；不靠两个环猜偏移。
        if len(points) == 3:
            matches = self._initialize(points)
            if matches:
                self.status = 'tracking: visible=[1, 2, 3] (reinitialized)'
                return self._result(materials, matches)
        else:
            self._bootstrap, self._bootstrap_count = None, 0
        if self._uncertain_frames >= self.ghost_frames:
            self._anchors = None
            self.active = []
        prefix = 'reference lost' if self._uncertain_frames >= self.lost_frames else 'uncertain camera pose / ring IDs'
        self.status = prefix + ': show all 3 rings'
        return self._result(materials, [])

    def update(self, materials, frame=None):
        materials = list(materials)
        motion = self._camera_motion(frame)
        previous_anchors = None if self._anchors is None else self._anchors.copy()
        if self._anchors is not None and motion is not None and self._pose_valid:
            self._anchors = self._anchors @ motion[:, :2].T + motion[:, 2]
        points = np.asarray([(m['cx'], m['cy']) for m in materials], dtype=float).reshape(-1, 2)
        if len(points) > 3 or not np.isfinite(points).all():
            self._bootstrap, self._bootstrap_count = None, 0
            return self._uncertain([], np.empty((0, 2)))
        if self._anchors is None:
            matches = self._initialize(points)
            if matches:
                self.status = 'tracking: visible=[1, 2, 3]'
            return self._result(materials, matches)
        if not self._pose_valid:
            return self._uncertain(materials, points)
        if len(points) == 3 and not self._valid_layout(points[np.argsort(points[:, 0])]):
            return self._uncertain([], np.empty((0, 2)))
        matches = self._associate(points)
        position_continuity = motion is None
        if motion is not None and len(points):
            # 光流可能跟到机械臂/前景；若原环位能对应更多实际检测，优先保留它们。
            predicted_anchors = self._anchors
            self._anchors = previous_anchors
            previous_matches = self._associate(points)
            if len(previous_matches) > len(matches):
                matches = previous_matches
                position_continuity = True
            else:
                self._anchors = predicted_anchors
        if not matches:
            if len(points) == 0 and motion is not None:
                self._missed += 1
                self.status = 'tracking: no ring visible; camera motion maintained'
                return self._result(materials, [])
            if len(points) == 0 and self._uncertain_frames + 1 < min(self.lost_frames, self.ghost_frames):
                # 短暂漏检/曝光变化不等于丢失物理身份；仅保留参考，不输出预测坐标。
                self._uncertain_frames += 1
                self._missed += 1
                self.status = f'tracking: detection gap {self._uncertain_frames}; holding ring IDs'
                return self._result(materials, [])
            return self._uncertain(materials, points)
        self._uncertain_frames = 0
        self._bootstrap, self._bootstrap_count = None, 0
        # 共享平移修正补偿检测/光流的小误差，维持被遮挡环的位置预测。
        residuals = [points[index] - self._anchors[slot] for index, slot in matches]
        self._anchors += np.median(residuals, axis=0)
        self._missed += 1
        for index, slot in matches:
            self._anchors[slot] = points[index]
            self._missed[slot] = 0
        visible = sorted(slot + 1 for _, slot in matches)
        self.status = f'tracking: visible={visible}'
        if position_continuity:
            self.status += ' (position continuity)'
        return self._result(materials, matches)

    def get_visible_slots(self):
        return list(self._visible)

    def get_missing_slots(self):
        return [slot for slot in (1, 2, 3) if slot not in self._visible]
