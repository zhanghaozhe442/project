"""数字提供绝对身份；位置连续性仅帮助数字短暂不可读的环保持身份。"""

from itertools import combinations, permutations
import time

import numpy as np

from agv_vision.ring_slot_tracker import RingSlotTracker


class NumberedRingTracker(RingSlotTracker):
    def __init__(self, match_dist=90., confirm_frames=3, memory_frames=12,
                 min_confidence=0.92, memory_seconds=None, strict_revision=True):
        """strict_revision=False: 后台OCR慢(如NX)时，轨迹短暂丢失/重捕后仍接受该轨迹的识别结果。"""
        self.confirm_frames = int(confirm_frames)
        self.memory_frames = int(memory_frames)
        self.min_confidence = float(min_confidence)
        self.memory_seconds = memory_seconds
        self.strict_revision = bool(strict_revision)
        if min(self.confirm_frames, self.memory_frames) < 1:
            raise ValueError('环号确认帧数和记忆帧数必须为正数')
        super().__init__(match_dist=match_dist)

    def reset(self):
        super().reset()
        self._tracks = []
        self._epoch = getattr(self, '_epoch', 0) + 1
        self._next_token = 0
        self._spacing = None
        self._pending_frame = None
        self._motion_shape = None
        self.status = 'reading printed ring IDs (1/2/3)'

    @property
    def initialized(self):
        return any(track['id'] is not None for track in self._tracks)

    def _match_tracks(self, points):
        gate = self.match_dist
        if self._spacing is not None:
            gate = min(gate, self._spacing * 0.4)
        for count in range(min(len(points), len(self._tracks)), 0, -1):
            candidates = []
            for indices in combinations(range(len(points)), count):
                for tracks in permutations(range(len(self._tracks)), count):
                    errors = [np.linalg.norm(points[i] - self._tracks[t]['point'])
                              for i, t in zip(indices, tracks)]
                    if max(errors) <= gate:
                        candidates.append((float(np.dot(errors, errors)), list(zip(indices, tracks))))
            if candidates:
                candidates.sort(key=lambda candidate: candidate[0])
                if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.02 * gate ** 2:
                    return []
                return candidates[0][1]
        return []

    def _observe_identity(self, track, material, now):
        label, score = material.get('ring_id'), material.get('id_confidence', 0.)
        if material.get('id_conflict'):
            track['id'], track['candidate'], track['votes'] = None, None, 0
            track['unread'] = self.memory_frames + 1
            track['last_identity_time'] = float('-inf')
        elif label in (1, 2, 3) and np.isfinite(score) and score >= self.min_confidence:
            if track['id'] is not None and track['id'] != label:
                track['id'] = None
            track['votes'] = track['votes'] + 1 if track['candidate'] == label else 1
            track['candidate'], track['unread'] = label, 0
            track['last_identity_time'] = now
            if track['votes'] >= self.confirm_frames:
                track['id'] = label
        elif 'ring_id' in material:
            # 未收到新OCR结果的实时帧不打断连续确认；实际拒识才打断。
            track['candidate'], track['votes'] = None, 0

    def apply_identifications(self, records):
        """只更新连续轨迹的身份；后台返回的旧XY从不进入定位数据。"""
        tracks = {track['token']: track for track in self._tracks}
        now = time.monotonic()
        for record in records:
            track = tracks.get(record.get('_track_token'))
            sample = record.get('_identity_sample', -1)
            if track is None or sample <= track['last_sample']:
                continue
            if self.strict_revision and (track['missed'] or track['revision'] != record.get('_track_revision')):
                continue
            track['last_sample'] = sample
            self._observe_identity(track, record, now)
        known = [track for track in self._tracks if track['missed'] == 0 and track['id'] is not None]
        distances = [np.linalg.norm(a['point'] - b['point']) for a, b in combinations(known, 2)
                     if a['id'] != b['id']]
        if distances and min(distances) > 8:
            self._spacing = min(distances)

    def observed_results(self, materials):
        tracks = {track['token']: track for track in self._tracks if track['missed'] == 0}
        observed = [(material, tracks[material['_track_token']]) for material in materials
                    if material.get('_track_token') in tracks]
        repeated = {track['id'] for _, track in observed if track['id'] is not None
                    and sum(other['id'] == track['id'] for _, other in observed) > 1}
        output = []
        for material, track in observed:
            if track['id'] in repeated:
                track['id'], track['candidate'], track['votes'] = None, None, 0
            elif track['id'] is not None:
                output.append(dict(material, slot_id=track['id']))
        self._visible = sorted(item['slot_id'] for item in output)
        self.active = [dict(id=track['id'], x=float(track['point'][0]), y=float(track['point'][1]),
                            missed=track['missed']) for track in self._tracks if track['id'] is not None]
        self.status = f'absolute ring IDs: visible={self._visible}; verifying/unreadable={len(materials) - len(output)}'
        if repeated:
            self.status += '; conflicting duplicate digit'
        return output

    def update(self, materials, frame=None):
        materials = list(materials)
        if frame is None:
            self._pending_frame = None
            self._gray = None
            self._gray_shape = None
            self._motion_shape = None
        else:
            shape = frame.shape[:2]
            if self._motion_shape is not None and shape != self._motion_shape:
                self.reset()
            self._motion_shape = shape
        points = np.asarray([(m['cx'], m['cy']) for m in materials], float).reshape(-1, 2)
        if len(points) > 3 or not np.isfinite(points).all():
            self.reset()
            self.status = 'invalid ring detections'
            return []
        identified = [i for i, material in enumerate(materials)
                      if material.get('ring_id') in (1, 2, 3)
                      and material.get('id_confidence', 0.) >= self.min_confidence
                      and not material.get('id_conflict')]
        pairs = [(i, j) for i, j in combinations(identified, 2)
                 if materials[i]['ring_id'] != materials[j]['ring_id']]
        if pairs:
            spacing = min(np.linalg.norm(points[i] - points[j]) for i, j in pairs)
            if spacing > 8:
                self._spacing = spacing

        direct_matches = self._match_tracks(points) if (self._tracks and len(points)) else []
        need_motion = (bool(self._tracks)
                       and (len(points) == 0 or len(direct_matches) < min(len(points), len(self._tracks))))
        previous_points = [track['point'].copy() for track in self._tracks]
        if need_motion and frame is not None:
            if self._gray is None and self._pending_frame is not None:
                self._gray, self._gray_shape, _ = self._to_flow_gray(self._pending_frame)
            self._pending_frame = None
            motion = self._camera_motion(frame)
        else:
            motion = None
            if frame is not None:
                self._pending_frame = frame
                self._gray = None
                self._gray_shape = None

        for track in self._tracks:
            if motion is not None:
                track['point'] = motion[:, :2] @ track['point'] + motion[:, 2]
            track['missed'] += 1
            track['unread'] += 1

        if motion is not None and self._tracks and len(points):
            matches = self._match_tracks(points)
            if len(direct_matches) > len(matches):
                matches = direct_matches
                for track, point in zip(self._tracks, previous_points):
                    track['point'] = point
        else:
            matches = direct_matches
        matched = {index: self._tracks[track] for index, track in matches}
        now = time.monotonic()
        for index, material in enumerate(materials):
            track = matched.get(index)
            if track is None:
                self._next_token += 1
                track = dict(point=points[index], id=None, candidate=None, votes=0, missed=0, unread=0,
                             token=(self._epoch, self._next_token), revision=0, last_sample=-1,
                             last_identity_time=float('-inf'))
                self._tracks.append(track)
            elif track['missed'] > 1:
                track['revision'] += 1
                track['candidate'], track['votes'] = None, 0
            track['point'], track['missed'] = points[index].copy(), 0
            material['_track_token'], material['_track_revision'] = track['token'], track['revision']
            self._observe_identity(track, material, now)
            expired = (track['unread'] > self.memory_frames if self.memory_seconds is None
                       else now - track['last_identity_time'] > self.memory_seconds)
            if expired:
                track['id'] = None
                track['candidate'], track['votes'] = None, 0
        # 隐藏轨迹只保留极短时间用于关联，不作为检测结果输出。
        self._tracks = sorted(
            (track for track in self._tracks if track['missed'] <= self.memory_frames),
            key=lambda track: track['missed'])[:3]
        return self.observed_results(materials)
