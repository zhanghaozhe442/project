"""环间粗移v1：基于已完成工位、现场标定及同request_id的终态反馈。"""

import math
import time

from agv_vision.ring_shift_protocol import WAIT_TAIL, RUNNING, DONE, REJECTED, FAILED, CANCELLED, STATE_NAMES
from agv_vision.runtime_config import get_section


SHIFT_DEFAULTS = get_section('ring_shift')
SEARCH_ARGUMENTS = tuple(SHIFT_DEFAULTS)


def add_arguments(parser):
    d = SHIFT_DEFAULTS
    parser.add_argument('--process-3-to-1-dy-mm', type=float, default=float(d['process_3_to_1_dy_mm']), help='实测粗加工3→1的场地Y位移；0=未配置')
    parser.add_argument('--storage-3-to-1-dx-mm', type=float, default=float(d['storage_3_to_1_dx_mm']), help='实测暂存3→1的场地X位移；0=未配置')
    parser.add_argument('--shift-ratio', type=float, default=float(d['shift_ratio']))
    parser.add_argument('--shift-time-ds', type=int, default=int(d['shift_time_ds']), help='3↔1粗移期望时长，0=按shift_speed_mm_s或固件默认速度')
    parser.add_argument('--shift-speed-mm-s', type=float, default=float(d['shift_speed_mm_s']), help='0x23粗移期望速度(mm/s)，time_ds=0时换算为time_ds')
    parser.add_argument('--shift-equal-spacing-confirmed', action='store_true', default=bool(d['shift_equal_spacing_confirmed']), help='已实测确认等距，允许相邻工位按半距粗移')
    parser.add_argument('--shift-missing-frames', type=int, default=int(d['shift_missing_frames']),
                        help='目标环连续缺失帧数达到该值才允许发0x23（消抖）')
    parser.add_argument('--shift-missing-sec', type=float, default=float(d['shift_missing_sec']),
                        help='目标环连续缺失时长达到该秒数才允许发0x23（缓冲）')
    return parser


class RingShiftController:
    def __init__(self, zone=3, full_displacement_mm=0., ratio=.7, time_ds=0, equal_spacing=False,
                 missing_frames=0, missing_sec=0., speed_mm_s=0.):
        if (zone not in (3, 4) or not math.isfinite(full_displacement_mm)
                or not math.isfinite(ratio) or not 0 < ratio <= 1
                or type(time_ds) is not int or not 0 <= time_ds <= 255
                or int(missing_frames) < 0 or not math.isfinite(missing_sec) or missing_sec < 0
                or not math.isfinite(speed_mm_s) or speed_mm_s < 0):
            raise ValueError('invalid ring shift calibration/ratio/time/zone/debounce')
        self.zone, self.full_displacement_mm = zone, float(full_displacement_mm)
        self.ratio, self.time_ds, self.equal_spacing = float(ratio), time_ds, bool(equal_spacing)
        self.speed_mm_s = float(speed_mm_s)
        # 消抖/缓冲：目标需连续缺失N帧且持续T秒才发0x23，给换目标后的环号重新确认留时间。
        self.missing_frames, self.missing_sec = int(missing_frames), float(missing_sec)
        self._missing_key = None
        self._missing_count = 0
        self._missing_since = None
        self.reference_ring = None
        self.pending = None
        self.completed = False
        self.state, self.reason = 'IDLE', ''
        self._request_id = None
        self._session = None
        self._attempted = None

    @classmethod
    def from_args(cls, args, zone=3):
        d = SHIFT_DEFAULTS
        key = 'process_3_to_1_dy_mm' if zone == 3 else 'storage_3_to_1_dx_mm'
        return cls(zone, getattr(args, key, float(d[key])),
                   getattr(args, 'shift_ratio', float(d['shift_ratio'])),
                   getattr(args, 'shift_time_ds', int(d['shift_time_ds'])),
                   getattr(args, 'shift_equal_spacing_confirmed', bool(d['shift_equal_spacing_confirmed'])),
                   getattr(args, 'shift_missing_frames', int(d['shift_missing_frames'])),
                   getattr(args, 'shift_missing_sec', float(d['shift_missing_sec'])),
                   getattr(args, 'shift_speed_mm_s', float(d['shift_speed_mm_s'])))

    def _reset_missing(self):
        self._missing_key = None
        self._missing_count = 0
        self._missing_since = None

    def record_completion(self, ring):
        if self.pending is None and self.state not in ('ERROR', 'RECOVERY') and ring in (1, 2, 3):
            self.reference_ring = ring
            self._attempted = None
            self._reset_missing()
            if self.state in ('REJECTED', 'FAILED', 'CANCELLED'):
                self.state, self.reason = 'IDLE', 'current action completed; waiting next target'

    def reset(self):
        self.pending = None
        self._request_id = self._session = None
        self.reference_ring = None
        self.state, self.reason = 'IDLE', ''
        self._attempted = None
        self._reset_missing()

    def _abandon(self, protocol, reason, state='IDLE'):
        abort = getattr(protocol, 'abort_ring_shift', None)
        if callable(abort):
            abort()
        else:
            protocol.ring_shift_channel.recover()
        self.pending = None
        self._request_id = self._session = None
        self._reset_missing()
        self.state = state
        self.reason = reason
        return False

    def manual_recovery(self, protocol):
        recover = getattr(protocol, 'recover_ring_shift', None)
        if recover is not None:
            if not recover():
                return False
        else:
            protocol.ring_shift_channel.recover()
        self.pending = None
        self._request_id = self._session = None
        self.reference_ring = None
        self._attempted = None
        self.state, self.reason = 'IDLE', 'operator confirmed stopped/cancelled; waiting new visual target'
        return True

    def update(self, target, visible_mm, protocol, *, allow_search=True, now=None, frame_stamp_ns=None):
        now = time.monotonic() if now is None else now
        self.completed = False
        if self._request_id is not None and (not protocol.is_connected or protocol.ring_shift_session != self._session):
            return self._abandon(protocol, 'ring shift link changed; cleared without blocking')
        if self.pending is not None:
            pending = self.pending
            for status in protocol.pop_ring_shift_statuses():
                if status.request_id != self._request_id or status.zone != self.zone:
                    continue
                if status.state in (WAIT_TAIL, RUNNING):
                    pending['ack'] = True
                    if self.state != 'RUNNING' or status.state == RUNNING:
                        self.state = STATE_NAMES[status.state]
                    self.reason = f'RING_SHIFT request={self._request_id} {self.state}; no visual commands'
                elif status.state == DONE:
                    self.pending = None
                    self.completed = True
                    self.state, self.reason = 'REACQUIRE', 'RING_SHIFT DONE: discard old frames and reacquire target'
                    return True
                elif status.state in (REJECTED, FAILED, CANCELLED):
                    return self._abandon(
                        protocol,
                        f'RING_SHIFT request={status.request_id} {STATE_NAMES[status.state]} '
                        f'reason={status.reason}; resume visual',
                        state=STATE_NAMES[status.state])
            due = pending['last_send'] + .5
            if not pending['ack'] and now >= due:
                if pending['retries'] >= 2:
                    return self._abandon(protocol, 'RING_SHIFT no ACK after two retries; cleared, resume visual')
                protocol.ring_shift(*pending['payload'])
                pending['retries'] += 1
                pending['last_send'] = now
            elif pending['ack'] and now >= pending['deadline'] and now >= due:
                if pending['queries'] >= 2:
                    return self._abandon(protocol, 'RING_SHIFT terminal status missing; cleared, resume visual')
                protocol.ring_shift(*pending['payload'])
                pending['queries'] += 1
                pending['last_send'] = now
            return True
        if self.state == 'REACQUIRE':
            cutoff = protocol.ring_shift_channel.done_stamp_ns
            if cutoff and (frame_stamp_ns is None or frame_stamp_ns <= cutoff):
                self.reason = 'RING_SHIFT DONE: waiting image captured after DONE'
                return True
            if target not in visible_mm:
                self.reason = 'RING_SHIFT DONE: target still invisible; parked, no additional displacement'
                return True
            if not protocol.release_ring_shift(self._request_id):
                return self._abandon(protocol, 'RING_SHIFT release failed; cleared, resume visual')
            self._request_id = None
            self.state, self.reason = 'IDLE', 'fresh target reacquired; resume visual fine alignment'
            return False
        if target in visible_mm:
            self._reset_missing()
            return False
        if not allow_search:
            self._reset_missing()
            return False
        if self.full_displacement_mm == 0:
            self.state, self.reason = 'WAIT_CONFIG', f'zone={self.zone}: measured 3→1 displacement is unset; parked'
            return True
        source = self.reference_ring
        if source not in (1, 2, 3) or target not in (1, 2, 3) or source == target:
            self.reason = 'target invisible; no completed/aligned reference workstation; parked'
            return True
        key = (source, target)
        if self._attempted == key:
            self.reason = 'coarse shift already attempted; parked until target visible'
            return True
        # 消抖+缓冲：换目标后环号身份需重新确认，未连续缺失足够帧数和时长前不发0x23。
        if self._missing_key != key:
            self._missing_key, self._missing_count, self._missing_since = key, 0, now
        self._missing_count += 1
        waited = now - self._missing_since
        if self._missing_count < self.missing_frames or waited < self.missing_sec:
            self.reason = (f'ring{target} not confirmed visible; debounce '
                           f'{self._missing_count}/{self.missing_frames} frames '
                           f'{waited:.1f}/{self.missing_sec:.1f}s before RING_SHIFT')
            return False
        fraction = (source - target) / 2.
        if abs(fraction) != 1 and not self.equal_spacing:
            self.reason = 'adjacent shift requires measured equal spacing confirmation; parked'
            return True
        distance = round(self.full_displacement_mm * self.ratio * fraction)
        if not 1 <= abs(distance) <= 600:
            self._attempted = key
            return self._abandon(protocol, 'calibrated shift rounds to zero or exceeds 600mm; skipped')
        if not protocol.is_connected:
            return False
        if self.time_ds:
            duration = max(1, round(self.time_ds * abs(fraction)))
        elif self.speed_mm_s > 0:
            duration = max(1, min(255, round(abs(distance) / self.speed_mm_s * 10.)))
        else:
            duration = 0
        dx, dy = (0, distance) if self.zone == 3 else (distance, 0)
        request_id = protocol.allocate_ring_shift_id()
        self._request_id = request_id
        self._session = protocol.ring_shift_session
        self._attempted = key
        speed = min(100., abs(distance) / (duration * .1)) if duration else 80.
        self.pending = dict(payload=(dx, dy, duration, request_id), ack=False, retries=0, queries=0,
                            last_send=now, deadline=now + 5. + max(3., abs(distance) / speed + 2.) + 1.)
        if not protocol.ring_shift(dx, dy, duration, request_id):
            return self._abandon(protocol, 'RING_SHIFT send failed; cleared, resume visual')
        self.state = 'WAIT_ACK'
        self.reason = (f'RING_SHIFT zone={self.zone} ring={source}→{target} fieldXY=({dx},{dy}) '
                       f'time={duration} request={request_id}; waiting 0x24')
        return True


def gate_visual(flow, target, visible, protocol, waiting=False):
    controller = getattr(flow, 'view_search', None)
    if controller is None:
        return False
    blocked = controller.update(target, visible, protocol, allow_search=not waiting,
                                frame_stamp_ns=getattr(flow, 'frame_stamp_ns', None))
    if blocked:
        flow.last_mm = None
        flow._dz_count = 0
        flow._reason = controller.reason
        if hasattr(flow, 'reason'):
            flow.reason = controller.reason
        if hasattr(flow, 'xyz'):
            flow.xyz = flow.point = None
    if controller.completed:
        identity = getattr(flow, 'identity', None)
        if identity is not None:
            identity.reset()
        elif getattr(flow, 'slot_tracker', None) is not None:
            flow.slot_tracker.reset()
        flow._slot_labels, flow._slot_px = [], {}
        flow.yaw_filter.reset()
    return blocked
