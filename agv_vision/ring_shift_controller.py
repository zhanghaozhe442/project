"""环间粗移v1：基于已完成工位、现场标定及同request_id的终态反馈。"""

import math
import time

from agv_vision.ring_shift_protocol import WAIT_TAIL, RUNNING, DONE, REJECTED, FAILED, CANCELLED, STATE_NAMES


SHIFT_DEFAULTS = dict(process_3_to_1_dy_mm=0.0, storage_3_to_1_dx_mm=0.0,
                      shift_ratio=0.7, shift_time_ds=0, shift_equal_spacing_confirmed=False)
SEARCH_ARGUMENTS = tuple(SHIFT_DEFAULTS)


def add_arguments(parser):
    parser.add_argument('--process-3-to-1-dy-mm', type=float, default=0., help='实测粗加工3→1的场地Y位移；0=未配置')
    parser.add_argument('--storage-3-to-1-dx-mm', type=float, default=0., help='实测暂存3→1的场地X位移；0=未配置')
    parser.add_argument('--shift-ratio', type=float, default=.7)
    parser.add_argument('--shift-time-ds', type=int, default=0, help='3↔1粗移期望时长，0=使用固件默认速度')
    parser.add_argument('--shift-equal-spacing-confirmed', action='store_true', help='已实测确认等距，允许相邻工位按半距粗移')
    return parser


class RingShiftController:
    def __init__(self, zone=3, full_displacement_mm=0., ratio=.7, time_ds=0, equal_spacing=False):
        if (zone not in (3, 4) or not math.isfinite(full_displacement_mm)
                or not math.isfinite(ratio) or not 0 < ratio <= 1
                or type(time_ds) is not int or not 0 <= time_ds <= 255):
            raise ValueError('invalid ring shift calibration/ratio/time/zone')
        self.zone, self.full_displacement_mm = zone, float(full_displacement_mm)
        self.ratio, self.time_ds, self.equal_spacing = float(ratio), time_ds, bool(equal_spacing)
        self.reference_ring = None
        self.pending = None
        self.completed = False
        self.state, self.reason = 'IDLE', ''
        self._request_id = None
        self._session = None
        self._attempted = None

    @classmethod
    def from_args(cls, args, zone=3):
        key = 'process_3_to_1_dy_mm' if zone == 3 else 'storage_3_to_1_dx_mm'
        return cls(zone, getattr(args, key, 0.), getattr(args, 'shift_ratio', .7),
                   getattr(args, 'shift_time_ds', 0), getattr(args, 'shift_equal_spacing_confirmed', False))

    def record_completion(self, ring):
        if self.pending is None and self.state not in ('ERROR', 'RECOVERY') and ring in (1, 2, 3):
            self.reference_ring = ring
            self._attempted = None

    def reset(self):
        if self.pending is not None or self._request_id is not None:
            self.state, self.reason = 'RECOVERY', 'ring shift reset: confirm stopped/cancelled before manual recovery'
            return
        self.reference_ring = None
        self.state, self.reason = 'IDLE', ''
        self._attempted = None

    def _error(self, reason, recovery=False):
        self.state = 'RECOVERY' if recovery else 'ERROR'
        self.reason = reason
        return True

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
        if self.state in ('ERROR', 'RECOVERY'):
            return True
        if self._request_id is not None and (not protocol.is_connected or protocol.ring_shift_session != self._session):
            return self._error('ring shift link changed; manual recovery required; do not replay', True)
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
                    protocol.is_crane_done = False
                    return True
                elif status.state in (REJECTED, FAILED, CANCELLED):
                    return self._error(f'RING_SHIFT request={self._request_id} {STATE_NAMES[status.state]} reason={status.reason}',
                                       status.state == CANCELLED)
            due = pending['last_send'] + .5
            if not pending['ack'] and now >= due:
                if pending['retries'] >= 2:
                    return self._error('RING_SHIFT no ACK after two same-request retries; manual recovery required')
                protocol.ring_shift(*pending['payload'])
                pending['retries'] += 1
                pending['last_send'] = now
            elif pending['ack'] and now >= pending['deadline'] and now >= due:
                if pending['queries'] >= 2:
                    return self._error('RING_SHIFT terminal status missing; stopped/error wait, never assume DONE')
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
                return self._error('cannot release matching RING_SHIFT DONE')
            self._request_id = None
            self.state, self.reason = 'IDLE', 'fresh target reacquired; resume visual fine alignment'
            return False
        if target in visible_mm:
            return False
        if not allow_search:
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
            self.reason = 'coarse shift already attempted; parked until target visible or manual recovery'
            return True
        fraction = (source - target) / 2.
        if abs(fraction) != 1 and not self.equal_spacing:
            self.reason = 'adjacent shift requires measured equal spacing confirmation; parked'
            return True
        distance = round(self.full_displacement_mm * self.ratio * fraction)
        if not 1 <= abs(distance) <= 600:
            return self._error('calibrated shift rounds to zero or exceeds 600mm; do not split commands')
        if not protocol.is_connected:
            return self._error('ring shift requires connected session and manual recovery', True)
        duration = max(1, round(self.time_ds * abs(fraction))) if self.time_ds else 0
        dx, dy = (0, distance) if self.zone == 3 else (distance, 0)
        request_id = protocol.allocate_ring_shift_id()
        self._request_id = request_id
        self._session = protocol.ring_shift_session
        self._attempted = key
        speed = min(100., abs(distance) / (duration * .1)) if duration else 80.
        self.pending = dict(payload=(dx, dy, duration, request_id), ack=False, retries=0, queries=0,
                            last_send=now, deadline=now + 5. + max(3., abs(distance) / speed + 2.) + 1.)
        if not protocol.ring_shift(dx, dy, duration, request_id):
            return self._error('RING_SHIFT send uncertain; manual recovery required', True)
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
