"""环间粗移v1：独立0x23请求/0x24状态，不复用0x39/0x43完成信号。"""

from collections import deque
from dataclasses import dataclass
import math
import json
import struct
from threading import Lock


WAIT_TAIL, RUNNING, DONE, REJECTED, FAILED, CANCELLED = range(1, 7)
STATE_NAMES = {1: 'WAIT_TAIL', 2: 'RUNNING', 3: 'DONE', 4: 'REJECTED', 5: 'FAILED', 6: 'CANCELLED'}


def encode_ring_shift(dx_mm, dy_mm, time_ds, request_id):
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
           for v in (dx_mm, dy_mm)):
        raise ValueError('ring shift displacement must be finite')
    dx, dy = round(dx_mm), round(dy_mm)
    if not all(-32768 <= value <= 32767 for value in (dx, dy)):
        raise ValueError('ring shift displacement exceeds int16')
    if type(time_ds) is not int or not 0 <= time_ds <= 255:
        raise ValueError('ring shift time_ds must be uint8')
    if type(request_id) is not int or not 1 <= request_id <= 255:
        raise ValueError('ring shift request_id must be 1..255')
    if (dx == 0) == (dy == 0) or math.hypot(dx, dy) > 600:
        raise ValueError('ring shift requires one nonzero field axis and at most 600mm')
    body = bytes([0x23]) + struct.pack('<hhBB', dx, dy, time_ds, request_id)
    checksum = 0
    for value in body:
        checksum ^= value
    return bytes([0x39]) + body + bytes([checksum, 0xff])


@dataclass(frozen=True)
class RingShiftStatus:
    request_id: int
    state: int
    reason: int
    zone: int

    def __post_init__(self):
        if (any(type(value) is not int for value in (self.request_id, self.state, self.reason, self.zone))
                or not 1 <= self.request_id <= 255 or self.state not in STATE_NAMES
                or self.zone not in (3, 4) or not 0 <= self.reason <= 10
                or (self.state <= DONE and self.reason != 0)
                or (self.state >= REJECTED and self.reason == 0)):
            raise ValueError('invalid RING_SHIFT_STATUS fields')


def decode_ring_shift_status(frame):
    raw = bytes(frame)
    if len(raw) != 10 or raw[:2] != b'\x39\x24' or raw[-1] != 0xff or raw[6:8] != b'\0\0':
        raise ValueError('invalid RING_SHIFT_STATUS frame')
    checksum = 0
    for value in raw[1:8]:
        checksum ^= value
    if checksum != raw[8]:
        raise ValueError('invalid RING_SHIFT_STATUS checksum')
    return RingShiftStatus(*raw[2:6])


class RingShiftChannel:
    def __init__(self):
        self.lock = Lock()
        self.sequence = 0
        self.session = 0
        self.pending = None
        self.last_terminal = None
        self.events = deque(maxlen=32)
        self.block_visual = False
        self.recovery_required = False
        self.done_stamp_ns = 0

    def allocate(self):
        with self.lock:
            self.sequence = self.sequence % 255 + 1
            return self.sequence

    def begin(self, packet):
        params = struct.unpack('<hhBB', packet[2:8])
        with self.lock:
            if self.pending is not None and self.pending != params:
                raise RuntimeError('another ring shift is pending, or request payload changed')
            if self.pending is None and self.last_terminal is not None and self.last_terminal[0][3] == params[3]:
                raise RuntimeError('cannot replay a terminal ring shift request')
            self.pending = params
            self.block_visual = True

    def push(self, status, stamp_ns=0):
        with self.lock:
            if self.pending is None or status.request_id != self.pending[3]:
                return False
            zone = 3 if self.pending[0] == 0 else 4
            if status.zone != zone:
                return False
            self.events.append(status)
            if status.state >= DONE:
                self.last_terminal = (self.pending, status)
                self.pending = None
                if status.state == DONE:
                    self.done_stamp_ns = stamp_ns
                else:
                    # 任何拒绝/失败/取消都不锁死视觉坐标流。
                    self.block_visual = False
            return True

    def pop(self):
        with self.lock:
            events = list(self.events)
            self.events.clear()
            return events

    def link_changed(self):
        with self.lock:
            self.session += 1
            self.pending = None
            self.last_terminal = None
            self.events.clear()
            self.block_visual = False
            self.recovery_required = False

    def release(self, request_id):
        with self.lock:
            if (not self.recovery_required and self.last_terminal is not None
                    and self.last_terminal[1].request_id == request_id
                    and self.last_terminal[1].state == DONE):
                self.block_visual = False
                return True
            return False

    def recover(self):
        """仅供操作员确认底盘已停车且旧请求已取消后调用，不自动调用。"""
        with self.lock:
            self.pending = self.last_terminal = None
            self.events.clear()
            self.block_visual = self.recovery_required = False
            self.session += 1


class RingShiftProtocolMixin:
    def init_ring_shift(self):
        self.ring_shift_channel = RingShiftChannel()

    def allocate_ring_shift_id(self):
        return self.ring_shift_channel.allocate()

    def pop_ring_shift_statuses(self):
        return self.ring_shift_channel.pop()

    def release_ring_shift(self, request_id):
        return self.ring_shift_channel.release(request_id)

    def abort_ring_shift(self):
        self.ring_shift_channel.recover()
        return True

    @property
    def ring_shift_session(self):
        return self.ring_shift_channel.session


class RingShiftBridgeMixin(RingShiftProtocolMixin):
    def ring_shift(self, dx_mm, dy_mm, time_ds, request_id):
        packet = encode_ring_shift(dx_mm, dy_mm, time_ds, request_id)
        self.ring_shift_channel.begin(packet)
        dx, dy, duration, sequence = struct.unpack('<hhBB', packet[2:8])
        return self._send(f'RING_SHIFT {dx} {dy} {duration} {sequence}')

    def release_ring_shift(self, request_id):
        channel = self.ring_shift_channel
        terminal = channel.last_terminal
        if terminal is None or terminal[1].request_id != request_id or terminal[1].state != DONE:
            return False
        if not self._send(f'RING_SHIFT_RESUME {request_id}'):
            return False
        return channel.release(request_id)

    def ring_shift_status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            status = RingShiftStatus(**{key: data[key] for key in ('request_id', 'state', 'reason', 'zone')})
            stamp = int(data.get('stamp_ns', 0))
        except (ValueError, KeyError, TypeError):
            return False
        return self.ring_shift_channel.push(status, stamp_ns=stamp)

    def recover_ring_shift(self):
        if self._send('RING_SHIFT_RECOVER'):
            self.ring_shift_channel.recover()
            return True
        return False

    def abort_ring_shift(self):
        self._send('RING_SHIFT_RECOVER')
        self.ring_shift_channel.recover()
        return True
