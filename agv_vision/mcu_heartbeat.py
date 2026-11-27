"""MCU→NX 0x25周期状态接收；在线监测与可选的任务心跳门槛分别处理。"""

from dataclasses import dataclass
import json
import math
import struct
import time
from threading import Lock
from agv_vision.screen_start import ScreenStartGate


from agv_vision.runtime_config import get_section


INIT, READY, BUSY, FAULT = range(4)
STATE_NAMES = {INIT: 'INIT', READY: 'READY', BUSY: 'BUSY', FAULT: 'FAULT'}
HEARTBEAT_DEFAULTS = get_section(
    'startup_gate', ('require_mcu_heartbeat', 'mcu_heartbeat_timeout_sec', 'mcu_ready_confirm_count')
)


@dataclass(frozen=True)
class McuHeartbeat:
    version: int
    state: int
    boot_id: int
    sequence: int

    def __post_init__(self):
        if (any(type(v) is not int for v in (self.version,self.state,self.boot_id,self.sequence))
                or self.version != 1 or self.state not in STATE_NAMES
                or not 1 <= self.boot_id <= 65535 or not 0 <= self.sequence <= 65535):
            raise ValueError('invalid MCU heartbeat v1 fields')


def encode_heartbeat(boot_id, sequence, state=READY):
    value = McuHeartbeat(1,state,boot_id,sequence)
    body = bytes([0x25]) + struct.pack('<BBHH',value.version,value.state,value.boot_id,value.sequence)
    checksum = 0
    for byte in body:
        checksum ^= byte
    return b'\x39' + body + bytes([checksum,0xff])


def decode_heartbeat(frame):
    raw = bytes(frame)
    if len(raw) != 10 or raw[:2] != b'\x39\x25' or raw[-1] != 0xff:
        raise ValueError('invalid MCU heartbeat frame')
    checksum = 0
    for byte in raw[1:8]:
        checksum ^= byte
    if checksum != raw[8]:
        raise ValueError('invalid MCU heartbeat checksum')
    return McuHeartbeat(*struct.unpack('<BBHH',raw[2:8]))


class McuStatusMonitor:
    """持续记录0x25状态，不依赖屏幕开关或是否启用任务心跳门槛。"""

    def __init__(self, timeout=2.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('MCU status timeout must be positive')
        self.timeout = float(timeout)
        self.heartbeat = None
        self.epoch = self.last_seen = None
        self._lock = Lock()

    def observe(self, heartbeat, *, link_session=None, bridge_instance=None, now=None):
        now = time.monotonic() if now is None else now
        epoch = (bridge_instance, link_session, heartbeat.boot_id)
        with self._lock:
            if self.heartbeat is not None and epoch == self.epoch:
                delta = (heartbeat.sequence - self.heartbeat.sequence) & 0xffff
                if delta == 0 or delta > 32767:
                    return False
            self.heartbeat, self.epoch, self.last_seen = heartbeat, epoch, now
        return True

    def disconnect(self):
        with self._lock:
            self.heartbeat = self.epoch = self.last_seen = None

    def snapshot(self, *, connected=True, link_session=None, bridge_instance=None, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            heartbeat, epoch, last_seen = self.heartbeat, self.epoch, self.last_seen
        age = None if last_seen is None else max(0.0, now - last_seen)
        same_session = (epoch is not None
                        and (link_session is None or epoch[1] == link_session)
                        and (bridge_instance is None or epoch[0] == bridge_instance))
        online = bool(connected and same_session and age is not None and age < self.timeout)
        return dict(connected=bool(connected), online=online,
                    state=None if heartbeat is None else heartbeat.state,
                    state_name='UNKNOWN' if heartbeat is None else STATE_NAMES[heartbeat.state],
                    boot_id=None if heartbeat is None else heartbeat.boot_id,
                    sequence=None if heartbeat is None else heartbeat.sequence,
                    age_sec=age, ready=online and heartbeat.state == READY)


class McuStartupGate:
    def __init__(self, enabled=True, timeout=2., ready_required=3):
        if not math.isfinite(timeout) or timeout <= 0 or type(ready_required) is not int or ready_required < 1:
            raise ValueError('heartbeat timeout/count must be positive')
        self.enabled, self.timeout, self.ready_required = bool(enabled),float(timeout),ready_required
        self.started = False
        self.forced = False
        self.epoch = self.last_sequence = self.last_seen = self.last_state = None
        self.ready_count = 0
        self.error = None
        self.reason = 'waiting MCU READY heartbeat'

    def disconnect(self):
        if self.started:
            self.error = 'MCU serial disconnected; manual recovery/restart required'
        else:
            self.epoch = self.last_sequence = self.last_seen = self.last_state = None
            self.ready_count = 0
        self.reason = self.error or 'waiting serial and MCU READY heartbeat'

    def observe(self, heartbeat, *, link_session=None, bridge_instance=None, now=None):
        if self.forced:
            if self.started and self.epoch is not None and self.epoch[:2] != (bridge_instance, link_session):
                self.error = 'serial session changed; manual recovery/restart required'
                self.reason = self.error
            return False  # 本轮显式跳过心跳门槛；在线状态仍由McuStatusMonitor独立更新。
        now = time.monotonic() if now is None else now
        epoch = (bridge_instance,link_session,heartbeat.boot_id)
        if self.epoch is not None and self.epoch != epoch:
            if self.started:
                self.error = 'MCU/bridge restarted or serial session changed; manual recovery/restart required'
            self.ready_count = 0
            self.last_sequence = None
        self.epoch = epoch
        if self.last_sequence is not None:
            delta = (heartbeat.sequence - self.last_sequence) & 0xffff
            if delta == 0 or delta > 32767:
                return False # 重放/旧序号不刷新在线时刻，也不重复计票。
        if self.last_seen is not None and now - self.last_seen >= self.timeout:
            self.ready_count = 0
            if self.started:
                self.error = 'MCU heartbeat timed out; manual recovery/restart required'
        self.last_seen,self.last_sequence,self.last_state = now,heartbeat.sequence,heartbeat.state
        if self.started:
            if heartbeat.state not in (READY,BUSY):
                self.error = f'MCU entered {STATE_NAMES[heartbeat.state]}; task inhibited'
        elif heartbeat.state == READY:
            self.ready_count += 1
        else:
            self.ready_count = 0
        self.reason = self.error or f'MCU {STATE_NAMES[heartbeat.state]} READY={self.ready_count}/{self.ready_required}'
        return True

    def ready(self, now=None):
        if not self.enabled:
            return True
        if self.forced:
            return self.error is None
        now = time.monotonic() if now is None else now
        if self.last_seen is None or now - self.last_seen >= self.timeout:
            if self.started:
                self.error = 'MCU heartbeat timed out; manual recovery/restart required'
            else:
                self.ready_count = 0
            self.reason = self.error or 'waiting fresh MCU READY heartbeat'
            return False
        return self.error is None and self.last_state == READY and self.ready_count >= self.ready_required

    def try_start(self, now=None):
        if not self.enabled:
            self.started = True
            return True
        if self.started:
            return self.can_run(now)
        if not self.ready(now):
            return False
        self.started = True
        self.reason = 'MCU READY confirmed; task start released once'
        return True

    def can_run(self, now=None):
        if not self.enabled:
            return True
        if self.forced:
            return self.started and self.error is None
        now = time.monotonic() if now is None else now
        self.ready(now) # 运行中BUSY是正常心跳，仍必须检查超时。
        return (self.started and self.error is None and self.last_seen is not None
                and now - self.last_seen < self.timeout and self.last_state in (READY,BUSY))

    def force_start(self, *, bridge_instance, link_session):
        """仅放行尚未启动且无错误的本轮，不清除运行故障。"""
        if self.started or self.error is not None:
            return False
        self.forced = True
        self.epoch = (bridge_instance, link_session, None)
        self.reason = 'explicit ROS force start; heartbeat gate bypassed for this round'
        return True


class HeartbeatTaskMixin:
    def _init_mcu_heartbeat(self):
        self._screen_start_armed_ns = time.monotonic_ns()
        self.screen_start_gate = ScreenStartGate(self.get_parameter('require_screen_start').value)
        self.startup_gate = McuStartupGate(
            self.get_parameter('require_mcu_heartbeat').value,
            self.get_parameter('mcu_heartbeat_timeout_sec').value,
            self.get_parameter('mcu_ready_confirm_count').value)
        self.mcu_status_monitor = McuStatusMonitor(self.startup_gate.timeout)

    def _startup_wait_state(self):
        if self.screen_start_gate.enabled:
            return 'wait_screen_start'
        return 'wait_mcu_heartbeat' if self.startup_gate.enabled else 'idle'

    def _screen_start_callback(self, msg):
        try:
            data = json.loads(msg.data)
            received = data['received_monotonic_ns']
            instance, session = data['bridge_instance'], data['link_session']
            if (data.get('event') != 'screen_start' or type(received) is not int
                    or not self._screen_start_armed_ns <= received <= time.monotonic_ns()
                    or received <= getattr(self, '_last_screen_start_event_ns', -1)
                    or not isinstance(instance, str) or not instance
                    or type(session) is not int or session < 0):
                return
            self._last_screen_start_event_ns = received
            if data.get('source') == 'force':
                gate = self.startup_gate
                if not gate.force_start(bridge_instance=instance, link_session=session):
                    return
            self.screen_start_gate.observe(bridge_instance=instance, link_session=session)
        except (ValueError, KeyError, TypeError):
            return

    def _start_status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            stamp = data['received_monotonic_ns']
            if (not isinstance(data, dict) or type(stamp) is not int
                    or not 0 <= (time.monotonic_ns() - stamp) / 1e9 < 3.):
                return
            self._start_request_status = data
            self._start_status_received_at = stamp / 1e9
        except (ValueError, KeyError, TypeError):
            return

    def _mcu_heartbeat_callback(self, msg):
        try:
            data = json.loads(msg.data)
            heartbeat = McuHeartbeat(**{key:data[key] for key in ('version','state','boot_id','sequence')})
            int(data['received_ns'])  # 墙钟时间只用于日志；在线期限使用同一NX上的单调时钟。
            received_mono = int(data['received_monotonic_ns'])
            age = (time.monotonic_ns() - received_mono) / 1e9
            if not 0 <= age < self.startup_gate.timeout:
                return
            if received_mono <= getattr(self,'_last_heartbeat_event_ns',-1):
                return
            monitor = getattr(self, 'mcu_status_monitor', None)
            if monitor is None:
                self.mcu_status_monitor = monitor = McuStatusMonitor(self.startup_gate.timeout)
            if not monitor.observe(heartbeat, link_session=data.get('link_session'),
                                   bridge_instance=data.get('bridge_instance'), now=received_mono / 1e9):
                return
            self._last_heartbeat_event_ns = received_mono
            self.startup_gate.observe(heartbeat,link_session=data.get('link_session'),
                                     bridge_instance=data.get('bridge_instance'), now=received_mono / 1e9)
        except (ValueError,KeyError,TypeError):
            return

    def _await_mcu_startup(self):
        gates = [(getattr(self, 'screen_start_gate', None), 'wait_screen_start', 'screen_start_error'),
                 (getattr(self, 'startup_gate', None), 'wait_mcu_heartbeat', 'mcu_heartbeat_error')]
        gates = [(gate, wait, error) for gate, wait, error in gates if gate is not None and gate.enabled]
        if not gates:
            return False
        if not self.protocol.is_connected:
            for gate, _, _ in gates:
                # 单次按钮事件可能先于connected话题到达，不能在初始状态未知时丢掉它。
                if gate.started or isinstance(gate, McuStartupGate):
                    gate.disconnect()
            self._request_connection()
        for gate, _, error in gates:
            if gate.error is not None or (gate.started and not gate.can_run()):
                self.state = error
                self._publish_status(error + ': ' + gate.reason)
                return True
        if not all(gate.started for gate, _, _ in gates):
            for gate, wait, _ in gates:
                if not self.protocol.is_connected or not gate.ready():
                    self.state = wait
                    pending = getattr(self, '_start_request_status', {}).get('pending', False)
                    reason = 'start registered; waiting serial connection' if pending and wait == 'wait_screen_start' else gate.reason
                    self._publish_status(wait + ': ' + reason)
                    return True
            for gate, _, _ in gates:
                if not gate.try_start():
                    return True
            self.state = 'idle'
            self._car_reached = False
            self.protocol.is_crane_done = False
            if hasattr(self, '_manual_arrive_requested'):
                self._manual_arrive_requested = False
            self._consumed_frame = self._frame_number
            self.get_logger().info('启动条件已确认，放行一轮完整流程')
        return False
