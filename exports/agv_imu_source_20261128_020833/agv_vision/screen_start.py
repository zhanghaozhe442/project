"""屏幕启动事件：STM32 USART3 → NX，45 FF FF 45。"""

from agv_vision.runtime_config import get_section

SCREEN_START_DEFAULTS = get_section('startup_gate', ('require_screen_start',))


def manual_start_control(task, task_age, start_status, start_age):
    """Qt、浏览器和本地窗口共用：可提前登记，但不绕过串口连接。"""
    control = dict(enabled=False, pending=False, reason='等待最新任务状态')
    if task_age is None or task_age >= 3.:
        return control
    phase = str(task).split(':', 1)[0].strip()
    if phase != 'wait_screen_start':
        control['reason'] = ('任务已完成，请准备新一轮' if phase == 'all_done' else
                             '任务错误锁定，请先处理故障' if 'error' in phase else
                             '任务已启动或当前不可启动')
    elif not isinstance(start_status, dict) or start_age is None or start_age >= 3.:
        control['reason'] = '等待串口桥节点状态（不要求先插串口）'
    elif start_status.get('error'):
        control['reason'] = '串口桥启动已锁定，请先处理故障'
    elif start_status.get('pending'):
        control.update(pending=True, reason='启动已登记，等待串口连接')
    elif start_status.get('released') or start_status.get('started'):
        control.update(pending=True, reason='启动已放行，等待任务节点确认')
    elif start_status.get('can_request'):
        control.update(enabled=True, reason='点击开启本轮任务' if start_status.get('connected') else
                       '可登记启动，串口连接成功后执行')
    else:
        control['reason'] = '当前启动门槛不可用'
    return control


def screen_start_qos():
    # 任务节点可能仍在加载模型；保留最后一次按钮事件，按接收时间排除重启前旧事件。
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


class ScreenStartGate:
    def __init__(self, enabled=True):
        self.enabled = bool(enabled)
        self.started = False
        self.received = False
        self.epoch = None
        self.error = None
        self.reason = 'waiting screen START: 45 FF FF 45'

    def observe(self, *, bridge_instance, link_session):
        epoch = (bridge_instance, link_session)
        if self.started:
            if self.epoch != epoch:
                self.error = 'serial session changed; manual recovery/restart required'
                self.reason = self.error
            return False
        if self.error is not None:
            return False
        self.epoch = epoch
        self.received = True
        self.reason = 'screen START received'
        return True

    def disconnect(self):
        if self.started:
            self.error = 'serial disconnected; manual recovery/restart required'
        else:
            self.received = False
            self.epoch = None
        self.reason = self.error or 'waiting serial and screen START: 45 FF FF 45'

    def ready(self):
        return not self.enabled or (self.received and self.error is None)

    def try_start(self):
        if self.started:
            return self.can_run()
        if not self.ready():
            return False
        self.started = True
        self.reason = 'screen START released once'
        return True

    def can_run(self):
        return not self.enabled or (self.started and self.error is None)
