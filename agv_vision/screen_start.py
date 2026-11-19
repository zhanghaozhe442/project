"""屏幕启动事件：STM32 USART3 → NX，45 FF FF 45。"""

SCREEN_START_DEFAULTS = dict(require_screen_start=True)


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
