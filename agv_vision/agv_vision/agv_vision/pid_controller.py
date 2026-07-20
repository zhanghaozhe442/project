#!/usr/bin/env python3
"""
PID 控制器 - 用于视觉伺服微调

双级PID: 远距离用激进参数快速逼近，近距离用柔和参数精准对位
"""


class PIDController:
    """双级PID位置控制器"""

    def __init__(self, config=None):
        """
        :param config: 配置字典
            pid_far: 远距离PID参数 {kp, ki, kd}
            pid_near: 近距离PID参数 {kp, ki, kd}
            switch_distance: 远近切换距离(像素)
            output_max: 输出限幅
            dead_zone: 死区(像素)
            arrive_threshold: 到位判定距离(像素)
            arrive_confirm_frames: 到位确认帧数
        """
        cfg = config or {}

        # 远距离PID (距离 >= switch_distance)
        far = cfg.get('pid_far', {})
        self.far_kp = far.get('kp', 16.0)
        self.far_ki = far.get('ki', 0.001)
        self.far_kd = far.get('kd', 5.0)

        # 近距离PID (距离 < switch_distance)
        near = cfg.get('pid_near', {})
        self.near_kp = near.get('kp', 10.0)
        self.near_ki = near.get('ki', 0.0001)
        self.near_kd = near.get('kd', 5.0)

        # 切换与控制参数
        self.switch_distance = cfg.get('switch_distance', 20.0)
        self.output_max = cfg.get('output_max', 2000.0)
        self.dead_zone = cfg.get('dead_zone', 1.5)
        self.arrive_threshold = cfg.get('arrive_threshold', 1.2)
        self.arrive_confirm_frames = cfg.get('arrive_confirm_frames', 20)

        # 积分项与上次误差
        self._integral_x = 0.0
        self._integral_y = 0.0
        self._prev_error_x = 0.0
        self._prev_error_y = 0.0

        # 到位计数
        self._arrive_count = 0

    def reset(self):
        """重置PID状态"""
        self._integral_x = 0.0
        self._integral_y = 0.0
        self._prev_error_x = 0.0
        self._prev_error_y = 0.0
        self._arrive_count = 0

    def compute(self, offset_x, offset_y):
        """
        计算PID输出

        :param offset_x: X方向偏移(像素)
        :param offset_y: Y方向偏移(像素)
        :return: (output_x, output_y, arrived: bool)
        """
        import math

        distance = math.sqrt(offset_x ** 2 + offset_y ** 2)

        # 到位判定
        if distance < self.arrive_threshold:
            self._arrive_count += 1
            if self._arrive_count >= self.arrive_confirm_frames:
                return 0.0, 0.0, True
        else:
            self._arrive_count = 0

        # 死区处理
        if distance < self.dead_zone:
            return 0.0, 0.0, False

        # 选择PID参数
        if distance >= self.switch_distance:
            kp, ki, kd = self.far_kp, self.far_ki, self.far_kd
        else:
            kp, ki, kd = self.near_kp, self.near_ki, self.near_kd

        # X轴 PID
        error_x = offset_x
        self._integral_x += error_x
        # 积分限幅 (anti-windup)
        self._integral_x = max(-1000, min(1000, self._integral_x))
        derivative_x = error_x - self._prev_error_x
        output_x = kp * error_x + ki * self._integral_x + kd * derivative_x
        self._prev_error_x = error_x

        # Y轴 PID
        error_y = offset_y
        self._integral_y += error_y
        self._integral_y = max(-1000, min(1000, self._integral_y))
        derivative_y = error_y - self._prev_error_y
        output_y = kp * error_y + ki * self._integral_y + kd * derivative_y
        self._prev_error_y = error_y

        # 输出限幅
        output_x = max(-self.output_max, min(self.output_max, output_x))
        output_y = max(-self.output_max, min(self.output_max, output_y))

        # 按距离比例分解为X/Y分量 (保持方向一致)
        if distance > 0.01:
            ratio_x = abs(offset_x) / distance
            ratio_y = abs(offset_y) / distance
            # 保留方向符号
            sign_x = 1 if offset_x >= 0 else -1
            sign_y = 1 if offset_y >= 0 else -1
            output_x = sign_x * abs(output_x) * ratio_x
            output_y = sign_y * abs(output_y) * ratio_y

        return output_x, output_y, False

    @property
    def is_arrived(self):
        return self._arrive_count >= self.arrive_confirm_frames
