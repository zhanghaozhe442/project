#!/usr/bin/env python3
"""
检测数据滤波器 - 平滑圆环/物料检测抖动

使用指数移动平均 (EMA) 滤波器对检测坐标进行平滑,
减少视觉检测帧间抖动对STM32微调的影响。

EMA公式:
  output = alpha * input + (1 - alpha) * prev_output

  alpha=1.0: 无滤波 (直通)
  alpha=0.3: 中度平滑 (推荐圆环)
  alpha=0.5: 轻度平滑 (推荐物料)
"""

import math


class EmaFilter:
    """单通道指数移动平均滤波器"""

    def __init__(self, alpha=0.3):
        """
        :param alpha: 平滑系数 (0~1), 越大越灵敏、越小越平滑
        """
        self.alpha = max(0.0, min(1.0, alpha))
        self._value = None
        self._initialized = False

    def update(self, value):
        """
        输入新值, 返回滤波后的值

        :param value: 新测量值
        :return: 滤波后的值
        """
        if not self._initialized or self._value is None:
            self._value = value
            self._initialized = True
            return value

        self._value = self.alpha * value + (1.0 - self.alpha) * self._value
        return self._value

    def reset(self):
        """重置滤波器状态"""
        self._value = None
        self._initialized = False

    @property
    def value(self):
        """当前滤波值 (只读)"""
        return self._value


class EmaFilterAngle:
    """角度专用EMA滤波器 - 处理角度环绕问题 (正负180度跳变)"""

    def __init__(self, alpha=0.4):
        self.alpha = max(0.0, min(1.0, alpha))
        self._value = None
        self._initialized = False

    def update(self, angle_deg):
        """
        输入新角度值(度), 返回滤波后的角度

        处理环绕: 如果新值与旧值差超过180度, 调整后再滤波
        """
        if not self._initialized or self._value is None:
            self._value = angle_deg
            self._initialized = True
            return angle_deg

        # 计算差值并处理环绕
        diff = angle_deg - self._value
        if diff > 180.0:
            diff -= 360.0
        elif diff < -180.0:
            diff += 360.0

        self._value += self.alpha * diff

        # 归一化到 [-180, 180]
        while self._value > 180.0:
            self._value -= 360.0
        while self._value < -180.0:
            self._value += 360.0

        return self._value

    def reset(self):
        self._value = None
        self._initialized = False

    @property
    def value(self):
        return self._value


class DetectionFilter:
    """检测数据多通道滤波器

    对 (x, y, z) 或 (x, y) 等坐标分别做EMA滤波,
    可选角度通道做环绕感知滤波。
    """

    def __init__(self, alpha=0.3, alpha_angle=0.4):
        """
        :param alpha: 坐标通道平滑系数
        :param alpha_angle: 角度通道平滑系数
        """
        self.filters = {}
        self.alpha = alpha
        self.alpha_angle = alpha_angle

    def update(self, name, values):
        """
        更新一组坐标值

        :param name: 滤波器名称 (如 'ring' / 'material')
        :param values: dict, 如 {'x': 10.0, 'y': -5.0, 'z': 300.0}
                       或 {'x': 10.0, 'y': -5.0, 'yaw': 2.5}
        :return: dict, 滤波后的值
        """
        if name not in self.filters:
            self.filters[name] = {}

        result = {}
        for key, val in values.items():
            fkey = f'{name}_{key}'
            if fkey not in self.filters:
                if key in ('yaw', 'yaw_angle', 'angle'):
                    self.filters[fkey] = EmaFilterAngle(self.alpha_angle)
                else:
                    self.filters[fkey] = EmaFilter(self.alpha)
            result[key] = self.filters[fkey].update(val)

        return result

    def reset(self, name=None):
        """
        重置滤波器

        :param name: 指定名称重置, None则重置全部
        """
        if name is None:
            self.filters.clear()
        else:
            keys_to_remove = [k for k in self.filters if k.startswith(f'{name}_')]
            for k in keys_to_remove:
                self.filters[k].reset()
                del self.filters[k]
