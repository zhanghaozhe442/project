"""IMU 解算位姿转发：0x66，int16 毫米坐标与 0.01 度航向。"""

import json
import math
import struct
import time


IMU_SERIAL_DEFAULTS = {
    'imu_forward_enabled': False,
    'imu_odom_topic': '/rcs_location/algorithm/imu/odom',
    'imu_ready_topic': '/rcs_location_algorithm/ready',
    'imu_odom_frame': 'odom',
    'imu_body_frame': 'base_link',
    'imu_send_rate_hz': 20.0,
    'imu_data_timeout_sec': 0.25,
}


def encode_imu_pose(x_mm, y_mm, yaw_cdeg):
    """编码6字节载荷，拒绝溢出，不截断或回绕坐标。"""
    for name, value, low, high in (
        ('x_mm', x_mm, -32768, 32767), ('y_mm', y_mm, -32768, 32767),
        ('yaw_cdeg', yaw_cdeg, -18000, 18000),
    ):
        if type(value) is not int or not low <= value <= high:
            raise ValueError(f'{name} must be an integer in {low}..{high}')
    return struct.pack('<hhh', x_mm, y_mm, yaw_cdeg)


def odometry_pose_fields(msg):
    """标准Odometry的m、四元数转换为线上单位，航向正向为逆时针。"""
    pose = msg.pose.pose
    q = pose.orientation
    values = (pose.position.x, pose.position.y, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('non-finite IMU pose')
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('invalid IMU orientation quaternion')
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    scaled = (pose.position.x * 1000, pose.position.y * 1000, math.degrees(yaw) * 100)
    if not all(math.isfinite(value) for value in scaled):
        raise ValueError('IMU pose exceeds wire range')
    fields = tuple(round(value) for value in scaled)
    encode_imu_pose(*fields)
    return fields


class ImuSerialMixin:
    """复用串口桥的唯一写入通道，不受作业启动开关影响。"""

    def _init_imu_forwarding(self):
        for name, default in IMU_SERIAL_DEFAULTS.items():
            self.declare_parameter(name, default)
        self._imu_enabled = self.get_parameter('imu_forward_enabled').value
        if not self._imu_enabled:
            return
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool, String
        from rclpy.qos import qos_profile_sensor_data
        from agv_vision.screen_start import screen_start_qos

        rate = self.get_parameter('imu_send_rate_hz').value
        self._imu_timeout = self.get_parameter('imu_data_timeout_sec').value
        if not math.isfinite(rate) or not 0 < rate <= 200:
            raise ValueError('imu_send_rate_hz must be in (0, 200]')
        if not math.isfinite(self._imu_timeout) or self._imu_timeout <= 0:
            raise ValueError('imu_data_timeout_sec must be positive')
        self._imu_odom_frame = self.get_parameter('imu_odom_frame').value
        self._imu_body_frame = self.get_parameter('imu_body_frame').value
        if not self._imu_odom_frame or not self._imu_body_frame:
            raise ValueError('IMU frames must not be empty')
        self._imu_ready = False
        self._imu_ready_at = float('-inf')
        self._imu_latest = None
        self._imu_last_stamp = -1
        self._imu_sent_stamp = -1
        self._imu_sent_count = 0
        self._imu_rearm_ns = self.get_clock().now().nanoseconds
        self._imu_next_connect = 0.0
        self._imu_reason = 'waiting IMU initialization'
        self.pub_imu_status = self.create_publisher(String, '/serial_bridge/imu_status', 10)
        self.sub_imu_ready = self.create_subscription(
            Bool, self.get_parameter('imu_ready_topic').value,
            self._imu_ready_callback, screen_start_qos())
        self.sub_imu_odom = self.create_subscription(
            Odometry, self.get_parameter('imu_odom_topic').value,
            self._imu_odom_callback, qos_profile_sensor_data)
        self.imu_timer = self.create_timer(1.0 / rate, self._imu_forward_tick)
        self.get_logger().info(f'IMU位姿0x66转发已开启，最大发送频率{rate:g}Hz')

    def _imu_ready_callback(self, msg):
        self._imu_ready = bool(msg.data)
        self._imu_ready_at = time.monotonic()
        if not self._imu_ready:
            self._imu_latest = None
            self._imu_rearm_ns = self.get_clock().now().nanoseconds
            self._imu_reason = 'waiting IMU initialization or recovery'

    def _imu_odom_callback(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if (stamp <= self._imu_last_stamp or stamp < self._imu_rearm_ns
                or not 0 <= age < self._imu_timeout):
            return
        self._imu_last_stamp = stamp
        try:
            if msg.header.frame_id != self._imu_odom_frame or msg.child_frame_id != self._imu_body_frame:
                raise ValueError('IMU odometry frame mismatch')
            fields = odometry_pose_fields(msg)
        except ValueError as error:
            self._imu_latest = None
            self._imu_reason = str(error)
            self.get_logger().warn('IMU位姿未转发: ' + str(error), throttle_duration_sec=5.0)
            return
        self._imu_latest = (stamp, time.monotonic(), fields)

    def _imu_status(self, reason, fields=None):
        from std_msgs.msg import String
        self._imu_reason = reason
        status = dict(enabled=True, connected=bool(self.stm32.is_connected),
                      ready=self._imu_ready, reason=reason, sent_count=self._imu_sent_count)
        if fields is not None:
            status.update(x_mm=fields[0], y_mm=fields[1], yaw_cdeg=fields[2])
        self.pub_imu_status.publish(String(data=json.dumps(status)))

    def _imu_forward_tick(self):
        now = time.monotonic()
        if not self.stm32.is_connected:
            if self.get_parameter('auto_connect').value and now >= self._imu_next_connect:
                self._imu_next_connect = now + 2.0
                self._connect()
            if not self.stm32.is_connected:
                self._imu_status('waiting MCU serial connection')
                return
        if not self._imu_ready or now - self._imu_ready_at >= self._imu_timeout:
            self._imu_status('waiting fresh IMU ready state')
            return
        sample = self._imu_latest
        if sample is None:
            self._imu_status(self._imu_reason)
            return
        stamp, received, fields = sample
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if now - received >= self._imu_timeout or not 0 <= age < self._imu_timeout:
            self._imu_status('IMU odometry timed out; transmission stopped')
            return
        if stamp == self._imu_sent_stamp:
            return
        if not self.stm32.imu_pose_send(*fields):
            self._imu_status('IMU serial write failed')
            return
        self._imu_sent_stamp = stamp
        self._imu_sent_count += 1
        self._imu_status('forwarding', fields)
