"""8 位 ROS 图像与 NumPy 的转换，不依赖 OpenCV/CvBridge 的 Mat 类型编号。

ROS Humble 的 cv_bridge 使用 OpenCV 4 类型编号，不能校验 OpenCV 5 的
CV_8UC3。这里直接按 sensor_msgs/Image 的 encoding、step 与字节数据转换。
"""

import numpy as np
from sensor_msgs.msg import Image


class ImageBridge:
    _channels = {'bgr8': 3, 'rgb8': 3, 'mono8': 1, 'bgra8': 4, 'rgba8': 4}

    def cv2_to_imgmsg(self, frame, encoding='bgr8'):
        channels = self._channels.get(encoding)
        if channels is None:
            raise ValueError('不支持的图像编码: ' + encoding)
        expected_dims = 2 if channels == 1 else 3
        if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8
                or frame.ndim != expected_dims or frame.size == 0
                or (channels > 1 and frame.shape[2] != channels)):
            raise ValueError(f'{encoding} 需要非空 uint8 图像和对应通道数')
        msg = Image()
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = encoding
        msg.is_bigendian = 0  # 每通道一个字节，与平台字节序无关。
        msg.step = msg.width * channels
        msg.data.frombytes(np.ascontiguousarray(frame).tobytes())
        return msg

    def imgmsg_to_cv2(self, msg, desired_encoding='bgr8'):
        channels = self._channels.get(msg.encoding)
        if channels is None:
            raise ValueError('不支持的图像编码: ' + msg.encoding)
        if (msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * channels
                or len(msg.data) < msg.height * msg.step):
            raise ValueError('图像尺寸、step 或数据长度无效')
        buffer = bytes(msg.data) if isinstance(msg.data, list) else msg.data
        if channels == 1:
            frame = np.ndarray((msg.height, msg.width), dtype=np.uint8,
                               buffer=buffer, strides=(msg.step, 1))
        else:
            frame = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8,
                               buffer=buffer, strides=(msg.step, channels, 1))
        if desired_encoding in ('passthrough', msg.encoding):
            return frame.copy()
        if desired_encoding != 'bgr8':
            raise ValueError('不支持的目标编码: ' + desired_encoding)
        if msg.encoding == 'rgb8':
            frame = frame[:, :, ::-1]
        elif msg.encoding == 'mono8':
            frame = np.repeat(frame[:, :, None], 3, axis=2)
        elif msg.encoding == 'bgra8':
            frame = frame[:, :, :3]
        elif msg.encoding == 'rgba8':
            frame = frame[:, :, [2, 1, 0]]
        return frame.copy()
