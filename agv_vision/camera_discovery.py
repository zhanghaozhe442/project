"""按采集能力发现摄像头，使用设备身份在重插后找回相同相机。"""
import fcntl
import os
from pathlib import Path
import struct


def discover_cameras(sys_root='/sys/class/video4linux', dev_root='/dev', by_id_root='/dev/v4l/by-id'):
    identities = {}
    for link in sorted(Path(by_id_root).glob('*')):
        if link.name.endswith('-video-index0'):
            identities[str(link.resolve())] = link.name
    cameras = []
    seen = set()
    for entry in sorted(Path(sys_root).glob('video*')):
        path = str(Path(dev_root) / entry.name)
        try:
            fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
            try:
                data = bytearray(104)
                fcntl.ioctl(fd, 0x80685600, data, True)  # VIDIOC_QUERYCAP
            finally:
                os.close(fd)
            caps, device_caps = struct.unpack_from('II', data, 84)
            active = device_caps if caps & 0x80000000 else caps
            if not active & 0x1001:  # VIDEO_CAPTURE / VIDEO_CAPTURE_MPLANE
                continue
            name = (entry / 'name').read_text().strip()
            physical = str((entry / 'device').resolve())
            key = identities.get(path, physical)
            if key in seen:
                continue
            seen.add(key)
            cameras.append(dict(path=path, key=key, name=name))
        except (OSError, ValueError):
            continue
    # 设备名称/身份决定顺序，不依赖可变的 videoN；优先外接相机。
    return sorted(cameras, key=lambda item: (
        'integrated' in item['name'].lower(), item['name'], item['key']))


def select_camera_roles(cameras, remembered, use_qr=True, swap=False):
    """记住已分配身份；某一路断开时保留其角色，不把另一路顶替过去。"""
    keys = dict(remembered)
    cameras = list(cameras)
    if swap and len(cameras) >= 2:
        cameras[0], cameras[1] = cameras[1], cameras[0]
    sources = {}
    for role in ('main', 'qr') if use_qr else ('main',):
        if role not in keys:
            candidate = next((item for item in cameras if item['key'] not in keys.values()), None)
            if candidate is not None:
                keys[role] = candidate['key']
        match = next((item for item in cameras if item['key'] == keys.get(role)), None)
        sources[role] = None if match is None else match['path']
    return sources, keys
