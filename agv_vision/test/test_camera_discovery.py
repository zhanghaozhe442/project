import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.camera_discovery import discover_cameras, select_camera_roles


class DiscoveryTests(unittest.TestCase):
    def test_enumeration_rejects_metadata_and_deduplicates_capture_interfaces(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            dev, sys_root, ids = root/'dev', root/'sys', root/'ids'
            dev.mkdir(); sys_root.mkdir(); ids.mkdir()
            physical = root/'usb-camera'
            physical.mkdir()
            for name in ('video1', 'video3', 'video6'):
                (dev/name).touch()
                entry = sys_root/name
                entry.mkdir()
                (entry/'name').write_text('USB Camera')
                (entry/'device').symlink_to(physical)

            def query(fd, request, buffer, mutate):
                name = Path(os.readlink('/proc/self/fd/' + str(fd))).name
                active = 0x800000 if name == 'video3' else 1
                struct.pack_into('II', buffer, 84, 0x80000000, active)
            with patch('agv_vision.camera_discovery.fcntl.ioctl', side_effect=query):
                found = discover_cameras(sys_root, dev, ids)
            self.assertEqual(len(found), 1)
            self.assertEqual(found[0]['path'], str(dev/'video1'))

    def test_disconnected_main_is_not_replaced_by_qr_camera(self):
        cameras = [dict(path='/dev/video9', key='qr', name='QR')]
        sources, keys = select_camera_roles(cameras, dict(main='main', qr='qr'))
        self.assertIsNone(sources['main'])
        self.assertEqual(sources['qr'], '/dev/video9')
        self.assertEqual(keys, dict(main='main', qr='qr'))

    def test_later_arriving_second_camera_gets_remaining_role(self):
        sources, keys = select_camera_roles([dict(path='/dev/video5', key='a', name='A')], {})
        self.assertEqual(sources, dict(main='/dev/video5', qr=None))
        sources, keys = select_camera_roles([
            dict(path='/dev/video0', key='b', name='B'),
            dict(path='/dev/video8', key='a', name='A')], keys)
        self.assertEqual(sources, dict(main='/dev/video8', qr='/dev/video0'))

    def test_swapped_roles_keep_identity_after_renumbering_and_disconnect(self):
        cameras = [dict(path='/dev/video1', key='hd-camera', name='HD'),
                   dict(path='/dev/video4', key='fhd-camera', name='FHD')]
        sources, keys = select_camera_roles(cameras, {}, swap=True)
        self.assertEqual(sources, dict(main='/dev/video4', qr='/dev/video1'))
        moved = [dict(path='/dev/video9', key='hd-camera', name='HD'),
                 dict(path='/dev/video0', key='fhd-camera', name='FHD')]
        sources, keys = select_camera_roles(moved, keys, swap=True)
        self.assertEqual(sources, dict(main='/dev/video0', qr='/dev/video9'))
        sources, keys = select_camera_roles(moved[:1], keys, swap=True)
        self.assertEqual(sources, dict(main=None, qr='/dev/video9'))


if __name__ == '__main__':
    unittest.main()
