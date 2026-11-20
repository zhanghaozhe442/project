"""单元测试：验证手动预设指令码脚本的编码与发送。"""

import contextlib
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

TEST_DIR = Path(__file__).resolve().parent
ROOT = TEST_DIR.parent
for folder in (str(ROOT), str(TEST_DIR)):
    if folder not in sys.path:
        sys.path.insert(0, folder)

import manual_preset_cmds as preset_mod


class ManualPresetCmdTests(unittest.TestCase):
    def test_move_abs_frames_match_protocol(self):
        for zone in range(5):
            with self.subTest(zone=zone):
                expected = (f'39 21 {zone:02X} 00 00 00 00 00 '
                            f'{0x21 ^ zone:02X} FF')
                self.assertEqual(preset_mod.encode_frame(f'MOVE_ABS {zone}'), expected)

    def test_vision_frames_are_fourteen_bytes(self):
        for command in ('RAWDATA 0 0 0 0.0', 'CIRCLE_CENTRE 0 0 0 0.0'):
            with self.subTest(command=command):
                self.assertEqual(len(preset_mod.encode_frame(command).split()), 14)

    def test_qrcode_frame_matches_readme_example(self):
        frame = preset_mod.encode_frame('QRCODE 452+321+254+312')
        self.assertTrue(frame.startswith('3A 81 0F 34 35 32'))
        self.assertTrue(frame.endswith('A5 FF'))

    def test_connection_commands_have_no_frame(self):
        self.assertEqual(preset_mod.encode_frame('CONNECT'), '')
        self.assertEqual(preset_mod.encode_frame('DISCONNECT'), '')

    def test_presets_can_be_found_by_key_and_number(self):
        presets = preset_mod.build_presets()
        material = preset_mod.find_preset(presets, 'material')
        self.assertIs(material, preset_mod.find_preset(presets, str(material.number)))
        self.assertEqual(material.command, 'MOVE_ABS 2')
        self.assertEqual(material.repeat, 10)
        with contextlib.redirect_stdout(io.StringIO()):
            preset_mod.print_presets(presets)

    def test_sender_publishes_serial_and_task_messages(self):
        node = Mock()
        published = {}

        def create_publisher(msg_type, topic, qos):
            publisher = Mock()
            published[topic] = (msg_type, publisher)
            return publisher

        node.create_publisher.side_effect = create_publisher
        node.count_subscribers.return_value = 1
        sender = preset_mod.Sender(node, preset_mod.build_presets())
        presets = sender.presets

        with patch('rclpy.spin_once'), contextlib.redirect_stdout(io.StringIO()):
            sender.send(preset_mod.find_preset(presets, 'material'),
                        interval=0.0, wait=0.0)
            sender.send(preset_mod.find_preset(presets, 'arrive'),
                        interval=0.0, wait=0.0)
            sender.send(preset_mod.find_preset(presets, 'next'),
                        interval=0.0, wait=0.0)
            sender.send(preset_mod.find_preset(presets, 'manual_start'),
                        interval=0.0, wait=0.0)

        serial_type, serial_pub = published[preset_mod.SERIAL_TOPIC]
        arrive_type, arrive_pub = published[preset_mod.ARRIVE_TOPIC]
        cmd_type, cmd_pub = published[preset_mod.TASK_CMD_TOPIC]

        self.assertEqual(serial_type.__name__, 'String')
        self.assertEqual(serial_pub.publish.call_count, 10)
        self.assertEqual(serial_pub.publish.call_args.args[0].data, 'MOVE_ABS 2')
        self.assertEqual(arrive_type.__name__, 'Bool')
        self.assertTrue(arrive_pub.publish.call_args.args[0].data)
        self.assertEqual(cmd_type.__name__, 'String')
        self.assertEqual(cmd_pub.publish.call_args.args[0].data, 'next')
        start_type, start_pub = published[preset_mod.MANUAL_START_TOPIC]
        self.assertEqual(start_type.__name__, 'Bool')
        start_pub.publish.assert_called_once()
        self.assertTrue(start_pub.publish.call_args.args[0].data)


if __name__ == '__main__':
    unittest.main()
