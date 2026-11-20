"""使用真实伪终端验证 launch 的 stdin 管道场景与终端属性恢复。"""

import io
import os
from pathlib import Path
import pty
import sys
import termios
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision import task_manager_node_manual as manager


class ManualKeyboardTests(unittest.TestCase):
    def test_launch_pipe_stdin_uses_terminal_and_restores_settings(self):
        master, slave = pty.openpty()
        original = termios.tcgetattr(slave)
        stream = os.fdopen(os.dup(slave), 'r')
        ready, received = threading.Event(), threading.Event()
        keys = []

        def on_key(key):
            keys.append(key)
            received.set()

        logger = Mock()
        logger.info.side_effect = lambda text: ready.set() if '已连接 launch' in text else None
        listener = manager.KeyboardListener(on_key, logger)
        try:
            with patch.object(manager.sys, 'stdin', io.StringIO('')), \
                  patch.object(manager, 'open', return_value=stream, create=True) as open_tty:
                listener.start()
                self.assertTrue(ready.wait(2), '后台线程没有连接控制终端')
                os.write(master, b'\n')
                self.assertTrue(received.wait(2), '真实终端回车未进入回调')
                listener.stop()
                open_tty.assert_called_once_with('/dev/tty', 'r')
            self.assertEqual(keys, ['\n'])
            self.assertEqual(termios.tcgetattr(slave), original)
            self.assertTrue(stream.closed)
        finally:
            listener.stop()
            if not stream.closed:
                stream.close()
            os.close(master)
            os.close(slave)


if __name__ == '__main__':
    unittest.main()
