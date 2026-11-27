"""Real SDK and CLI through a PTY sensor, without ROS or physical hardware."""
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from evaluation import read_csv


def packet(command, payload=b''):
    header = struct.pack('<HHH', 1, command, len(payload))
    return b':' + header + payload + struct.pack('<H', (sum(header)+sum(payload)) & 65535) + b'\r\n'


class Sensor:
    def __init__(self):
        self.master, slave = os.openpty()
        self.port = os.ttyname(slave)
        os.close(slave)
        self.stop = threading.Event()
        self.commands = []
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        buffer = bytearray()
        streaming = False
        stamp = 0
        while not self.stop.is_set():
            ready, _, _ = select.select([self.master], [], [], .01)
            if ready:
                try:
                    buffer.extend(os.read(self.master, 4096))
                except OSError:
                    time.sleep(.01)
                    continue
            while len(buffer) >= 7:
                if buffer[0] != 0x3a:
                    del buffer[0]; continue
                _, command, size = struct.unpack_from('<HHH', buffer, 1)
                if len(buffer) < size+11:
                    break
                del buffer[:size+11]
                self.commands.append(command)
                if command in (6, 7):
                    streaming = command == 7
                    reply = packet(0)
                else:
                    texts = {20: b'LPMS-BE-S102', 21: b'BE-S102-1.0', 22: b'SIMULATED', 23: b'1.0'}
                    values = {24: 1, 31: (1 << 1) | (1 << 7) | (1 << 11),
                              33: 0, 35: 100, 37: 0, 51: 2, 61: 2000, 65: 1, 131: 115200, 137: 1}
                    payload = texts.get(command, struct.pack('<I', values.get(command, 0)))
                    if command == 161:
                        payload = b'\x00'*8
                    reply = packet(command, payload)
                os.write(self.master, reply)
            if streaming:
                stamp += 1
                os.write(self.master, packet(9, struct.pack('<I10f', stamp, 0, 0, -1,
                                                            90, 0, 0, 1, 0, 0, 0)))

    def close(self):
        self.stop.set(); self.thread.join(timeout=2); os.close(self.master)


class SerialCaptureTests(unittest.TestCase):
    @unittest.skipUnless((ROOT/'.build/lpms_capture').exists(), 'build native collector first')
    def test_real_capture_and_report_preserve_sensor_ticks_and_units(self):
        sensor = Sensor()
        try:
            with tempfile.TemporaryDirectory() as folder:
                result = subprocess.run([sys.executable, str(ROOT/'imu_tool.py'), 'record',
                    '--port', sensor.port, '--mode', 'general', '--seconds', '1.2', '--warmup', '0', '--out', folder],
                    capture_output=True, text=True, timeout=35,
                    env=dict(os.environ, MPLCONFIGDIR='/tmp/agv_imu_eval_test_mpl'))
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                output = next(Path(folder).glob('imu_*'))
                rows = read_csv(output/'samples.csv')
                self.assertGreater(len(rows), 50)
                self.assertAlmostEqual(rows[-1]['gx'], math.pi/2, places=5)
                self.assertAlmostEqual(rows[-1]['az'], 9.80665, places=5)
                self.assertTrue(all(math.isnan(r['source_s']) for r in rows))
                self.assertTrue(all(b['tick'] > a['tick'] for a, b in zip(rows, rows[1:])))
                self.assertEqual(json.loads((output/'metadata.json').read_text())['timestamp_unit'], 'raw_unknown')
                self.assertEqual(json.loads((output/'metadata.json').read_text())['queue_capacity'], 4096)
                self.assertEqual(json.loads((output/'report.json').read_text())['verdict'], 'inconclusive')
                self.assertTrue((output/'report.html').is_file())
                self.assertFalse((output/'calibration.json').exists())
                self.assertNotIn(38, sensor.commands)  # gyro hardware calibration
                self.assertNotIn(62, sensor.commands)  # heading reset
                self.assertNotIn(4, sensor.commands)   # save registers
        finally:
            sensor.close()


if __name__ == '__main__':
    unittest.main()
