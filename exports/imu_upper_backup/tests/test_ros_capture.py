"""Optional ROS topic-to-CSV smoke test, using an isolated synthetic publisher."""
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from evaluation import read_csv


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'source ROS setup before ROS integration test')
class RosCaptureTests(unittest.TestCase):
    def test_existing_topic_is_recorded_without_opening_serial(self):
        import rclpy
        from sensor_msgs.msg import Imu
        rclpy.init()
        node = rclpy.create_node('imu_eval_test_publisher_'+str(os.getpid()))
        topic = '/imu_eval_fixture_'+str(os.getpid())
        publisher = node.create_publisher(Imu, topic, 10)
        process = None
        try:
            with tempfile.TemporaryDirectory() as folder:
                with (Path(folder)/'log').open('w+') as log:
                    process = subprocess.Popen(['bash', str(ROOT/'run.sh'), 'ros', '--topic', topic,
                        '--mode', 'general', '--seconds', '1.2', '--warmup', '0', '--out', folder], stdout=log, stderr=log)
                    deadline = time.monotonic()+25
                    while process.poll() is None and time.monotonic() < deadline:
                        msg = Imu()
                        msg.header.frame_id = 'fixture_imu'
                        msg.header.stamp = node.get_clock().now().to_msg()
                        msg.orientation.w = 1.0
                        msg.linear_acceleration.z = 9.80665
                        publisher.publish(msg)
                        time.sleep(.01)
                    self.assertIsNotNone(process.poll(), 'ROS capture timed out')
                    log.seek(0)
                    self.assertEqual(process.returncode, 0, log.read())
                    output = next(Path(folder).glob('imu_*'))
                    rows = read_csv(output/'samples.csv')
                    self.assertGreater(len(rows), 50)
                    self.assertTrue(all(math.isfinite(r['source_s']) for r in rows))
                    self.assertTrue(all(math.isnan(r['tick']) for r in rows))
                    self.assertAlmostEqual(rows[-1]['az'], 9.80665)
        finally:
            if process is not None and process.poll() is None:
                process.terminate(); process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
