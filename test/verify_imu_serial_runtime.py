"""默认验证IMU只读链路；--forward 额外验证显式开启的0x66转发。"""

import importlib.util
import json
import math
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import yaml


ROOT = Path(__file__).resolve().parents[1]


def main():
    forward = '--forward' in sys.argv[1:]
    spec = importlib.util.spec_from_file_location(
        'lpms_emulator', ROOT / 'third_party/rcs_imu/test/test_serial_link.py')
    emulator_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(emulator_module)
    make_packet = emulator_module.packet
    motion = dict(acceleration=0.0, yaw=0.0)

    def packet(command, payload=b''):
        if command == 9:
            stamp = struct.unpack_from('<I', payload)[0]
            yaw = motion['yaw']
            payload = struct.pack('<I10f', stamp, motion['acceleration'], 0, -1,
                                  0, 0, 0, math.cos(yaw/2), 0, 0, math.sin(yaw/2))
        return make_packet(command, payload)

    emulator_module.packet = packet
    imu = emulator_module.Emulator()
    master, slave = os.openpty()
    mcu_port = os.ttyname(slave)
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('imu_serial_runtime_observer', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    statuses = []
    samples, poses = [], []
    node.create_subscription(Imu, '/rcs_imu/data', samples.append, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/rcs_location/algorithm/imu/odom', poses.append, 10)
    node.create_subscription(String, '/serial_bridge/imu_status',
                             lambda msg: statuses.append(json.loads(msg.data)), 10)
    buffer = bytearray()
    frames = []
    process = None
    with tempfile.TemporaryDirectory(prefix='agv_imu_runtime_') as folder:
        try:
            config = yaml.safe_load((ROOT / 'config/rcs_location_algorithm.yaml').read_text())
            config['rcs_location_algorithm']['ros__parameters'].update(
                calibration_seconds=0.3, calibration_samples=20, input_timeout=0.3)
            config_path = Path(folder) / 'algorithm.yaml'
            config_path.write_text(yaml.safe_dump(config))
            with (Path(folder) / 'launch.log').open('w+') as log:
                process = subprocess.Popen([
                    'bash', str(ROOT / 'scripts/run_imu.sh'),
                    *(['imu_forward_enabled:=true'] if forward else []),
                    f'imu_port:={imu.port}', f'serial_port:={mcu_port}',
                    f'imu_algorithm_config:={config_path}',
                ], cwd=ROOT, env=dict(os.environ, ROS_LOG_DIR=folder),
                    stdout=log, stderr=log, start_new_session=True)

                def pump(seconds):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        if process.poll() is not None:
                            raise AssertionError('IMU launch exited')
                        executor.spin_once(timeout_sec=0.005)
                        readable, _, _ = select.select([master], [], [], 0.005)
                        if readable:
                            buffer.extend(os.read(master, 4096))
                        if not forward:
                            assert not buffer, 'read-only IMU launch wrote to MCU serial'
                        while len(buffer) >= 10:
                            assert buffer[:2] == b'\x39\x66', f'unexpected serial command: {buffer.hex()}'
                            raw = bytes(buffer[:10])
                            del buffer[:10]
                            checksum = 0
                            for value in raw[1:8]:
                                checksum ^= value
                            assert raw[-1] == 0xff and raw[8] == checksum, raw.hex()
                            frames.append(struct.unpack('<hhh', raw[2:8]))

                deadline = time.monotonic() + 30
                while len(frames if forward else poses) < 5 and time.monotonic() < deadline:
                    pump(0.1)
                if not forward:
                    assert len(samples) >= 5 and len(poses) >= 5, 'no IMU data or odometry'
                    assert all(abs(msg.pose.pose.position.x) < 1e-6 and
                               abs(msg.pose.pose.position.y) < 1e-6 for msg in poses), 'stationary drift'
                    assert 'serial_bridge_node' not in node.get_node_names(), 'MCU bridge started in read-only mode'
                    assert not statuses, 'IMU serial forwarding active in read-only mode'
                    motion.update(acceleration=0.15, yaw=math.pi/6)
                    pump(1.1)
                    assert any(msg.pose.pose.position.x > 0.02 and
                               msg.pose.pose.position.y > 0.01 and
                               abs(2*math.atan2(msg.pose.pose.orientation.z,
                                               msg.pose.pose.orientation.w)-math.pi/6) < 1e-4
                               for msg in poses), 'IMU motion was not read'
                    assert not frames and not statuses, 'unexpected IMU forwarding'
                    print(json.dumps(dict(result='PASS', mode='read-only',
                                          imu_samples=len(samples), odom_samples=len(poses),
                                          mcu_frames=len(frames))))
                    return
                assert len(frames) >= 5, 'no 0x66 frames after IMU initialization'
                assert all(value == (0, 0, 0) for value in frames), frames
                motion.update(acceleration=0.15, yaw=math.pi/6)
                pump(1.1)
                assert any(x > 20 and y > 10 and abs(yaw-3000) <= 1 for x, y, yaw in frames), frames[-10:]
                assert statuses and statuses[-1]['sent_count'] > 5, statuses[-3:]
                # 传感器停止输出，串口仍保持打开，验证不重复发送旧位置。
                imu.stop.set()
                imu.thread.join(timeout=2)
                pump(0.5)
                count = len(frames)
                pump(0.35)
                assert len(frames) == count, 'stale IMU pose was sent after timeout'
                assert statuses and statuses[-1]['reason'] != 'forwarding', statuses[-3:]
                print(json.dumps(dict(result='PASS', frames=len(frames),
                                      last_pose=frames[-1], after_timeout=statuses[-1]['reason']),
                                 ensure_ascii=False))
        except Exception:
            log_path = Path(folder) / 'launch.log'
            if log_path.exists():
                print(log_path.read_text(errors='replace')[-18000:])
            raise
        finally:
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
            imu.close()
            os.close(master)
            os.close(slave)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


if __name__ == '__main__':
    main()
