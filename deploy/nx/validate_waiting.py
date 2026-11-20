"""NX实机等待态检查：使用真实相机，隔离ROS域，固定无效串口，不触发启动。"""

import http.client
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    os.environ['ROS_DOMAIN_ID'] = '173'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from agv_vision.screen_start import screen_start_qos
    from agv_vision.web_preview import PreviewState, create_ros_node, create_server

    ws = Path(os.environ['AGV_WS'])
    logs = ws / 'runtime_logs'
    logs.mkdir(exist_ok=True)
    result = dict(raw_frames=0, processed_frames=0, task='', start={}, commands=[])
    rclpy.init(args=[])
    observer = rclpy.create_node('agv_deployment_observer')
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    state = PreviewState()
    preview = create_ros_node(state, '/camera/image_raw', '/material_detect/processed_image')
    executor.add_node(preview)
    subscriptions = []

    def raw(msg):
        result['raw_frames'] += 1
        result['resolution'] = [msg.width, msg.height]

    def processed(msg):
        result['processed_frames'] += 1

    def task(msg):
        result['task'] = msg.data

    def start(msg):
        result['start'] = json.loads(msg.data)

    def command(msg):
        result['commands'].append(msg.data)

    for topic, kind, callback, qos in (
            ('/camera/image_raw', Image, raw, qos_profile_sensor_data),
            ('/material_detect/processed_image', Image, processed, qos_profile_sensor_data),
            ('/task/status', String, task, 10),
            ('/serial_bridge/start_status', String, start, screen_start_qos()),
            ('/serial_bridge/cmd', String, command, 10)):
        subscriptions.append(observer.create_subscription(kind, topic, callback, qos))
    output = (logs / 'waiting_launch.log').open('w')
    process = subprocess.Popen(
        ['bash', str(ws / 'run_agv_manual.sh'), 'serial_port:=/tmp/agv_validation_no_serial'],
        stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    server = None
    try:
        deadline = time.monotonic() + 45.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
            if process.poll() is not None:
                raise RuntimeError('launch exited; inspect waiting_launch.log')
            if (result['raw_frames'] >= 5 and result['processed_frames'] >= 3
                    and result['task'].startswith('wait_screen_start')
                    and result['start'].get('can_request')):
                break
        assert result['raw_frames'] >= 5, 'no camera frames'
        assert result['processed_frames'] >= 3, 'no task preview frames'
        assert result['resolution'] == [640, 480], result['resolution']
        assert result['task'].startswith('wait_screen_start'), result['task']
        assert not result['start']['connected'] and not result['start']['released']
        assert all(command == 'CONNECT' for command in result['commands']), result['commands']
        server = create_server(state, '127.0.0.1', 0)
        import threading
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        connection = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5.)
        connection.request('GET', '/api/status')
        response = connection.getresponse()
        status = json.loads(response.read())
        assert response.status == 200 and status['manual_start']['enabled'], status['manual_start']
        connection.request('GET', '/snapshot.jpg?source=raw')
        response = connection.getresponse()
        image = response.read()
        assert response.status == 200 and image.startswith(b'\xff\xd8')
        (logs / 'camera_main_probe.jpg').write_bytes(image)
        connection.close()
        result['web_manual_start_enabled_without_serial'] = True
        result['ok'] = True
    except Exception as error:
        result.update(ok=False, error=str(error))
    finally:
        if server is not None:
            state.stop.set()
            server.shutdown()
            server.server_close()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=8.)
        output.close()
        executor.shutdown()
        preview.destroy_node()
        observer.destroy_node()
        rclpy.shutdown()
        (logs / 'waiting_validation.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
