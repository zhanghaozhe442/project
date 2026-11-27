#!/usr/bin/env python3
"""Independent LPMS collection, stationary calibration and offline evaluation."""
import argparse
import base64
import csv
from datetime import datetime
import fcntl
import hashlib
import html
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import time

from evaluation import FIELDS, DEFAULT_LIMITS, evaluate, read_csv, rpy

ROOT = Path(__file__).resolve().parent


def finite(value):
    return float(value) if value is not None else math.nan


def multiply(a, b):
    x, y, z, w = a
    u, v, s, t = b
    return [w*u+x*t+y*s-z*v, w*v-x*s+y*t+z*u, w*s+x*v-y*u+z*t, w*t-x*u-y*v-z*s]


def mounting(angles):
    roll, pitch, yaw = [math.radians(v)/2 for v in angles]
    cr, cp, cy = math.cos(roll), math.cos(pitch), math.cos(yaw)
    sr, sp, sy = math.sin(roll), math.sin(pitch), math.sin(yaw)
    return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]


def transform(row, mount, inverse):
    result = dict(row)
    q = [row[k] for k in ('qx', 'qy', 'qz', 'qw')]
    if inverse:
        q = [-q[0], -q[1], -q[2], q[3]]
    back = [-mount[0], -mount[1], -mount[2], mount[3]]
    q = multiply(q, back)
    result.update(zip(('qx', 'qy', 'qz', 'qw'), q))
    for keys in (('gx', 'gy', 'gz'), ('ax', 'ay', 'az')):
        v = [row[k] for k in keys] + [0.0]
        result.update(zip(keys, multiply(multiply(mount, v), back)[:3]))
    return result


def serial_samples(args, folder, metadata):
    binary = ROOT / '.build/lpms_capture'
    port = Path(args.port).expanduser().resolve()
    if not port.exists():
        raise ValueError(f'IMU port does not exist: {port}; use the real device shown by ports')
    if not binary.is_file():
        raise ValueError('Run bash build.sh once to build the independent collector')
    # Both our own captures and already-running ROS drivers must not share the port.
    lockname = '/tmp/imu_upper_backup_' + hashlib.sha256(str(port).encode()).hexdigest()[:16] + '.lock'
    with open(lockname, 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Another independent collector already owns this port') from None
        if shutil.which('fuser'):
            owners = subprocess.run(['fuser', str(port)], capture_output=True, text=True)
            if owners.stdout.strip():
                raise ValueError('Serial port is already open by PID(s): ' + owners.stdout.strip() +
                                 '; stop that reader or use the ros command to subscribe without opening the port')
        with (folder/'capture.log').open('w') as log:
            process = subprocess.Popen([str(binary), str(port), str(args.baud)],
                                       stdout=subprocess.PIPE, stderr=log, start_new_session=True)
            buffer = b''
            try:
                while True:
                    ready, _, _ = select.select([process.stdout], [], [], .1)
                    if not ready:
                        if process.poll() is not None:
                            break
                        yield None
                        continue
                    block = os.read(process.stdout.fileno(), 65536)
                    if not block:
                        break
                    buffer += block
                    while b'\n' in buffer:
                        raw, buffer = buffer.split(b'\n', 1)
                        try:
                            sample = json.loads(raw)
                        except (ValueError, UnicodeError):
                            log.write(raw.decode(errors='replace')+'\n')
                            continue
                        if sample.get('event') == 'metadata':
                            metadata.update(sample)
                        elif sample.get('event') == 'sample':
                            values = ([sample['seq'], sample['recv'], math.nan, sample['tick']] +
                                      sample['q'] + sample['gyro'] + sample['acc'])
                            yield {k: finite(v) for k, v in zip(FIELDS, values)}
                    yield None
                result = process.wait(timeout=5)
                if result:
                    log.flush()
                    raise ValueError(f'Collector exited with code {result}; see {folder / "capture.log"}')
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=3)
                process.stdout.close()


def ros_samples(args, folder, metadata):
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
    except ImportError:
        raise ValueError('ROS Python unavailable; use bash run.sh ros ...') from None
    rclpy.init()
    node = rclpy.create_node('imu_upper_backup_evaluator_' + str(os.getpid()))
    pending = []
    sequence = 0

    def callback(msg):
        nonlocal sequence
        sequence += 1
        q, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        values = [sequence, time.monotonic(), stamp if stamp > 0 else math.nan, math.nan,
                  q.x, q.y, q.z, q.w, g.x, g.y, g.z, a.x, a.y, a.z]
        row = dict(zip(FIELDS, values))
        for cov, keys in ((msg.orientation_covariance, ('qx', 'qy', 'qz', 'qw')),
                          (msg.angular_velocity_covariance, ('gx', 'gy', 'gz')),
                          (msg.linear_acceleration_covariance, ('ax', 'ay', 'az'))):
            if cov[0] == -1:
                row.update({k: math.nan for k in keys})
        pending.append(row)
        metadata['frame_id'] = msg.header.frame_id

    node.create_subscription(Imu, args.topic, callback, qos_profile_sensor_data)
    metadata.update(source='ros', topic=args.topic,
                    timestamp_note='ROS header timestamps; original sensor ticks are not present in sensor_msgs/Imu')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            while pending:
                yield pending.pop(0)
            yield None
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def plain_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: plain_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain_json(v) for v in value]
    return value


def save_json(path, value):
    path.write_text(json.dumps(plain_json(value), ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def make_report(folder, rows, report, metadata):
    save_json(folder/'report.json', report)
    save_json(folder/'metadata.json', metadata)
    if report.get('calibration') and report['verdict'] == 'within_limits_for_observed_metrics':
        save_json(folder/'calibration.json', {**report['calibration'],
                  'device_serial': metadata.get('serial'), 'frame_transform': metadata.get('frame_transform')})
    plot = ''
    try:
        os.environ.setdefault('MPLCONFIGDIR', '/tmp/agv_imu_eval_mpl')
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from evaluation import valid, unwrap
        clean = [r for r in rows if valid(r)]
        ts = [r['recv_s']-rows[0]['recv_s'] for r in clean]
        yaw = unwrap([rpy(r)[2] for r in clean])
        fig, axes = plt.subplots(4, 1, figsize=(11, 11), constrained_layout=True)
        axes[0].plot(ts, [v-yaw[0] for v in yaw], linewidth=.8)
        axes[0].set_ylabel('Relative yaw (deg)')
        for k, color in zip('xyz', ('tab:red', 'tab:green', 'tab:blue')):
            axes[1].plot(ts, [math.degrees(r['g'+k]) for r in clean], label=k, linewidth=.6, color=color)
            axes[2].plot(ts, [r['a'+k] for r in clean], label=k, linewidth=.6, color=color)
        axes[1].set_ylabel('Gyro (deg/s)'); axes[1].legend(loc='upper right')
        axes[2].set_ylabel('Acceleration (m/s²)'); axes[2].legend(loc='upper right')
        axes[3].plot(ts[1:], [(b['recv_s']-a['recv_s'])*1000 for a, b in zip(clean, clean[1:])],
                     linewidth=.6, label='host receive')
        if all(math.isfinite(r['source_s']) for r in clean):
            axes[3].plot(ts[1:], [(b['source_s']-a['source_s'])*1000 for a, b in zip(clean, clean[1:])],
                         linewidth=.6, label='source timestamp')
        axes[3].set_ylabel('Interval (ms)'); axes[3].set_xlabel('Host elapsed time (s)'); axes[3].legend()
        intervals = [(b['recv_s']-a['recv_s'])*1000 for a, b in zip(clean, clean[1:])]
        axes[3].set_ylim(0, max(20.0, max(intervals, default=0)*1.05))
        axes[3].ticklabel_format(axis='y', style='plain', useOffset=False)
        for axis in axes:
            axis.axvspan(0, report['warmup_s'], alpha=.12, color='grey')
            axis.grid(alpha=.25)
        fig.suptitle('IMU evaluation — '+metadata.get('source', 'offline'))
        fig.savefig(folder/'plots.png', dpi=140)
        plt.close(fig)
        encoded = base64.b64encode((folder/'plots.png').read_bytes()).decode()
        plot = '<img style="width:100%" src="data:image/png;base64,'+encoded+'">'
    except ImportError:
        plot = '<p>未安装 matplotlib；CSV 和 JSON 分析结果仍完整保存。</p>'
    labels = {'within_limits_for_observed_metrics': '已测项目满足当前工程阈值',
              'needs_attention': '存在超限项目，请复查', 'inconclusive': '测试条件不足，不能判定'}
    checks = ''.join('<tr><td>'+html.escape(c['name'])+'</td><td>'+c['status']+'</td><td><code>'+
                     html.escape(json.dumps(plain_json(c['value']), ensure_ascii=False))+
                     '</code></td><td>'+html.escape(str(c['limit']))+'</td></tr>' for c in report['checks'])
    details = ''.join('<h3>'+label+'</h3><pre>'+html.escape(json.dumps(report[key], indent=2, ensure_ascii=False))+
                      '</pre>' for key, label in (('stationary', '静止评估'), ('rotation', '转动评估'),
                                                 ('host_timing', '接收时序'), ('source_timing', '源时间戳时序'))
                      if report.get(key) is not None)
    document = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>IMU 评估报告</title>'
                '<style>body{font:16px system-ui;max-width:1100px;margin:35px auto;padding:0 20px;color:#243447}'
                'table{width:100%;border-collapse:collapse}td,th{padding:8px;border:1px solid #ddd;text-align:left}'
                'code,pre{white-space:pre-wrap;overflow-wrap:anywhere}small{color:#586779}</style>'
                '<h1>IMU 评估报告</h1><h2>'+labels[report['verdict']]+'</h2><p>模式：'+report['mode']+
                '；有效评估样本：'+str(report['samples_evaluated'])+'；时间基准：'+html.escape(report['timing_basis'])+
                '</p><p>阈值是可修改的工程初值，不是厂家精度承诺。本报告不评估 X/Y 定位精度。'
                '旋转测试需人工按物理标记完成已知转角。静止标定不改变传感器内部四元数。</p>'+
                plot+'<h2>检查结果</h2><table><tr><th>检查项</th><th>结果</th><th>测量值</th><th>阈值/要求</th></tr>'+
                checks+'</table>'+details+'<p>原始数据：samples.csv；完整结果：report.json；来源：metadata.json。</p></html>')
    (folder/'report.html').write_text(document)


def analyze(rows, args, folder, metadata):
    limits = json.loads(Path(args.limits).read_text()) if args.limits else None
    if limits:
        if set(limits)-set(DEFAULT_LIMITS) or any(not isinstance(v, (int, float)) or
                not math.isfinite(v) or v <= 0 for v in limits.values()):
            raise ValueError('limits JSON has unknown keys or nonpositive/nonfinite values')
    expected = args.expected_hz or metadata.get('configured_hz', 0)
    effective_warmup = metadata.get('evaluation_start_s', args.warmup)
    report = evaluate(rows, args.mode, effective_warmup, expected, args.reference_turn_deg,
                      args.calibration_seconds, limits)
    if metadata.get('interrupted') or metadata.get('capture_error'):
        report['verdict'] = 'inconclusive'
        report['notes'].append('Capture interrupted or failed; recording is partial.')
    report['metadata'] = metadata
    make_report(folder, rows, report, metadata)
    print(json.dumps({k: report[k] for k in ('verdict', 'samples_evaluated', 'failed_checks',
                                            'stationary', 'rotation')}, ensure_ascii=False, indent=2))
    print('报告：', folder/'report.html')
    return report


def record(args):
    folder = Path(args.out).expanduser()/('imu_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+str(time.time_ns())[-6:])
    folder.mkdir(parents=True, exist_ok=False)
    metadata = dict(schema=1, source='ros' if args.command == 'ros' else 'serial',
                    port=getattr(args, 'port', None), baud=getattr(args, 'baud', None),
                    requested_evaluation_s=args.seconds, warmup_s=args.warmup,
                    tick_seconds=args.tick_seconds, interrupted=False,
                    manual_finish=args.manual_finish,
                    frame_transform=dict(mount_rpy_deg=args.mount_rpy_deg, quaternion_inverse=args.quaternion_inverse))
    correction = None
    if args.calibration:
        correction = json.loads(Path(args.calibration).read_text())
        bias = correction.get('gyro_bias_rad_s')
        if (correction.get('kind') != 'single_pose_gyro_bias' or not isinstance(bias, list) or len(bias) != 3 or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in bias)):
            raise ValueError('Invalid stationary gyro calibration file')
        if correction.get('frame_transform') != metadata['frame_transform']:
            raise ValueError('Calibration mount/orientation settings differ from this capture')
        metadata['applied_calibration'] = str(Path(args.calibration).resolve())
    source = ros_samples(args, folder, metadata) if args.command == 'ros' else serial_samples(args, folder, metadata)
    mount = mounting(args.mount_rpy_deg)
    rows = []
    manual = None
    if args.manual_finish:
        from manual_rotation import ManualRotation
        manual = ManualRotation(args.warmup)
    begun, first, last_print, first_yaw = time.monotonic(), None, 0, None
    tick_previous = None
    tick_elapsed = 0
    error = None
    print('输出目录：', folder, flush=True)
    instructions = dict(stationary='保持静止；预热后开始评估。',
                        rotation='旋转评估：预热后先静止2秒，按物理标记转动，结束前再静止至少2秒。',
                        general='常规记录：采集姿态与数据时序，不生成静止标定或转圈精度结论。')
    print(instructions[args.mode], flush=True)
    if manual:
        print('手动收尾：先等待“可以开始转动”提示，再按物理标记慢慢转一整圈。'
              '对齐后按回车，继续保持静止，工具确认后自动结束。'
              f'最长等待 {args.seconds:g} 秒评估时间。', flush=True)
    try:
        with (folder/'samples.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS); writer.writeheader()
            for row in source:
                now = time.monotonic()
                if first is not None and now-first >= args.seconds+args.warmup:
                    if manual:
                        raise ValueError('Manual rotation timed out before finish/quiet confirmation; recording is incomplete')
                    break
                if first is None and now-begun > 20:
                    raise ValueError('No IMU data within 20 seconds; check sensor/ROS topic/domain')
                if row is None:
                    continue
                if first is None:
                    first = now
                if correction and correction.get('device_serial') and metadata.get('serial') and correction['device_serial'] != metadata['serial']:
                    raise ValueError('Calibration belongs to a different IMU serial number')
                if args.tick_seconds and math.isfinite(row['tick']):
                    tick = int(row['tick'])
                    if tick_previous is not None:
                        step = (tick-tick_previous) & 0xffffffff
                        if step >= 0x80000000:
                            raise ValueError('Device timestamp reset; stop capture and establish a new reference')
                        tick_elapsed += step
                    tick_previous = tick
                    row['source_s'] = tick_elapsed*args.tick_seconds
                row = transform(row, mount, args.quaternion_inverse)
                rows.append(row)
                writer.writerow({k: '' if not math.isfinite(row[k]) else int(row[k]) if k in ('seq', 'tick') else row[k]
                                 for k in FIELDS})
                if manual:
                    elapsed = row['recv_s']-rows[0]['recv_s']
                    event = manual.update(row, elapsed)
                    if event == 'ready':
                        metadata['evaluation_start_s'] = manual.baseline_start_s
                        print('\n可以开始转动：按物理标记转一整圈，回到标记后按回车。不要按显示角度决定停点。', flush=True)
                    if select.select([sys.stdin], [], [], 0)[0]:
                        line = sys.stdin.readline()
                        if not line:
                            raise ValueError('Interactive input closed; manual test has not been completed')
                        if manual.request_finish():
                            print('已记录完成请求，请放稳并保持静止至少2秒；检测到稳定后自动收尾。', flush=True)
                        elif manual.phase == 'preparing':
                            print('起始姿态尚未稳定，请等待“可以开始转动”提示。', flush=True)
                    if event == 'done':
                        metadata['manual_finish_confirmed'] = True
                        print('末端静止已确认，保存并评估。', flush=True)
                        break
                if now-last_print >= 1:
                    stream.flush()
                    try:
                        roll, pitch, yaw = rpy(row)
                        if first_yaw is None:
                            first_yaw = yaw
                        corrected = [math.degrees(row[k]-(correction['gyro_bias_rad_s'][i] if correction else 0))
                                     for i, k in enumerate(('gx', 'gy', 'gz'))]
                        print(f'{now-first:6.1f}s n={len(rows):6d} rpy(deg)=({roll:8.3f},{pitch:8.3f},{yaw:8.3f}) '
                              f'gyro{"_bias_corrected" if correction else ""}(deg/s)='+str([round(v, 4) for v in corrected])+
                              (f' phase={manual.phase} turn_observed={manual.progress_deg:.1f}deg' if manual else ''), flush=True)
                    except ValueError:
                        print('Invalid orientation sample recorded', flush=True)
                    last_print = now
            else:
                raise ValueError('Data source ended before the requested capture duration')
    except KeyboardInterrupt:
        metadata['interrupted'] = True
        print('\n采集已停止，保存已有数据。')
    except (ValueError, OSError) as caught:
        error = caught
        metadata['capture_error'] = str(caught)
    finally:
        source.close()
        save_json(folder/'metadata.json', metadata)
    if rows:
        try:
            analyze(rows, args, folder, metadata)
        except ValueError as caught:
            print('数据不足以评估：', caught, file=sys.stderr)
            if error is None:
                error = caught
    if error:
        raise ValueError(f'{error}; raw files preserved at {folder}')


def options(parser):
    parser.add_argument('--mode', choices=('stationary', 'rotation', 'general'), default='stationary')
    parser.add_argument('--warmup', type=float, default=5.0, help='initial seconds excluded from evaluation')
    parser.add_argument('--expected-hz', type=float, default=0, help='0 uses serial sensor configuration when known')
    parser.add_argument('--reference-turn-deg', type=float, help='physical known turn, CCW positive, e.g. 360 or -360')
    parser.add_argument('--calibration-seconds', type=float, default=5.0)
    parser.add_argument('--limits', help='JSON overriding engineering evaluation thresholds')
    parser.add_argument('--out', default=str(ROOT/'runs'))


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    subs = result.add_subparsers(dest='command', required=True)
    subs.add_parser('ports', help='list currently visible USB serial devices')
    for command in ('record', 'ros'):
        part = subs.add_parser(command, help='collect from '+('independent serial reader' if command == 'record' else 'existing ROS topic'))
        options(part)
        part.add_argument('--seconds', type=float, default=None, help='duration after warmup; default 60, or manual timeout 180')
        part.add_argument('--manual-finish', action='store_true', help='rotation only: press Enter after physical turn; wait for quiet tail')
        part.add_argument('--port', default='/dev/ttyUSB0')
        part.add_argument('--baud', type=int, default=115200)
        part.add_argument('--topic', default='/rcs_imu/data')
        part.add_argument('--tick-seconds', type=float, default=0, help='ONLY set after verifying timestamp unit for this firmware')
        part.add_argument('--mount-rpy-deg', type=float, nargs=3, default=[0, 0, 0])
        part.add_argument('--quaternion-inverse', action='store_true')
        part.add_argument('--calibration', help='previous stationary calibration, for corrected gyro display only')
    part = subs.add_parser('analyze', help='re-evaluate an existing samples.csv without hardware')
    part.add_argument('csv', type=Path); options(part)
    part = subs.add_parser('demo', help='generate and evaluate deterministic synthetic datasets')
    part.add_argument('--out', default=str(ROOT/'examples'))
    return result


def main():
    args = parser().parse_args()
    try:
        if args.command in ('record', 'ros'):
            if args.manual_finish and args.mode != 'rotation':
                raise ValueError('--manual-finish is only for --mode rotation')
            if args.manual_finish and not sys.stdin.isatty():
                raise ValueError('--manual-finish needs an interactive terminal for the finish key')
            if args.seconds is None:
                args.seconds = 180 if args.manual_finish else 60
        for name in ('seconds', 'calibration_seconds'):
            if hasattr(args, name) and (not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0):
                raise ValueError(name+' must be finite and positive')
        for name in ('warmup', 'expected_hz', 'tick_seconds'):
            if hasattr(args, name) and (not math.isfinite(getattr(args, name)) or getattr(args, name) < 0):
                raise ValueError(name+' must be finite and nonnegative')
        if hasattr(args, 'mount_rpy_deg') and not all(math.isfinite(v) for v in args.mount_rpy_deg):
            raise ValueError('mount angles must be finite')
        if getattr(args, 'mode', '') == 'rotation' and (args.reference_turn_deg is None or
                not math.isfinite(args.reference_turn_deg) or args.reference_turn_deg == 0):
            raise ValueError('rotation requires --reference-turn-deg from a physical reference')
        if args.command == 'ports':
            devices = sorted({str(p) for pattern in ('ttyUSB*', 'ttyACM*', 'serial/by-id/*') for p in Path('/dev').glob(pattern)})
            print('\n'.join(devices) if devices else '未发现 USB 串口设备')
        elif args.command in ('record', 'ros'):
            record(args)
        elif args.command == 'analyze':
            folder = Path(args.out).expanduser()/('reanalysis_'+str(time.time_ns()))
            folder.mkdir(parents=True)
            metadata_path = args.csv.parent/'metadata.json'
            metadata = json.loads(metadata_path.read_text()) if metadata_path.exists() else {'source': 'offline'}
            shutil.copy2(args.csv, folder/'samples.csv')
            analyze(read_csv(args.csv), args, folder, metadata)
        elif args.command == 'demo':
            from synthetic import create_demo
            create_demo(Path(args.out), analyze)
    except (ValueError, OSError) as error:
        print('ERROR:', error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
