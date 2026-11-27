import io
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import evaluate
from imu_tool import parser, record
from manual_rotation import ManualRotation
from synthetic import dataset


def sample(t, angle=0, rate=0):
    yaw = math.radians(170+angle)
    return dict(seq=round(t*100)+1, recv_s=1000+t, source_s=500+t, tick=round(t*1000),
                qx=0, qy=0, qz=math.sin(yaw/2), qw=math.cos(yaw/2),
                gx=0, gy=0, gz=math.radians(rate), ax=0, ay=0, az=-9.80665)


class ManualRotationTests(unittest.TestCase):
    def test_finish_requires_enter_and_a_quiet_tail_after_slow_full_turn(self):
        control = ManualRotation()
        events = []
        for i in range(7401):
            t = i/100
            angle = min(360, max(0, (t-8)*6))
            event = control.update(sample(t, angle, 6 if 8 < t < 68 else 0), t)
            if event:
                events.append(event)
        self.assertEqual(events, ['ready'])
        self.assertEqual(control.phase, 'turning')
        self.assertAlmostEqual(control.progress_deg, 360, places=8)
        self.assertTrue(control.request_finish())
        self.assertEqual(control.phase, 'settling')
        self.assertIsNone(control.update(sample(74.01, 360), 74.01))
        for i in range(7402, 7621):
            control.update(sample(i/100, 360), i/100)
        self.assertEqual(control.phase, 'done')

    def test_motion_after_finish_key_does_not_end_capture(self):
        control = ManualRotation(warmup_s=0)
        self.assertFalse(control.request_finish())
        for i in range(301):
            control.update(sample(i/100), i/100)
        self.assertTrue(control.request_finish())
        for i in range(301, 601):
            control.update(sample(i/100, (i-300)*.1, 10), i/100)
        self.assertEqual(control.phase, 'settling')
        for i in range(601, 850):
            control.update(sample(i/100, 30), i/100)
        self.assertEqual(control.phase, 'done')

    def test_moving_initial_phase_chooses_a_later_quiet_baseline(self):
        control = ManualRotation()
        for i in range(1301):
            t = i/100
            control.update(sample(t, min(t, 10)*10, 10 if t < 10 else 0), t)
        self.assertEqual(control.phase, 'turning')
        self.assertGreaterEqual(control.baseline_start_s, 9.99)

    def test_unsettled_endpoint_does_not_produce_an_accuracy_error(self):
        rows = dataset('rotation', seconds=15)
        report = evaluate(rows, mode='rotation', warmup_s=0, reference_turn_deg=360)
        self.assertEqual(report['verdict'], 'inconclusive')
        self.assertIsNotNone(report['rotation']['observed_turn_deg'])
        self.assertIsNone(report['rotation']['turn_error_deg'])
        self.assertIsNone(report['rotation']['measured_turn_deg'])
        self.assertEqual(next(c['status'] for c in report['checks'] if c['name'] == 'rotation_error_deg'), 'not_assessed')

    def test_cli_record_flow_accepts_finish_after_more_than_25_seconds(self):
        clock = [0.0]
        pressed = [False]
        reports = []

        def source(args, folder, metadata):
            metadata['configured_hz'] = 100
            for i in range(8001):
                t = i/100
                clock[0] = t
                yield sample(t, min(360, max(0, (t-8)*6)), 6 if 8 < t < 68 else 0)

        def poll(readers, *_):
            if clock[0] >= 74 and not pressed[0]:
                pressed[0] = True
                return ([readers[0]], [], [])
            return ([], [], [])

        with tempfile.TemporaryDirectory() as folder:
            args = parser().parse_args(['record', '--mode', 'rotation', '--manual-finish',
                '--reference-turn-deg', '360', '--seconds', '180', '--out', folder])
            with patch('imu_tool.serial_samples', source), patch('imu_tool.time.monotonic', lambda: clock[0]), \
                    patch('imu_tool.select.select', poll), patch('imu_tool.sys.stdin', io.StringIO('\n')), \
                    patch('imu_tool.sys.stdout', io.StringIO()), \
                    patch('imu_tool.make_report', lambda path, rows, report, meta: reports.append((rows, report, dict(meta)))):
                record(args)
        rows, report, metadata = reports[0]
        self.assertGreater(rows[-1]['recv_s']-rows[0]['recv_s'], 75)
        self.assertTrue(metadata['manual_finish_confirmed'])
        self.assertEqual(report['verdict'], 'within_limits_for_observed_metrics')
        self.assertAlmostEqual(report['rotation']['measured_turn_deg'], 360, places=8)


if __name__ == '__main__':
    unittest.main()
