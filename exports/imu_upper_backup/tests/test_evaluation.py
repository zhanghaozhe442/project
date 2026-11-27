import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import calibration, evaluate, tick_events, unwrap
from imu_tool import mounting, transform
from synthetic import dataset


class EvaluationTests(unittest.TestCase):
    def test_heading_wrap_and_sign_flipped_quaternion(self):
        self.assertEqual(unwrap([179, -179, -178, 179]), [179, 181, 182, 179])
        rows = dataset()
        for row in rows[::2]:
            for key in ('qx', 'qy', 'qz', 'qw'):
                row[key] *= -1
        report = evaluate(rows, expected_hz=100)
        self.assertEqual(report['verdict'], 'within_limits_for_observed_metrics')
        self.assertAlmostEqual(report['stationary']['yaw_drift_deg_min'], .12, delta=.01)

    def test_static_calibration_retains_gravity(self):
        rows = dataset()
        cal, error = calibration(rows)
        self.assertIsNone(error)
        self.assertAlmostEqual(math.degrees(cal['gyro_bias_rad_s'][2]), .02, delta=.002)
        self.assertAlmostEqual(cal['acceleration_reference_m_s2'][2], -9.80665, delta=.01)
        self.assertNotIn('acceleration_bias', cal)

    def test_stationary_drift_is_detected(self):
        report = evaluate(dataset(drift_dps=.1), expected_hz=100)
        self.assertIn('yaw_drift_deg_min', report['failed_checks'])
        self.assertAlmostEqual(report['stationary']['yaw_drift_deg_min'], 6, delta=.01)

    def test_missing_samples_are_visible(self):
        rows = dataset()
        del rows[2000:2050]
        report = evaluate(rows, expected_hz=100)
        self.assertEqual(report['source_timing']['estimated_unobserved_samples'], 50)
        self.assertEqual(report['host_timing']['gaps'], 1)
        self.assertIn('host_gaps', report['failed_checks'])
        self.assertIsNone(report['stationary']['yaw_drift_deg_min'])

    def test_short_capture_is_inconclusive(self):
        report = evaluate(dataset(seconds=10), warmup_s=0)
        self.assertEqual(report['verdict'], 'inconclusive')

    def test_invalid_orientation_is_not_accepted(self):
        rows = dataset()
        rows[1000].update(qx=0, qy=0, qz=0, qw=0)
        report = evaluate(rows)
        self.assertEqual(report['invalid_samples'], 1)
        self.assertIn('invalid_samples', report['failed_checks'])

    def test_duplicate_and_reset_timestamps_invalidate_heading(self):
        for key, value in (('source_s', 0), ('tick', 0)):
            with self.subTest(key=key):
                rows = dataset()
                rows[1000][key] = value
                report = evaluate(rows)
                self.assertIn('timestamp_and_yaw_continuity', report['failed_checks'])
                self.assertIsNone(report['stationary']['yaw_drift_deg_min'])

    def test_device_counter_wrap_is_not_a_reset(self):
        report = tick_events([{'tick': 0xfffffff0}, {'tick': 0xfffffffA}, {'tick': 4}, {'tick': 14}])
        self.assertEqual(report, dict(observed=4, duplicates=0, resets=0, wraps=1))

    def test_unknown_timestamp_units_are_not_invented(self):
        rows = dataset()
        for row in rows:
            row['source_s'] = math.nan
        report = evaluate(rows, expected_hz=100)
        self.assertIsNone(report['source_timing'])
        self.assertIn('not sensor sampling clock', report['timing_basis'])

    def test_source_cadence_is_distinct_from_host_buffering(self):
        rows = dataset()
        for row in rows:
            row['recv_s'] = 1000+(row['source_s']-500)*1.2
        report = evaluate(rows, expected_hz=100)
        self.assertAlmostEqual(report['source_timing']['average_hz'], 100)
        self.assertAlmostEqual(report['host_timing']['average_hz'], 100/1.2)
        self.assertNotIn('sample_rate', report['failed_checks'])

    def test_rotation_uses_unwrapped_heading_and_physical_reference(self):
        rows = dataset('rotation', seconds=25)
        report = evaluate(rows, mode='rotation', expected_hz=100, reference_turn_deg=360)
        self.assertEqual(report['verdict'], 'within_limits_for_observed_metrics')
        self.assertAlmostEqual(report['rotation']['measured_turn_deg'], 360, delta=.02)
        with self.assertRaisesRegex(ValueError, 'physical'):
            evaluate(rows, mode='rotation')
        report = evaluate(rows, mode='rotation', reference_turn_deg=-360)
        self.assertIn('rotation_error_deg', report['failed_checks'])

    def test_moving_calibration_is_rejected(self):
        rows = dataset('rotation', seconds=25)
        cal, reason = calibration(rows[1000:])
        self.assertIsNone(cal)
        self.assertIn('not sufficiently quiet', reason)

    def test_mount_rotation_rotates_vectors_and_preserves_norm(self):
        from evaluation import rpy
        row = dataset(seconds=.01)[0]
        row.update(qx=0, qy=0, qz=0, qw=1.02, gx=1, gy=0, gz=0)
        out = transform(row, mounting([0, 0, 90]), False)
        self.assertAlmostEqual(out['gx'], 0, places=12)
        self.assertAlmostEqual(out['gy'], 1, places=12)
        self.assertAlmostEqual(rpy(out)[2], -90)
        self.assertAlmostEqual(math.hypot(out['qx'], out['qy'], out['qz'], out['qw']), 1.02)


if __name__ == '__main__':
    unittest.main()
