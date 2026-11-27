"""Offline IMU evaluation. Standard-library only; no ROS or hardware imports."""
import csv
import math
import statistics as st

FIELDS = ['seq', 'recv_s', 'source_s', 'tick', 'qx', 'qy', 'qz', 'qw',
          'gx', 'gy', 'gz', 'ax', 'ay', 'az']
DEFAULT_LIMITS = dict(max_gap_s=0.1, max_rate_error_fraction=0.15,
                      max_gyro_noise_dps=0.3, max_acc_norm_noise_m_s2=0.15,
                      max_yaw_noise_deg=0.5, max_yaw_drift_deg_min=1.0,
                      max_gyro_bias_dps=3.0, max_rotation_error_deg=5.0)


def percentile(values, p):
    if not values:
        return None
    values = sorted(values)
    index = (len(values) - 1) * p
    low, high = math.floor(index), math.ceil(index)
    return values[low] + (values[high] - values[low]) * (index - low)


def stats(values):
    if not values:
        return dict(mean=None, std=None, min=None, max=None, p95=None)
    return dict(mean=st.mean(values), std=st.stdev(values) if len(values) > 1 else 0.0,
                min=min(values), max=max(values), p95=percentile(values, 0.95))


def wrap(angle):
    return (angle + 180.0) % 360.0 - 180.0


def unwrap(angles):
    if not angles:
        return []
    result = [angles[0]]
    for old, new in zip(angles, angles[1:]):
        result.append(result[-1] + wrap(new - old))
    return result


def rpy(row):
    x, y, z, w = (row[k] for k in ('qx', 'qy', 'qz', 'qw'))
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('invalid quaternion')
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return [math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))),
            math.degrees(math.asin(max(-1.0, min(1.0, 2*(w*y-z*x))))),
            math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))]


def valid(row):
    return (all(math.isfinite(row[k]) for k in FIELDS if k not in ('tick', 'source_s'))
            and math.hypot(*(row[k] for k in ('qx', 'qy', 'qz', 'qw'))) > 1e-12)


def read_csv(path):
    rows = []
    with open(path, newline='') as stream:
        reader = csv.DictReader(stream)
        if not set(FIELDS).issubset(reader.fieldnames or []):
            raise ValueError('CSV columns do not match imu_upper_backup schema')
        for line, raw in enumerate(reader, 2):
            try:
                row = {k: float(raw[k]) if raw[k] else math.nan for k in FIELDS}
                if raw['tick']:
                    row['tick'] = int(raw['tick'])
                rows.append(row)
            except (TypeError, ValueError) as error:
                raise ValueError(f'CSV line {line}: {error}') from error
    return rows


def tick_events(rows):
    ticks = [row['tick'] for row in rows if math.isfinite(row['tick'])]
    duplicates = resets = wraps = 0
    for a, b in zip(ticks, ticks[1:]):
        delta = (int(b) - int(a)) & 0xffffffff
        if delta == 0:
            duplicates += 1
        elif delta >= 0x80000000:
            resets += 1
        elif b < a:
            wraps += 1
    return dict(observed=len(ticks), duplicates=duplicates, resets=resets, wraps=wraps)


def timing(times, expected_hz=0.0, gap_s=0.1):
    dt = [b-a for a, b in zip(times, times[1:])]
    positive = [d for d in dt if d > 0]
    duration = times[-1]-times[0] if len(times) > 1 else 0
    missing = (sum(max(0, round(d*expected_hz)-1) for d in positive)
               if expected_hz > 0 else None)
    return dict(duration_s=duration, average_hz=(len(times)-1)/duration if duration > 0 else None,
                period_ms=stats([d*1000 for d in positive]),
                duplicate_timestamps=sum(d == 0 for d in dt), backwards=sum(d < 0 for d in dt),
                gaps=sum(d > gap_s for d in dt), largest_gap_s=max(positive, default=0),
                estimated_unobserved_samples=missing)


def slope(times, values):
    if len(times) < 2:
        return None
    origin = times[0]
    x = [t-origin for t in times]
    mx, my = st.mean(x), st.mean(values)
    denom = sum((v-mx)**2 for v in x)
    return sum((a-mx)*(b-my) for a, b in zip(x, values))/denom if denom else None


def calibration(rows, seconds=5.0):
    """A single stationary pose calibrates gyro bias, NOT accelerometer scale/bias."""
    if not rows:
        return None, 'no valid samples'
    start = rows[0]['recv_s']
    window = [r for r in rows if r['recv_s']-start <= seconds]
    if len(window) < 20 or window[-1]['recv_s']-start < 0.9*seconds:
        return None, f'need at least {seconds:g} seconds and 20 samples for calibration'
    angles = unwrap([rpy(r)[2] for r in window])
    gyro_norm = [math.degrees(math.hypot(*(r[k] for k in ('gx', 'gy', 'gz')))) for r in window]
    acc_norm = [math.hypot(*(r[k] for k in ('ax', 'ay', 'az'))) for r in window]
    if (max(angles)-min(angles) > 2 or percentile(gyro_norm, .95) > 3 or
            st.stdev(acc_norm) > .15 or not 7.8 < st.mean(acc_norm) < 11.8):
        return None, 'initial calibration window is not sufficiently quiet; keep IMU stationary'
    return dict(schema=1, kind='single_pose_gyro_bias', sample_count=len(window),
                duration_s=window[-1]['recv_s']-start,
                gyro_bias_rad_s=[st.mean(r[k] for r in window) for k in ('gx', 'gy', 'gz')],
                yaw_reference_deg=wrap(st.mean(angles)),
                acceleration_reference_m_s2=[st.mean(r[k] for r in window) for k in ('ax', 'ay', 'az')],
                notes='Acceleration reference includes gravity; do not subtract it as sensor bias. '
                      'Gyro correction does not change the sensor quaternion/yaw.'), None


def evaluate(rows, mode='stationary', warmup_s=5.0, expected_hz=0.0,
             reference_turn_deg=None, calibration_s=5.0, limits=None):
    limits = {**DEFAULT_LIMITS, **(limits or {})}
    if not rows:
        raise ValueError('no samples recorded')
    first = rows[0]['recv_s']
    selected = [r for r in rows if math.isfinite(r['recv_s']) and r['recv_s']-first >= warmup_s]
    clean = [r for r in selected if valid(r)]
    if len(clean) < 2:
        raise ValueError('not enough valid samples after warmup')
    recv = [r['recv_s'] for r in clean]
    sources = [r['source_s'] for r in clean]
    has_source = all(math.isfinite(t) for t in sources)
    host_timing = timing(recv, expected_hz, limits['max_gap_s'])
    source_timing = timing(sources, expected_hz, limits['max_gap_s']) if has_source else None
    ticks = tick_events(selected)
    yaw = unwrap([rpy(r)[2] for r in clean])
    discontinuities = sum(abs(b-a) > max(10.0, 720.0*max(0.0, t1-t0))
                          for a, b, t0, t1 in zip(yaw, yaw[1:], recv, recv[1:]))
    continuity = not (ticks['resets'] or ticks['duplicates'] or discontinuities or
                      host_timing['backwards'] or host_timing['largest_gap_s'] > .5 or
                      (source_timing and (source_timing['backwards'] or source_timing['duplicate_timestamps'])))
    gyro = {axis: stats([math.degrees(r[key]) for r in clean])
            for axis, key in zip('xyz', ('gx', 'gy', 'gz'))}
    acc = {axis: stats([r[key] for r in clean]) for axis, key in zip('xyz', ('ax', 'ay', 'az'))}
    norm = stats([math.hypot(*(r[k] for k in ('ax', 'ay', 'az'))) for r in clean])
    norms_q = [abs(math.hypot(*(r[k] for k in ('qx', 'qy', 'qz', 'qw')))-1) for r in clean]
    checks = []

    def check(name, value, limit, passed):
        checks.append(dict(name=name, value=value, limit=limit,
                           status='not_assessed' if passed is None else 'pass' if passed else 'fail'))

    check('invalid_samples', len(selected)-len(clean), 0, len(selected) == len(clean))
    check('quaternion_norm_error', max(norms_q), .05, max(norms_q) <= .05)
    check('timestamp_and_yaw_continuity', dict(ticks=ticks, yaw_jumps=discontinuities), 0, continuity)
    check('host_gaps', host_timing['gaps'], limits['max_gap_s'], host_timing['gaps'] == 0)
    rate = (source_timing or host_timing)['average_hz']
    check('sample_rate', rate, expected_hz or None,
          abs(rate/expected_hz-1) <= limits['max_rate_error_fraction'] if expected_hz and rate else None)
    calibrated = None
    calibration_error = None
    stationary = rotation = None
    duration = host_timing['duration_s']
    min_duration = 30.0 if mode == 'stationary' else 10.0 if mode == 'rotation' else 5.0
    check('minimum_evaluation_duration_s', duration, min_duration, duration >= min_duration)
    if mode == 'stationary':
        calibrated, calibration_error = calibration(clean, calibration_s)
        fit = slope(recv, yaw) if continuity else None
        residual = ([y-(yaw[0] + fit*(t-recv[0])) for t, y in zip(recv, yaw)] if fit is not None else [])
        # Fit slope represents total observed heading drift, including internal sensor corrections.
        stationary = dict(yaw_change_deg=yaw[-1]-yaw[0] if continuity else None,
                          yaw_drift_deg_min=fit*60 if fit is not None else None,
                          yaw_peak_to_peak_deg=max(yaw)-min(yaw) if continuity else None,
                          yaw_detrended_noise_deg=stats(residual)['std'],
                          accelerometer_norm_m_s2=norm,
                          gravity_norm_error_m_s2=norm['mean']-9.80665,
                          gravity_error_is_sensor_bias=False)
        check('stationary_calibration', calibration_error or 'quiet initial window', None,
              calibrated is not None)
        drift = stationary['yaw_drift_deg_min']
        check('yaw_drift_deg_min', drift, limits['max_yaw_drift_deg_min'],
              abs(drift) <= limits['max_yaw_drift_deg_min'] if drift is not None else None)
        noise = stationary['yaw_detrended_noise_deg']
        check('yaw_noise_deg', noise, limits['max_yaw_noise_deg'],
              noise <= limits['max_yaw_noise_deg'] if noise is not None else None)
        for axis in 'xyz':
            check('gyro_'+axis+'_noise_dps', gyro[axis]['std'], limits['max_gyro_noise_dps'],
                  gyro[axis]['std'] <= limits['max_gyro_noise_dps'])
            check('gyro_'+axis+'_mean_dps', gyro[axis]['mean'], limits['max_gyro_bias_dps'],
                  abs(gyro[axis]['mean']) <= limits['max_gyro_bias_dps'])
        check('acc_norm_noise_m_s2', norm['std'], limits['max_acc_norm_noise_m_s2'],
              norm['std'] <= limits['max_acc_norm_noise_m_s2'])
    elif mode == 'rotation':
        if reference_turn_deg is None or not math.isfinite(reference_turn_deg) or reference_turn_deg == 0:
            raise ValueError('rotation mode requires a nonzero physical --reference-turn-deg')
        start_idx = [i for i, t in enumerate(recv) if t-recv[0] <= 1.0]
        end_idx = [i for i, t in enumerate(recv) if recv[-1]-t <= 1.0]
        endpoints = []
        for indexes in (start_idx, end_idx):
            gyro_norms = [math.degrees(math.hypot(*(clean[i][k] for k in ('gx', 'gy', 'gz')))) for i in indexes]
            endpoints.append(dict(yaw_std_deg=stats([yaw[i] for i in indexes])['std'],
                                  gyro_norm_p95_dps=percentile(gyro_norms, .95)))
        endpoint_quiet = all(e['yaw_std_deg'] < .5 and e['gyro_norm_p95_dps'] < 3 for e in endpoints)
        turn = (st.mean(yaw[i] for i in end_idx)-st.mean(yaw[i] for i in start_idx)) if continuity else None
        usable_turn = turn if endpoint_quiet else None
        rotation = dict(reference_turn_deg=reference_turn_deg, measured_turn_deg=usable_turn,
                        observed_turn_deg=turn,
                        turn_error_deg=usable_turn-reference_turn_deg if usable_turn is not None else None,
                        return_error_deg=wrap(usable_turn) if usable_turn is not None else None,
                        endpoints=endpoints, physical_reference_required=True)
        check('rotation_endpoints_quiet', endpoints, 'hold still at start/end', endpoint_quiet)
        check('rotation_error_deg', rotation['turn_error_deg'], limits['max_rotation_error_deg'],
              abs(rotation['turn_error_deg']) <= limits['max_rotation_error_deg'] if usable_turn is not None else None)
    failed = [c['name'] for c in checks if c['status'] == 'fail']
    insufficient = duration < min_duration or (mode == 'rotation' and not endpoint_quiet)
    verdict = 'inconclusive' if insufficient else 'needs_attention' if failed else 'within_limits_for_observed_metrics'
    return dict(schema=1, mode=mode, verdict=verdict, checks=checks, failed_checks=failed,
                samples_total=len(rows), samples_evaluated=len(clean), invalid_samples=len(selected)-len(clean),
                warmup_s=warmup_s, expected_hz=expected_hz or None,
                host_timing=host_timing, source_timing=source_timing, raw_ticks=ticks,
                timing_basis='source timestamp' if has_source else 'host receive time; not sensor sampling clock',
                gyro_dps=gyro, acceleration_m_s2=acc, stationary=stationary, rotation=rotation,
                calibration=calibrated, calibration_error=calibration_error, limits=limits,
                notes=['Thresholds are editable engineering defaults, not manufacturer specifications.',
                       'This is an IMU evaluation, not an XY localization accuracy certification.',
                       'Host receive time includes SDK buffering/transport scheduling.',
                       'Estimated unobserved samples are not a proven hardware packet-loss count.',
                       'Yaw reset, missing turns during a gap, or sensor restart can invalidate heading continuity.'])
