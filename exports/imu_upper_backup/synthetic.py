"""Deterministic synthetic examples. Never presented as measured hardware data."""
import argparse
import csv
import math
import random

from evaluation import FIELDS


def dataset(mode='stationary', seconds=65, hz=100, drift_dps=.002):
    randomizer = random.Random(42)
    rows = []
    for i in range(round(seconds*hz)+1):
        t = i/hz
        if mode == 'rotation':
            fraction = max(0.0, min(1.0, (t-7)/15))
            angle = 180*(1-math.cos(math.pi*fraction))
            rate = 180*math.pi/15*math.sin(math.pi*fraction) if 0 < fraction < 1 else 0
        else:
            angle, rate = drift_dps*t, 0
        yaw = math.radians(170+angle+randomizer.gauss(0, .008))
        rows.append(dict(zip(FIELDS, [i+1, 1000+t, 500+t, i*10,
            0, 0, math.sin(yaw/2), math.cos(yaw/2),
            math.radians(.01+randomizer.gauss(0, .005)),
            math.radians(-.02+randomizer.gauss(0, .005)),
            math.radians(rate+.02+randomizer.gauss(0, .005)),
            randomizer.gauss(0, .015), randomizer.gauss(0, .015),
            -9.80665+randomizer.gauss(0, .015)])))
    return rows


def create_demo(root, analyze):
    for mode, seconds in (('stationary', 65), ('rotation', 25)):
        folder = root/('synthetic_'+mode)
        folder.mkdir(parents=True, exist_ok=True)
        rows = dataset(mode, seconds)
        with (folder/'samples.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader(); writer.writerows(rows)
        args = argparse.Namespace(mode=mode, warmup=5, expected_hz=100, reference_turn_deg=360,
                                  calibration_seconds=5, limits=None)
        analyze(rows, args, folder, dict(source='SYNTHETIC example, NOT hardware', configured_hz=100,
                                        frame_transform=dict(mount_rpy_deg=[0, 0, 0], quaternion_inverse=False)))
