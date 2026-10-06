"""Offline deadzone/protocol checks. No camera, model, serial device or ROS is opened."""
import ast
import math
import os
from pathlib import Path
import struct
import threading
import time
from types import SimpleNamespace
import unittest
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent


def load_classes(filename, globals_, names):
    tree = ast.parse((ROOT/filename).read_text(encoding='utf-8'), feature_version=(3, 8))
    nodes = [n for n in tree.body if isinstance(n, (ast.Assign, ast.ClassDef))
             and (not hasattr(n, 'name') or n.name in names)]
    nodes = [n for n in nodes if not isinstance(n, ast.Assign)
             or all(isinstance(t, ast.Name) and t.id not in
                    {'SCRIPT_DIR', 'PROJECT_DIR', 'WS_DIR'} for t in n.targets)]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), filename, 'exec'), globals_)
    return globals_


g = load_classes('test_ring_place_grab.py', {
    'time': time, 'math': math, 'os': os, 'cv2': cv2, 'np': np,
    'clamp_int16': lambda value: max(-32768, min(32767, int(round(value)))),
}, {'RingPlaceGrabTest'})
proto_g = load_classes('original_agv_vision_serial_protocol.py', {
    'struct': struct, 'threading': threading, 'time': time,
    'serial': SimpleNamespace(SerialException=OSError),
}, {'STM32Protocol'})
coord_g = load_classes('original_agv_vision_coord_converter.py', {'cv2': cv2, 'np': np}, {'CoordConverter'})
Controller = g['RingPlaceGrabTest']
Protocol = proto_g['STM32Protocol']


class FakePort:
    is_open = True

    def __init__(self):
        self.frames = []
        self.fail = False
        self.fail_after = None
        self.ack_select = False
        self.protocol = None

    def write(self, data):
        if self.fail or (self.fail_after is not None and len(self.frames) >= self.fail_after):
            raise OSError('simulated write failure')
        self.frames.append(bytes(data))
        if self.ack_select and data[1] == 0x42:
            self.protocol.is_crane_done = True
        return len(data)

    def flush(self):
        pass


def controller():
    obj = Controller.__new__(Controller)
    obj.args = SimpleNamespace(timeout=0.0, select_repeat=10, smooth_alpha=0.4)
    obj.ros_pub = None
    obj.detector = SimpleNamespace(reset_stability=lambda: None)
    k = g['INTRINSICS'][640]
    obj.converter = coord_g['CoordConverter'](fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'], dist_coeffs=k['dist'])
    obj.stm32 = Protocol()
    obj.stm32._serial = FakePort()
    obj.stm32._serial.protocol = obj.stm32
    obj.stm32._connected = True
    obj.phase = g['PHASE_GRAB']
    obj.target_ring = 3
    obj.place_idx = obj.grab_idx = obj.place_count = obj.grab_count = 0
    obj.cc_count = obj.raw_count = obj.select_count = 0
    obj.dz_center, obj.dz_size, obj.dz_frames_required = (12.0, -50.0), (6.0, 4.0), 3
    obj._offline_simulation = False
    obj._reset_ring_state()
    return obj


XYZ = (12, -50, 500)


def material(obj, dx=0.0, dy=0.0, color=1, xyz=XYZ):
    px, py = obj._grab_deadzone_px(xyz[2])
    return {'cx': px+dx, 'cy': py+dy, 'color_id': color, 'box': (px-25, py-25, px+25, py+25)}


def frames(obj, code):
    return [f for f in obj.stm32._serial.frames if f[1] == code]


def enter_wait(obj):
    for _ in range(obj.dz_frames_required):
        obj.step_grab(material(obj), XYZ)
    assert obj._grab_state == g['GRAB_WAIT']


class RingFlowChecks(unittest.TestCase):
    def test_raw_stream_outside_deadzone_never_triggers(self):
        obj = controller()
        for _ in range(8):
            obj.step_grab(material(obj, dx=10), XYZ)
        self.assertEqual(len(frames(obj, 0x33)), 8)
        self.assertEqual(struct.unpack('<hhh', frames(obj, 0x33)[0][2:8]), XYZ)
        self.assertFalse(frames(obj, 0x31) or frames(obj, 0x42) or frames(obj, 0x44))
        self.assertEqual(obj._dz_count, 0)

    def test_deadzone_triggers_without_any_alignment_feedback(self):
        obj = controller()
        for _ in range(2):
            obj.step_grab(material(obj), XYZ)
            self.assertEqual(frames(obj, 0x42), [])
        obj.step_grab(material(obj), XYZ)
        self.assertEqual(len(frames(obj, 0x42)), 10)
        self.assertEqual(obj._grab_state, g['GRAB_WAIT'])
        self.assertEqual(obj.grab_count, 0)

    def test_one_feedback_per_grab_advances_321(self):
        obj = controller()
        for expected in (3, 2, 1):
            self.assertEqual(obj.target_ring, expected)
            enter_wait(obj)
            count = len(obj.stm32._serial.frames)
            obj.step_grab(material(obj), XYZ)
            self.assertEqual(len(obj.stm32._serial.frames), count)
            obj.stm32.is_crane_done = True
            obj.step_grab(None, None)
            self.assertEqual(obj.grab_count, 4-expected)
        self.assertEqual([f[2] for f in frames(obj, 0x42)], [3]*10+[2]*10+[1]*10)
        self.assertEqual(obj.phase, g['PHASE_DONE'])

    def test_deadzone_count_requires_consecutive_frames(self):
        obj = controller()
        for separator in ('outside', 'missing', 'color'):
            obj._reset_ring_state()
            obj.step_grab(material(obj), XYZ)
            obj.step_grab(material(obj), XYZ)
            if separator == 'outside':
                obj.step_grab(material(obj, dy=3), XYZ)
            elif separator == 'missing':
                obj.step_grab(None, None)
            else:
                obj.step_grab(material(obj, color=2), XYZ)
                self.assertEqual(obj._dz_count, 1)
                obj.step_grab(material(obj), XYZ)
                self.assertEqual(obj._dz_count, 1)
            self.assertEqual(frames(obj, 0x42), [])

    def test_deadzone_projection_and_inclusive_pixel_boundaries(self):
        obj = controller()
        self.assertTrue(obj._grab_in_deadzone_px(material(obj, dx=3, dy=2), XYZ))
        self.assertFalse(obj._grab_in_deadzone_px(material(obj, dx=3.01), XYZ))
        self.assertFalse(obj._grab_in_deadzone_px(material(obj, dy=2.01), XYZ))
        px, py = obj._grab_deadzone_px(XYZ[2])
        ux, uy = obj.converter.undistort_point(px, py)
        self.assertAlmostEqual((ux-obj.converter.cx)*500/obj.converter.fx, 12, places=4)
        self.assertAlmostEqual((uy-obj.converter.cy)*500/obj.converter.fy, -50, places=4)
        self.assertIsNone(obj._grab_deadzone_px(0))
        self.assertIsNone(obj._grab_deadzone_px(math.nan))

    def test_unfiltered_detection_decides_trigger(self):
        obj = controller()
        obj.step_grab(material(obj), XYZ)
        obj.step_grab(material(obj), XYZ)
        # Even though EMA remains near the old coordinate, the current pixel is outside.
        obj.step_grab(material(obj, dx=15), (12.1, -50, 500))
        self.assertEqual(obj._dz_count, 0)
        self.assertEqual(frames(obj, 0x42), [])

    def test_feedback_before_select_is_ignored_even_after_stream_started(self):
        obj = controller()
        obj.step_grab(material(obj, dx=10), XYZ)
        obj.stm32.is_crane_done = True
        obj.step_grab(material(obj, dx=10), XYZ)
        self.assertEqual(obj._grab_state, g['GRAB_ALIGN'])
        self.assertEqual(obj.grab_count, 0)
        self.assertFalse(obj.stm32.is_crane_done)
        self.assertEqual(frames(obj, 0x42), [])

    def test_missing_or_invalid_material_does_not_stream_old_coordinates(self):
        obj = controller()
        obj.step_grab(material(obj), XYZ)
        for mat, xyz in ((None, None), (material(obj), (0,0,0)), (material(obj), (math.nan,0,10))):
            obj.step_grab(mat, xyz)
            self.assertEqual(obj._dz_count, 0)
            self.assertIsNone(obj.last_mm)
        self.assertEqual(len(frames(obj, 0x33)), 1)

    def test_failed_raw_write_does_not_trigger(self):
        obj = controller()
        obj.stm32._serial.fail = True
        for _ in range(4):
            obj.step_grab(material(obj), XYZ)
        self.assertEqual(obj._grab_state, g['GRAB_ALIGN'])
        self.assertEqual(obj.raw_count, 0)
        self.assertFalse(obj._trig_sent)

    def test_failed_select_rechecks_vision_when_reconnected(self):
        obj = controller()
        # Third RAWDATA succeeds, SELECT fails.
        obj.stm32._serial.fail_after = 3
        for _ in range(3):
            obj.step_grab(material(obj), XYZ)
        self.assertEqual(obj._grab_state, g['GRAB_ALIGN'])
        self.assertFalse(obj._trig_sent)
        obj.stm32._serial.fail_after = None
        obj.stm32._connected = True
        obj.step_grab(None, None)
        self.assertEqual(obj._dz_count, 0)
        enter_wait(obj)
        self.assertEqual(len(frames(obj, 0x42)), 10)

    def test_partial_select_and_fast_feedback_are_not_retriggered_or_lost(self):
        obj = controller()
        obj.stm32._serial.fail_after = 4  # Three RAWDATA, one SELECT succeeds.
        obj.stm32._serial.ack_select = True
        enter_wait(obj)
        self.assertEqual(len(frames(obj, 0x42)), 1)
        self.assertTrue(obj.stm32.is_crane_done)
        obj.stm32._serial.fail_after = None
        obj.stm32._connected = True
        obj.step_grab(None, None)
        self.assertEqual(obj.grab_count, 1)
        self.assertEqual(obj.target_ring, 2)
        self.assertEqual(len(frames(obj, 0x42)), 1)
        self.assertEqual(obj._dz_count, 0)

    def test_packets_and_xor_use_existing_serial_encoder(self):
        obj = controller()
        obj._send_rawdata_grab(3, *XYZ)
        self.assertEqual(frames(obj, 0x33)[0], bytes.fromhex('39 33 0c 00 ce ff f4 01 fb ff'))
        for rid, check in ((3,0x41), (2,0x40), (1,0x43)):
            obj._send_select_ring_grab(rid)
            self.assertEqual(frames(obj,0x42)[-1], bytes([0x39,0x42,rid,0,0,0,0,0,check,0xff]))
        for packet in obj.stm32._serial.frames:
            self.assertEqual(packet[8], Protocol._calc_xor(packet[1:8]))

    def test_timeout_only_applies_after_action_trigger(self):
        obj = controller()
        obj.args.timeout = .01
        for _ in range(5):
            obj.step_grab(material(obj, dx=10), XYZ)
        self.assertIsNone(obj._send_t0)
        self.assertEqual(obj.phase, g['PHASE_GRAB'])
        enter_wait(obj)
        obj._send_t0 = time.time()-1
        obj.step_grab(None, None)
        self.assertEqual(obj.phase, g['PHASE_DONE'])
        self.assertEqual(obj.grab_count, 0)

    def test_offline_key_cannot_skip_deadzone_and_needs_one_completion(self):
        obj = controller()
        self.assertFalse(obj._simulate_crane_done())  # Connected: ignore key.
        obj.stm32._connected = False
        obj.step_grab(material(obj, dx=10), XYZ)
        self.assertFalse(obj._simulate_crane_done())
        for _ in range(3):
            obj.step_grab(material(obj), XYZ)
        self.assertTrue(obj._simulate_crane_done())
        obj.step_grab(None, None)
        self.assertEqual(obj.grab_count, 1)
        self.assertEqual(obj.target_ring, 2)
        self.assertEqual(obj.stm32._serial.frames, [])

    def test_bottom_material_selection_and_smoothing(self):
        obj = controller()
        materials = [dict(material(obj), cy=90, box=1), dict(material(obj), cy=150, box=2),
                     dict(material(obj), cy=180, box=3)]
        values = {1: XYZ, 2: (20,30,400), 3: (0,0,0)}
        obj.material_detector = SimpleNamespace(detect_all=lambda f: materials,
                                               box_width_to_mm=lambda box, conv: values[box])
        mat,xyz = obj._grab_target(None)
        self.assertEqual(mat['cy'],150)
        self.assertEqual(xyz,(20,30,400))
        self.assertEqual(obj._smooth_grab_xyz(1,(0,0,100)),(0,0,100))
        self.assertEqual(obj._smooth_grab_xyz(1,(10,20,200)),(4,8,140))
        self.assertEqual(obj._smooth_grab_xyz(2,(10,20,200)),(10,20,200))

    def test_placement_detection_and_commands_remain_unchanged(self):
        def methods(name):
            tree = ast.parse((ROOT/name).read_text(encoding='utf-8'))
            cls = next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RingPlaceGrabTest')
            return {n.name:n for n in cls.body if isinstance(n,ast.FunctionDef)}
        old,new = methods('original_test_test_ring_place_grab.py'),methods('test_ring_place_grab.py')
        for name in ('_send_crane_place','_send_circle_centre','_detect_slots','_target_xy',
                     '_in_deadzone_px','_dz_center_px'):
            self.assertEqual(ast.dump(old[name]),ast.dump(new[name]),name)

    def test_complete_place_grab_round_uses_exactly_six_completion_events(self):
        obj = controller()
        obj.phase, obj.target_ring = g['PHASE_PLACE'],1
        def stream(result,slot):
            obj._dz_count += 1
            obj._send_circle_centre(0,0,obj.target_ring,1)
            return (12,-50)
        obj._stream_align = stream
        obj.stm32.is_crane_done = True  # Stale event before first trigger must not advance.
        obj.step_place({}, {})
        self.assertEqual(obj.place_count,0)
        for rid in (1,2,3):
            while not obj._trig_sent:
                obj.step_place({}, {})
            obj.stm32.is_crane_done = True
            obj.step_place({}, {})
            self.assertEqual(obj.place_count,rid)
        self.assertEqual(len(frames(obj,0x44)),3)
        self.assertTrue(all(f[2] == 0 for f in frames(obj,0x44)))
        for rid in (3,2,1):
            enter_wait(obj)
            obj.stm32.is_crane_done = True
            obj.step_grab(None,None)
        self.assertEqual((obj.place_count,obj.grab_count),(3,3))
        self.assertEqual(obj.phase,g['PHASE_DONE'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
