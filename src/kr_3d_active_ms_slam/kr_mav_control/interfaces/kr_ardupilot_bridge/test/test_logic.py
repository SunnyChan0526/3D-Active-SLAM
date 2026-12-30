#!/usr/bin/env python3
"""Unit tests for the bridge decision logic (no ROS needed).
Run: python3 test/test_logic.py"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from kr_ardupilot_bridge.logic import (Limits, decide, type_mask, vins_to_fcu,  # noqa: E402
                                       IGNORE_YAW_RATE, IGNORE_VX, IGNORE_AFX)

LIM = Limits([-3, -3, 0], [3, 3, 1.5], max_speed=0.5, max_accel=1.0, max_jump=1.0,
             cmd_timeout=0.2, vision_timeout=0.3)


def cmd(pos=(0.5, 0.5, 1.0), vel=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 0.0), yaw=0.3):
    return {'pos': pos, 'vel': vel, 'acc': acc, 'yaw': yaw}


class DecideTest(unittest.TestCase):
    def test_ok(self):
        t, r = decide(10.0, cmd(), 9.95, (0.4, 0.4, 1.0), 9.95, LIM)
        self.assertEqual(r, 'ok')
        self.assertEqual(t['pos'], (0.5, 0.5, 1.0))
        self.assertEqual(t['yaw'], 0.3)

    def test_no_cmd_or_vision(self):
        self.assertIsNone(decide(10.0, None, None, (0, 0, 1), 10.0, LIM)[0])
        self.assertIsNone(decide(10.0, cmd(), 10.0, None, None, LIM)[0])

    def test_stale(self):
        self.assertIn('position_cmd stale', decide(10.0, cmd(), 9.7, (0.4, 0.4, 1), 10.0, LIM)[1])
        self.assertIn('vision stale', decide(10.0, cmd(), 10.0, (0.4, 0.4, 1), 9.6, LIM)[1])

    def test_geofence(self):
        t, r = decide(10.0, cmd(pos=(0.5, 3.2, 1.0)), 10.0, (0.5, 2.9, 1.0), 10.0, LIM)
        self.assertIsNone(t)
        self.assertIn('outside geofence', r)
        self.assertIsNone(decide(10.0, cmd(pos=(0, 0, -0.1)), 10.0, (0, 0, 0), 10.0, LIM)[0])

    def test_jump(self):
        t, r = decide(10.0, cmd(pos=(2.0, 0.5, 1.0)), 10.0, (0.5, 0.5, 1.0), 10.0, LIM)
        self.assertIsNone(t)
        self.assertIn('from vehicle', r)

    def test_speed_and_accel_clamped(self):
        t, _ = decide(10.0, cmd(vel=(3.0, 4.0, 0.0), acc=(0.0, 0.0, 2.0)), 10.0, (0.5, 0.5, 1.0), 10.0, LIM)
        self.assertAlmostEqual((t['vel'][0] ** 2 + t['vel'][1] ** 2) ** 0.5, 0.5)
        self.assertAlmostEqual(t['vel'][0] / t['vel'][1], 0.75)
        self.assertAlmostEqual(t['acc'][2], 1.0)

    def test_non_finite(self):
        self.assertIsNone(decide(10.0, cmd(yaw=float('nan')), 10.0, (0.5, 0.5, 1.0), 10.0, LIM)[0])

    def test_required_mode(self):
        args = (10.0, cmd(), 10.0, (0.4, 0.4, 1.0), 10.0, LIM)
        t, r = decide(*args, mode='LOITER', required_mode='GUIDED')
        self.assertIsNone(t)
        self.assertIn('not GUIDED', r)
        self.assertIsNone(decide(*args, mode='', required_mode='GUIDED')[0])
        self.assertEqual(decide(*args, mode='GUIDED', required_mode='GUIDED')[1], 'ok')
        self.assertEqual(decide(*args, mode='LOITER')[1], 'ok')   # no requirement

    def test_type_mask(self):
        m = type_mask(True, False)
        self.assertTrue(m & IGNORE_YAW_RATE)
        self.assertFalse(m & IGNORE_VX)
        self.assertTrue(m & IGNORE_AFX)
        self.assertTrue(type_mask(False, False) & IGNORE_VX)
        self.assertFalse(type_mask(True, True) & IGNORE_AFX)


class VinsToFcuTest(unittest.TestCase):
    def test_identity(self):
        t = vins_to_fcu(cmd(pos=(1, 2, 3), vel=(0.1, 0, 0)), (0, 0, 0), 0.0)
        for a, b in zip(t['pos'], (1, 2, 3)):
            self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(t['yaw'], 0.3)

    def test_rotation_and_translation(self):
        # VINS x = camera right at take-off; here it points north (ENU +y): origin_yaw = 90 deg.
        t = vins_to_fcu(cmd(pos=(1.0, 0.0, 1.0), vel=(0.0, 0.5, 0.0), yaw=0.0),
                        (10.0, -5.0, 0.2), math.pi / 2)
        for a, b in zip(t['pos'], (10.0, -4.0, 1.2)):
            self.assertAlmostEqual(a, b)
        for a, b in zip(t['vel'], (-0.5, 0.0, 0.0)):
            self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(t['yaw'], math.pi / 2)

    def test_yaw_wraps(self):
        t = vins_to_fcu(cmd(yaw=3.0), (0, 0, 0), 1.0)
        self.assertAlmostEqual(t['yaw'], 4.0 - 2 * math.pi)

    def test_camera_offset_removed(self):
        # Camera 0.2 m ahead of the centre, vehicle facing ENU +y: vehicle is 0.2 m south of the camera.
        t = vins_to_fcu(cmd(pos=(0, 0, 1), yaw=math.pi / 2), (0, 0, 0), 0.0, (0.2, 0.0, 0.05))
        for a, b in zip(t['pos'], (0.0, -0.2, 0.95)):
            self.assertAlmostEqual(a, b)

    def test_matches_fcu_odom_as_vins(self):
        # fcu_odom_as_vins: p_vins = Rz(-yaw0) (p_cam - p0). Round trip must give p_cam back.
        yaw0, p0, p_cam = 0.7, (3.0, 4.0, 0.5), (5.0, 1.0, 2.0)
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        d = [p_cam[i] - p0[i] for i in range(3)]
        p_vins = (c * d[0] - s * d[1], s * d[0] + c * d[1], d[2])
        t = vins_to_fcu(cmd(pos=p_vins), p0, yaw0)
        for a, b in zip(t['pos'], p_cam):
            self.assertAlmostEqual(a, b)


if __name__ == '__main__':
    unittest.main()
