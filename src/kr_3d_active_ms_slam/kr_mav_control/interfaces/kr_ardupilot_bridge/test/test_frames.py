#!/usr/bin/env python3
"""Unit tests for the VINS -> vehicle body frame conversion (no ROS needed).
Run: python3 test/test_frames.py"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from kr_ardupilot_bridge import frames  # noqa: E402

OPT = frames.sensor_from_flu('optical')


def euler(q):
    m = frames.quat_to_matrix(*q)
    roll = math.atan2(m[2][1], m[2][2])
    pitch = -math.asin(max(-1.0, min(1.0, m[2][0])))
    return roll, pitch, math.atan2(m[1][0], m[0][0])


def optical_pose(roll, pitch, yaw, mount=(0.0, 0.0, 0.0)):
    """Quaternion VINS would report for a vehicle at (roll, pitch, yaw) with the camera mounted at mount."""
    r_w_body = frames.rpy_matrix(roll, pitch, yaw)
    r_sensor_flu = frames.sensor_from_flu('optical', mount)
    return frames.matrix_to_quat(frames.matmul(r_w_body, frames.transpose(r_sensor_flu)))


class FramesTest(unittest.TestCase):
    def assertAngles(self, got, want):
        for g, w in zip(got, want):
            self.assertAlmostEqual(math.remainder(g - w, 2 * math.pi), 0.0, places=6)

    def test_level_camera_facing_east(self):
        # optical x (right) = south, y (down) = -up, z (forward) = east
        r_w_opt = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
        q = frames.matrix_to_quat(r_w_opt)
        self.assertAngles(euler(q)[:1], (-math.pi / 2,))  # what the raw VINS topic shows: roll -90
        body = frames.to_body(q, OPT)
        self.assertAngles(euler(body), (0.0, 0.0, 0.0))

    def test_raw_optical_yaw_is_off_by_90(self):
        # The bug this module fixes: the planner's yaw (heading of body x) on raw VINS.
        q = optical_pose(0.0, 0.0, 0.7)
        self.assertAlmostEqual(frames.yaw_of(q), 0.7 - math.pi / 2, places=6)
        self.assertAlmostEqual(frames.yaw_of(frames.to_body(q, OPT)), 0.7, places=6)

    def test_attitudes_round_trip(self):
        for rpy in ((0.1, -0.2, 2.5), (-0.3, 0.25, -1.0), (0.0, 0.0, math.pi - 0.01)):
            body = frames.to_body(optical_pose(*rpy), OPT)
            self.assertAngles(euler(body), rpy)

    def test_tilted_mount(self):
        mount = (0.0, math.radians(15), 0.0)
        q = optical_pose(0.05, -0.1, 1.2, mount)
        body = frames.to_body(q, frames.sensor_from_flu('optical', mount))
        self.assertAngles(euler(body), (0.05, -0.1, 1.2))
        # Ignoring the tilt leaves a 15 deg pitch error.
        wrong = frames.to_body(q, OPT)
        self.assertGreater(abs(euler(wrong)[1] - (-0.1)), math.radians(10))

    def test_flu_passthrough(self):
        q = frames.matrix_to_quat(frames.rpy_matrix(0.1, 0.2, 0.3))
        body = frames.to_body(q, frames.sensor_from_flu('flu'))
        for a, b in zip(q, body):
            self.assertAlmostEqual(a, b, places=9)

    def test_bad_frame(self):
        with self.assertRaises(ValueError):
            frames.sensor_from_flu('ned')


if __name__ == '__main__':
    unittest.main()
