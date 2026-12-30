"""near_ratio.py: far detections are rejected, near ones and other pixels are untouched."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src',
                                'kr_3d_active_ms_slam', 'generic_sloam', 'scan2shape_launch', 'script'))
from near_ratio import reject_far_instances


def scene(*detections):
    """Each detection: (label, id, mask pixels, pixels in range)."""
    labels = np.concatenate([np.full(n, float(l)) for l, _, n, _ in detections])
    ids = np.concatenate([np.full(n, float(i)) for _, i, n, _ in detections])
    in_range = np.concatenate([np.arange(n) < near for _, _, n, near in detections])
    return labels, ids, in_range


class NearRatioTest(unittest.TestCase):
    def test_far_chair_rejected_near_chair_and_ground_kept(self):
        labels, ids, near = scene((0, 0, 1000, 600), (1, 1, 500, 20), (1, 2, 800, 640))
        rejected, report = reject_far_instances(labels, ids, near, [1, 2, 3], 0.5)
        np.testing.assert_array_equal(rejected, ids == 1)
        self.assertEqual(report, [(1, 20, 500, True), (2, 640, 800, False)])

    def test_exactly_at_ratio_is_kept(self):
        rejected, _ = reject_far_instances(*scene((1, 1, 100, 50)), [1], 0.5)
        self.assertFalse(rejected.any())

    def test_other_classes_are_ignored(self):
        rejected, report = reject_far_instances(*scene((0, 1, 100, 0), (8, 2, 100, 0)), [1, 2, 3], 0.5)
        self.assertFalse(rejected.any())
        self.assertEqual(report, [])

    def test_zero_turns_it_off(self):
        rejected, report = reject_far_instances(*scene((1, 1, 500, 0)), [1], 0.0)
        self.assertFalse(rejected.any())
        self.assertEqual(report, [])

    def test_no_detection(self):
        rejected, report = reject_far_instances(*scene((0, 0, 100, 50)), [1], 0.5)
        self.assertFalse(rejected.any())
        self.assertEqual(report, [])


if __name__ == '__main__':
    unittest.main()
