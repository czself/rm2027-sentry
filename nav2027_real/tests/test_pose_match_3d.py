"""Deterministic field geometry tests. No ROS runtime or hardware."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from pose_match_3d import Match, find_matches, rotate, verified_match


def wall_cloud():
    # An asymmetric field, in metres. Include points above and below the band.
    edges = [((-2, -1), (2, -1)), ((2, -1), (2, 2)), ((-2, -1), (-2, 0)),
             ((0.3, 0.1), (1.1, 0.5)), ((0.3, 0.1), (0.3, 1.2))]
    return np.array([[*p, z] for a, b in edges for p in np.linspace(a, b, 90)
                     for z in (0.0, 0.25, 0.50, 0.75, 1.5)])


class MatchTests(unittest.TestCase):
    def test_partial_overlap_and_offset_odom(self):
        prior = wall_cloud()
        expected = np.array([-0.65, 0.55])
        yaw = math.radians(107)
        odom = np.array([4.2, -2.8])
        live = prior.copy()
        live[:, :2] = rotate(live[:, :2] - expected, -yaw) + odom
        # Returns beyond the prior must not invalidate the true placement.
        live = np.vstack((live, [10, 3, 0.5], [-2, -8, 0.4]))
        m = verified_match(find_matches(live, prior, odom))
        np.testing.assert_allclose([m.x, m.y], expected, atol=0.04)
        self.assertLess(abs(m.yaw - yaw), math.radians(1.0))
        x, y, angle = m.map_from_odom(odom)
        np.testing.assert_allclose(rotate(odom, angle) + [x, y], expected, atol=0.04)

    def test_symmetric_arena_requires_an_independent_spawn_constraint(self):
        source = wall_cloud()
        prior = np.vstack((source + [4, 0, 0], source * [-1, -1, 1] - [4, 0, 0]))
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            verified_match(find_matches(source, prior, (0, 0)))
        selected = verified_match(find_matches(source, prior, (0, 0), roi=(4, 0, 0.7)))
        self.assertAlmostEqual(selected.x, 4, delta=0.05)
        self.assertAlmostEqual(selected.yaw, 0, delta=math.radians(1.0))

    def test_weak_match_rejected(self):
        for hit15, median in ((0.55, 0.06), (0.68, 0.11), (float('nan'), 0.03)):
            with self.assertRaisesRegex(ValueError, 'weak'):
                verified_match([Match(1, 2, 0, hit15, 0.8, median)])

    def test_empty_or_flat_cloud_rejected(self):
        for data in (np.zeros((0, 3)), np.ones((501, 3)), np.full((200, 3), np.nan)):
            with self.assertRaises(ValueError):
                find_matches(data, wall_cloud(), (0, 0))

    def test_no_candidate_outside_map(self):
        p = wall_cloud()
        with self.assertRaisesRegex(ValueError, 'no matching'):
            verified_match(find_matches(p, p, (0, 0), roi=(8, 9, 0.5)))


if __name__ == '__main__':
    unittest.main()
