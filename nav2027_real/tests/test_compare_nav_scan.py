"""Non-actuating planner experiment. Tests use sensor-frame synthetic points."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from compare_nav_scan import isolated_bins


class NearReturnsTest(unittest.TestCase):
    def setUp(self):
        self.ranges = np.full(14, 1.5)
        self.ranges[7] = .50
        self.cloud = np.array([[.5, 0., .21, 3.]])
        self.prev = np.array([[.78, .2, .27, 4.]])

    def indices(self):
        return isolated_bins(self.ranges, -.075, .01, self.cloud, self.prev)

    def test_weak_minimum_between_farther_rays(self):
        self.assertEqual([7], self.indices())
        self.assertEqual(.5, self.ranges[7])

    def test_marking_filter_lower_boundary(self):
        self.ranges[7] = self.cloud[0, 0] = .355
        self.assertEqual([], self.indices())
        self.ranges[7] = self.cloud[0, 0] = .42
        self.assertEqual([7], self.indices())

    def test_support_from_current_cloud(self):
        self.cloud = np.vstack((self.cloud, [.51, .01, .26, 2.]))
        self.assertEqual([], self.indices())

    def test_support_from_previous_frame(self):
        self.prev = np.array([[.52, -.01, .2, 2.]])
        self.assertEqual([], self.indices())

    def test_no_previous_data(self):
        self.prev = None
        self.assertEqual([], self.indices())

    def test_missing_rays_cannot_count_as_free_space(self):
        self.ranges[4:7] = np.inf
        self.assertEqual([], self.indices())

    def test_preserve_strong_or_ambiguous_point(self):
        for intensity in (0., 6., 70., np.nan):
            self.cloud[0, 3] = intensity
            self.assertEqual([], self.indices())

    def test_unmatched_or_duplicated_scan_point(self):
        self.ranges[7] = .52
        self.assertEqual([], self.indices())
        self.ranges[7] = .5
        self.cloud = np.vstack((self.cloud, self.cloud))
        self.assertEqual([], self.indices())


if __name__ == '__main__':
    unittest.main()
