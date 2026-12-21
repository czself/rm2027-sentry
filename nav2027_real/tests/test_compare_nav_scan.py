"""Non-actuating planner experiment. Tests use sensor-frame synthetic points."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from compare_nav_scan import global_speckles, isolated_bins


class GlobalMarkingTest(unittest.TestCase):
    inc = np.pi / 360

    def test_singleton_only_on_first_observation(self):
        prev = np.full(720, np.inf)
        r = prev.copy()
        r[709] = .370
        self.assertEqual([709], global_speckles(r, self.inc, prev))
        self.assertEqual([], global_speckles(r, self.inc, r))
        self.assertEqual([], global_speckles(r, self.inc, None))
        self.assertEqual(.370, r[709])

    def test_seam_and_missing_bins(self):
        r = np.full(720, np.inf)
        r[[0, 719, 250, 259]] = [.37, .38, .39, .44]
        self.assertEqual([], global_speckles(r, self.inc, np.full_like(r, np.inf)))

    def test_box_face_and_outside_band(self):
        prev = np.full(720, 3.)
        a = (np.arange(720) - 360) * self.inc
        for distance in (.36, .40, 1., 3.5, 6.):
            r = prev.copy()
            mask = np.abs(a) <= np.arctan(.10 / distance)
            r[mask] = distance / np.cos(a[mask])
            r[10], r[110] = .33, .52
            self.assertEqual([], global_speckles(r, self.inc, prev))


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
