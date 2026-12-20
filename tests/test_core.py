# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation import OFFSETS, RADIUS, arrivals, clump, population, sphere_centers
from bean_simulation.engine import load_grain


class Core(unittest.TestCase):
    def test_xpbd_surface_pair(self):
        from bean_simulation.engine import BEAN_MU, xpbd_wall_mu
        self.assertAlmostEqual((BEAN_MU + xpbd_wall_mu(.35)) / 2, .35)
        with self.assertRaisesRegex(ValueError, "friction"):
            xpbd_wall_mu(.1)

    def test_nominal_bean_in_si(self):
        class Solver:
            def LoadClumpType(self, *args):
                return args

        mass, moi, radii, centers, _ = load_grain(Solver(), None, OFFSETS, RADIUS, .15)
        np.testing.assert_allclose(np.ptp(centers, axis=0) + 2 * radii[0], [.0105, .0075, .0055])
        self.assertAlmostEqual(mass, .00015)
        self.assertAlmostEqual(moi[0], mass * (.00375**2 + .00275**2) / 5, places=15)

    def test_shoulder_shape_preserves_spans(self):
        for name, count in (("cross", 5), ("shoulders", 13)):
            offsets, r = clump([16., 10., 7.], name)
            self.assertEqual(len(offsets), count)
            np.testing.assert_allclose(np.ptp(offsets, axis=0) + 2 * r, [7., 10., 16.])
        with self.assertRaises(ValueError):
            clump([10., 16., 7.])

    def test_feed_and_rotation(self):
        scene = dict(feed=(-30, 30, -30, 30), rim=100.)
        p, q = population(scene, 15, 1)
        np.testing.assert_array_equal(q, population(scene, 15, 1)[1])
        self.assertGreater(p[:, 2].min(), 105.25)
        np.testing.assert_allclose(sphere_centers([[1, 2, 3]], np.array([[0., 0., 1., 0.]]),
                                                  np.array([[1., 0., 0.]])), [[[0., 2., 3.]]])
        with self.assertRaisesRegex(ValueError, 'too large'):
            population(dict(scene, feed=(0, 1, 0, 1)), 1, 0)

    def test_outlet_interpolates_and_rejects_miss(self):
        start = np.array([[2., 0., 1.], [2., 0., 1.]])
        end = np.array([[-2., 0., -1.], [1., 0., -1.]])
        np.testing.assert_array_equal(arrivals(start, end, np.zeros(2, bool), np.zeros(3), 1), [True, False])
