# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import unittest

import numpy as np

from bean_simulation import OFFSETS, RADIUS
from bean_simulation.mesh import bean_mesh, pour_mesh


class BeanMesh(unittest.TestCase):
    def test_pour_matches_clump_axes_and_feed_clearance(self):
        spans = np.ptp(OFFSETS, axis=0) + 2 * RADIUS
        for shape in ("grooved", "ellipsoid"):
            for segments, scale in ((16, 1.), (32, .8), (32, 1.), (32, 1.5), (64, 1.5)):
                v, f, inertia = pour_mesh(shape, scale, segments)
                np.testing.assert_allclose(np.ptp(v, axis=0), spans * scale)
                self.assertGreater(np.linalg.det(v[f]).sum(), 0)
                np.testing.assert_allclose(inertia, bean_mesh(spans * scale, shape, segments)[2][::-1])
                # Rain adds 1 mm pitch clearance, then jitters each center by up to .4 mm.
                bound = (np.linalg.norm(OFFSETS, axis=1).max() + RADIUS) * scale
                self.assertLess(np.linalg.norm(v, axis=1).max(), bound + .1)

    def test_closed_outward_surface_about_mass_center(self):
        for shape in ("grooved", "ellipsoid"):
            for segments in (16, 32, 64):
                v, f, inertia = bean_mesh((16, 10, 7), shape, segments)
                np.testing.assert_allclose(np.ptp(v, axis=0), [7, 10, 16])
                a, b, c = v[f].transpose(1, 0, 2)
                volumes = np.linalg.det(v[f])
                self.assertGreater(volumes.sum(), 0)
                np.testing.assert_allclose(volumes @ (a+b+c) / volumes.sum(), 0, atol=1e-10)
                self.assertGreater(np.linalg.norm(np.cross(b-a, c-a), axis=1).min(), 1e-6)
                edges = [(i, j) for face in f for i, j in zip(face, np.roll(face, -1))]
                self.assertEqual(len(set(edges)), len(edges))
                self.assertEqual(set(edges), {(j, i) for i, j in edges})
                self.assertTrue((inertia > 0).all())

    def test_flat_face_and_longitudinal_groove(self):
        for shape in ("grooved", "ellipsoid"):
            v, _, _ = bean_mesh((16, 10, 7), shape)
            face = v[(v[:, 0] < 0) & (np.abs(v[:, 2]) < 4)]
            center = face[np.abs(face[:, 1]) < 1e-8, 0]
            shoulder = face[(np.abs(face[:, 1]) > 1.5) & (np.abs(face[:, 1]) < 3), 0]
            if shape == "grooved":
                self.assertLess(np.ptp(shoulder), .05)
                self.assertGreater(center.min() - shoulder.min(), .5)
            else:
                self.assertLess(center.min(), shoulder.min())

    def test_ellipsoid_moments_and_resolution(self):
        _, _, moments = bean_mesh((16, 10, 7), "ellipsoid", 64)
        np.testing.assert_allclose(moments, np.array([89, 76.25, 37.25]) / 5, rtol=.005)
        for dimensions, shape, n in [((10, 7, -1), "grooved", 32), ((16, 10, 7), "other", 32),
                                     ((16, 10, 7), "grooved", 17)]:
            with self.assertRaises(ValueError):
                bean_mesh(dimensions, shape, n)
