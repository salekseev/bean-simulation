# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import tempfile
from pathlib import Path
import unittest

import numpy as np

from bean_simulation import OFFSETS, RADIUS, arrivals, clump, population, sphere_centers
from bean_simulation.engine import _template, load_grain


class Core(unittest.TestCase):
    def test_xpbd_surface_pair(self):
        from bean_simulation.engine import BEAN_MU, xpbd_wall_mu
        self.assertAlmostEqual((BEAN_MU + xpbd_wall_mu(.35)) / 2, .35)
        with self.assertRaisesRegex(ValueError, "friction"):
            xpbd_wall_mu(.1)

    def test_xpbd_origin_and_wall_recentering(self):
        from bean_simulation.engine import _xpbd_origin, _xpbd_wall_frame

        beans_0 = np.array([[-30., -20., 6.], [30., 20., 14.]])
        offset = np.array([1000., -400., 250.])
        centre_0 = _xpbd_origin(beans_0)
        centre_shifted = _xpbd_origin(beans_0 + offset)
        np.testing.assert_allclose(centre_0, [0., 0., 10.])
        np.testing.assert_allclose(centre_shifted, centre_0 + offset)
        np.testing.assert_allclose((beans_0 + offset) - centre_shifted, beans_0 - centre_0)

        # Static wall authored at pivot=(0,0,0) with world-offset vertices still centres near zero.
        box = np.array([[-100., -100., -5.], [100., 100., 0.]])
        v_static, p_static = _xpbd_wall_frame(box + offset, np.zeros(3), {}, centre_shifted)
        np.testing.assert_allclose(p_static, np.zeros(3))
        np.testing.assert_allclose(v_static + p_static + centre_shifted, box + offset)
        self.assertLess(float(np.max(np.abs(v_static))), 110.)
        # Planted counterexample: uncentred static wall stays > 1000 mm from origin.
        self.assertGreater(float(np.max(np.abs(box + offset))), 1000.)

        # Translating wall extracts vertex midpoint so both local vertices and pivot sit near zero.
        trans_drive = {"hz": 50, "amplitude_mm": [0.15, 0.0, 0.08]}
        v_trans, p_trans = _xpbd_wall_frame(box + np.array([500., 0., 0.]), offset - np.array([500., 0., 0.]),
                                            trans_drive, centre_shifted)
        np.testing.assert_allclose(v_trans + p_trans + centre_shifted, box + offset)
        self.assertLess(float(np.max(np.abs(v_trans))), 110.)
        self.assertLess(float(np.max(np.abs(p_trans))), 20.)

        # Rotating wall keeps vertices relative to its X rotation pivot and shifts only the pivot.
        rotor_v = np.array([[0., -20., -5.], [10., 20., 15.]])
        rotor_pivot = offset + np.array([0., 0., 5.])
        v_rot, p_rot = _xpbd_wall_frame(rotor_v, rotor_pivot, {"rpm": 30}, centre_shifted)
        np.testing.assert_allclose(v_rot, rotor_v)
        np.testing.assert_allclose(p_rot, rotor_pivot - centre_shifted)

        for bad in (np.empty((0, 3)), np.array([[0., np.nan, 0.]]), np.array([1., 2., 3.])):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                _xpbd_origin(bad)

    def test_xpbd_moving_wall_gap_and_contact_matching_validation(self):
        from bean_simulation.engine import (
            XPBD_MIN_MOVING_WALL_GAP,
            _validate_xpbd_contact_matching,
            _xpbd_moving_wall_gap,
        )

        v = np.array([[0., -30., -10.], [10., 30., 10.]])
        self.assertEqual(_xpbd_moving_wall_gap(v, {}, 25e-6), 0.0)
        # Slow vibrating wall uses the 10 um floor.
        self.assertAlmostEqual(
            _xpbd_moving_wall_gap(v, {"hz": 50, "amplitude_mm": [0.15, 0.0, 0.08]}, 25e-6),
            XPBD_MIN_MOVING_WALL_GAP,
        )
        # Fast vibrating wall scales as 2 * v_max * dt above the floor.
        fast_hz = _xpbd_moving_wall_gap(v, {"hz": 100, "amplitude_mm": [0.0, 0.0, 1.0]}, 25e-6)
        self.assertAlmostEqual(fast_hz, 2.0 * (2.0 * np.pi * 100.0 * 1e-3) * 25e-6)
        self.assertGreater(fast_hz, XPBD_MIN_MOVING_WALL_GAP)
        # Fast rotating wall scales with max YZ radius.
        r_yz = np.hypot(30.0, 10.0) * 1e-3
        fast_rpm = _xpbd_moving_wall_gap(v, {"rpm": 300}, 25e-6)
        self.assertAlmostEqual(fast_rpm, 2.0 * (300.0 * np.pi / 30.0 * r_yz) * 25e-6)
        self.assertGreater(fast_rpm, XPBD_MIN_MOVING_WALL_GAP)

        with self.assertRaises(ValueError):
            _xpbd_moving_wall_gap(v, {"rpm": 60}, 0.0)

        for mode in ("disabled", "latest", "sticky"):
            _validate_xpbd_contact_matching(mode, 5e-4)
        _validate_xpbd_contact_matching("sticky", 0.0)
        for bad_mode, bad_th in (("bogus", 5e-4), ("sticky", -1e-5), ("sticky", np.nan), ("sticky", True)):
            with self.subTest(bad_mode=bad_mode, bad_th=bad_th), self.assertRaises(ValueError):
                _validate_xpbd_contact_matching(bad_mode, bad_th)

    def test_deme_template_orders_every_patch_into_leading_triangles(self):
        class FakeMesh:
            def __init__(self, path, patch_fn):
                lines = Path(path).read_text().splitlines()
                self.verts = [line for line in lines if line.startswith("v ")]
                self.faces = [tuple(int(x) - 1 for x in line.split()[1:])
                              for line in lines if line.startswith("f ")]
                self._patch_fn = patch_fn
                self.ids = None

            def SplitIntoConvexPatches(self, _angle):
                self.ids = list(self._patch_fn(self.faces))

            def GetPatchIDs(self):
                return list(self.ids)

            def SetPatchIDs(self, ids):
                self.ids = list(ids)

        class FakeSolver:
            def __init__(self, patch_fn):
                self.patch_fn = patch_fn
                self.loads = 0

            def LoadMeshType(self, path, _material):
                self.loads += 1
                return FakeMesh(path, self.patch_fn)

        # 12 distinct triangles across 6 patches (2 per patch, like a box).
        verts = np.arange(36 * 3, dtype=float).reshape(36, 3)
        faces = np.arange(36, dtype=int).reshape(12, 3)
        orig_patch = {tuple(row.tolist()): i // 2 for i, row in enumerate(faces)}
        # Planted counterexample: raw order only covers 3 of 6 patches in the first 6 triangles.
        raw_ids = [orig_patch[tuple(row.tolist())] for row in faces]
        self.assertLess(len(set(raw_ids[:6])), 6)

        with tempfile.TemporaryDirectory() as tmp:
            solver = FakeSolver(lambda fs: [orig_patch[f] for f in fs])
            mesh = _template(solver, "wall", Path(tmp) / "box.obj", verts, faces)
            n_patches = len(set(mesh.ids))
            self.assertEqual(n_patches, 6)
            self.assertEqual(set(mesh.ids[:n_patches]), set(mesh.ids))
            # Every triangle keeps its exact original patch ID and vertices stay in order.
            self.assertEqual(len(mesh.faces), len(faces))
            self.assertEqual(set(mesh.faces), set(orig_patch))
            self.assertEqual(mesh.ids, [orig_patch[f] for f in mesh.faces])
            self.assertEqual(len(mesh.verts), len(verts))
            self.assertEqual(solver.loads, 2)

            # Single-patch flat wall is already covered and avoids a redundant reload.
            flat_solver = FakeSolver(lambda fs: [0] * len(fs))
            flat = _template(flat_solver, "wall", Path(tmp) / "flat.obj", verts, faces[:2])
            self.assertEqual(flat.ids, [0, 0])
            self.assertEqual(flat_solver.loads, 1)

            # Planted mismatch between GetPatchIDs length and face count raises RuntimeError.
            bad_solver = FakeSolver(lambda _fs: [0])
            with self.assertRaisesRegex(RuntimeError, "patch"):
                _template(bad_solver, "wall", Path(tmp) / "bad.obj", verts, faces[:2])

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
