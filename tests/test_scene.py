# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import tempfile
import unittest
from pathlib import Path

import numpy as np

from bean_simulation.cad import mesh
from bean_simulation.scene import Scene


class Plate:
    def tessellate(self, tolerance, angle):
        return [(-30, -30, 0), (30, -30, 0), (30, 30, 0), (-30, 30, 0)], [(0, 1, 2), (0, 2, 3)]


def fixture():
    scene = Scene((-15, 15, -15, 15), 20)
    scene.wall("base", *mesh([Plate()]))
    scene.sensor("release", (0, 0, 12), 30)
    scene.sensor("delivery", (0, 0, -10), 30)
    return scene


class Scenes(unittest.TestCase):
    def test_local_frame_and_disjoint_solids(self):
        vertices, faces = mesh([Plate(), Plate()], (0, 0, 9))
        self.assertEqual(len(vertices), 8)
        self.assertTrue((vertices[:, 2] == -9).all())
        self.assertGreaterEqual(faces[2:].min(), 4)

    def test_round_trip_and_bad_inputs(self):
        s = fixture()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "scene.npz"
            s.save(path)
            copy = Scene.load(path)
            self.assertEqual(s.summary(), copy.summary())
            self.assertEqual(copy.check(), [])
            copy.walls["base"][1][0, 0] = -1
            self.assertEqual(copy.check()[0]["code"], "invalid_mesh")
            with self.assertRaises(ValueError):
                copy.save(path)
            self.assertEqual(Scene.load(path).check(), [])

    def test_planted_faults(self):
        s = fixture()
        with self.assertRaises(ValueError):
            s.sensor("delivery", (0, 0, -10), 1)
        s.rim = -20
        self.assertIn("bad_sensor", [f["code"] for f in s.check()])
        s.walls["base"][0][0, 0] = np.nan
        self.assertIn("invalid_mesh", [f["code"] for f in s.check()])

    def test_geometry_warnings_and_annular_control(self):
        # Planted capped sensor: wall plate sits coplanar with sensor disk at z=0.
        capped = Scene((-15, 15, -15, 15), 20)
        capped.wall("base", *mesh([Plate()]))
        capped.sensor("outlet", (0, 0, 0), 10)
        self.assertIn("capped_sensor", [f["code"] for f in capped.check()])

        # Open annular rim at z=0 around r=10 must NOT trigger capped_sensor.
        ring = Scene((-15, 15, -15, 15), 20)
        angles = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        inner = np.column_stack((10.0 * np.cos(angles), 10.0 * np.sin(angles), np.zeros(32)))
        outer = np.column_stack((14.0 * np.cos(angles), 14.0 * np.sin(angles), np.zeros(32)))
        v = np.vstack((inner, outer))
        f = []
        for i in range(32):
            j = (i + 1) % 32
            f.extend(((i, i + 32, j + 32), (i, j + 32, j)))
        ring.wall("annulus", v, f)
        ring.sensor("outlet", (0, 0, 0), 10)
        self.assertEqual(ring.check(), [])

        # Planted feed outside wall bounds.
        shifted = Scene((100, 140, 100, 140), 20)
        shifted.wall("base", *mesh([Plate()]))
        shifted.sensor("release", (0, 0, 12), 10)
        self.assertIn("feed_outside_walls", [f["code"] for f in shifted.check()])

        # Planted meter-scaled walls (< 2 * RADIUS).
        tiny = Scene((-15, 15, -15, 15), 20)
        pv, pf = mesh([Plate()])
        tiny.wall("base", pv * 0.001, pf)
        tiny.sensor("release", (0, 0, 12), 10)
        self.assertIn("tiny_walls", [f["code"] for f in tiny.check()])
