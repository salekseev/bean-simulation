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
