# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np
from test_scene import fixture

from bean_simulation.dynamics import _check_wall_motion, _scene_bounds, prescribe
from bean_simulation.replay import render
from bean_simulation.study import Study, compare, run, run_batch, select_backend


class StudyTests(unittest.TestCase):
    def test_backend_policy(self):
        self.assertEqual(select_backend("auto", False, True, True), "deme")
        self.assertEqual(select_backend("auto", False, False, True), "cpu")
        self.assertEqual(select_backend("xpbd", True, False, False, xpbd=True), "xpbd")
        # auto must never silently switch to xpbd screening when deme is absent.
        with self.assertRaises(ValueError):
            select_backend("auto", True, False, True, xpbd=True)
        for backend, moving in (("cpu", True), ("auto", True), ("deme", False), ("xpbd", False)):
            with self.assertRaises(ValueError):
                select_backend(backend, moving, False, True)

    def test_invalid_inputs(self):
        for args in (dict(count=0), dict(count=True), dict(seed=-1), dict(dt=0),
                     dict(drive_ms=0), dict(mu=np.nan), dict(motion={"missing": {"rpm": 3}})):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Study(**args).validate(fixture())

    @unittest.skipUnless(importlib.util.find_spec("pybullet"), "install [cpu]")
    def test_contacts_reports_and_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fixture().save(root / "scene.npz")
            study = Study(count=1, backend="cpu", settle_ms=0, drive_ms=120, hold_ms=10)
            report = run(root / "scene.npz", study, root / "trial")
            self.assertEqual(report["sensors"]["release"]["exited"], 1)
            with np.load(root / "trial/trace.npz") as trace:
                z = trace["positions"][:, 0, 2]
                self.assertAlmostEqual(z[0] - z[40], 9810 * .04**2 / 2, delta=.11)
            self.assertEqual(report["sensors"]["delivery"]["exited"], 0)
            self.assertEqual(compare(report, report)["delivery"]["drive_exits"], 0)
            for key, value in [("backend", "deme"), ("settling_suspect", True),
                               ("initial_sha256", "wrong")]:
                with self.assertRaises(ValueError):
                    compare(report, {**report, key: value})
            html = render(root / "trial")
            self.assertIn("canvas", html.read_text())
            (root / "trial/trace.npz").write_bytes(b"swapped")
            with self.assertRaisesRegex(ValueError, "trace"):
                render(root / "trial")
            batch = run_batch(root / "scene.npz", study, [8, 9], root / "batch")
            self.assertEqual(set(batch), {8, 9})
            self.assertEqual(batch[8]["sensors"]["release"]["exited"], 1)
            with self.assertRaises(ValueError):
                run_batch(root / "scene.npz", study, [8, 8], root / "dup")

    def test_prescribe_nonzero_origin_and_motion_check(self):
        class FakeSolver:
            def __init__(self):
                self.pos = None
                self.lin = None
                self.ang = None
            def SetFamilyPrescribedPosition(self, _fam, x, y, z):
                self.pos = (x, y, z)
            def SetFamilyPrescribedLinVel(self, _fam, x, y, z):
                self.lin = (x, y, z)
            def SetFamilyPrescribedAngVel(self, _fam, x, y, z):
                self.ang = (x, y, z)

        solver = FakeSolver()
        prescribe(solver, 3, {"hz": 100, "amplitude_mm": [0, -0.1, 0.1]}, 0.1, 0.2, origin=(0.0, 0.0, 0.177))
        self.assertIn("0.177", solver.pos[2])

        class FakeTrack:
            def __init__(self, pos_m, q=(0.0, 0.0, 0.0, 1.0)):
                self._p, self._q = pos_m, q
            def Pos(self):
                return self._p
            def OriQ(self):
                return self._q

        origin = np.array([0.0, 0.0, 50.0])
        # Exact pose passes; planted teleport to 0 mm is rejected.
        _check_wall_motion("tray", FakeTrack([0.0, 0.0, 0.05]), {"hz": 100, "amplitude_mm": [0, -0.1, 0.1]},
                           origin, 0.05, 0.1, 0.2)
        with self.assertRaisesRegex(RuntimeError, "prescribed translation"):
            _check_wall_motion("tray", FakeTrack([0.0, 0.0, 0.0]), {"hz": 100, "amplitude_mm": [0, -0.1, 0.1]},
                               origin, 0.05, 0.1, 0.2)
        # Planted stalled rotor rejected.
        with self.assertRaisesRegex(RuntimeError, "prescribed rotation"):
            _check_wall_motion("wheel", FakeTrack([0.0, 0.0, 0.05]), {"rpm": 60}, origin, 0.2, 0.1, 0.2)

        low, high, sink_z = _scene_bounds(fixture(), {}, np.array([[0.0, 0.0, 30.0]]))
        self.assertEqual(sink_z, -30.0)
        self.assertLessEqual(low[2], sink_z)
        self.assertGreater(high[2], 30.0)
