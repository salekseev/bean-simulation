# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
from contextlib import contextmanager
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from test_scene import fixture

from bean_simulation.dynamics import _check_wall_motion, _scene_bounds, prescribe
from bean_simulation.replay import render
from bean_simulation.study import Study, compare, run, run_batch, select_backend


@contextmanager
def mock_deme_solver():
    """Deterministic ballistic drop stopping on the z=0 plate for GPU-free pipeline tests."""
    def step_one(_scene, study, xyz, _q, _beans):
        for step in range(1, study.duration_ms + 1):
            t = step / 1000.0
            pos = xyz.copy()
            pos[:, 2] = np.maximum(2.75, xyz[:, 2] - 0.5 * 9810.0 * t ** 2)
            yield pos

    def step_batch(scene, study, runs):
        return [[xyz, *step_one(scene, study, xyz, q, beans)] for xyz, q, beans in runs]

    with (patch("bean_simulation.study.available", return_value=dict(cuda=True, deme=True, xpbd=False, newton=False)),
          patch("bean_simulation.study.version", side_effect=lambda p: "3.2.0-mock" if p == "deme" else "0.3.0"),
          patch("bean_simulation.dynamics.deme", side_effect=step_one),
          patch("bean_simulation.dynamics.deme_batch", side_effect=step_batch)):
        yield


class StudyTests(unittest.TestCase):
    def test_backend_policy(self):
        self.assertEqual(select_backend("auto", True), "deme")
        self.assertEqual(select_backend("deme", True), "deme")
        self.assertEqual(select_backend("xpbd", False, xpbd=True), "xpbd")
        # auto must never silently switch to xpbd screening when deme is absent.
        with self.assertRaises(ValueError):
            select_backend("auto", False, xpbd=True)
        for backend in ("auto", "deme", "xpbd"):
            with self.assertRaises(ValueError):
                select_backend(backend, False, xpbd=False)

    def test_invalid_inputs(self):
        for args in (dict(count=0), dict(count=True), dict(seed=-1), dict(dt=0), dict(dt=.0005),
                     dict(backend="cpu"), dict(drive_ms=0), dict(mu=np.nan),
                     dict(motion={"missing": {"rpm": 3}})):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Study(**args).validate(fixture())

    def test_contacts_reports_and_replay(self):
        with tempfile.TemporaryDirectory() as tmp, mock_deme_solver():
            root = Path(tmp)
            fixture().save(root / "scene.npz")
            study = Study(count=1, backend="deme", settle_ms=0, drive_ms=120, hold_ms=10)
            report = run(root / "scene.npz", study, root / "trial")
            self.assertEqual(report["sensors"]["release"]["exited"], 1)
            with np.load(root / "trial/trace.npz") as trace:
                z = trace["positions"][:, 0, 2]
                self.assertAlmostEqual(z[0] - z[40], 9810 * .04**2 / 2, delta=.11)
            self.assertEqual(report["sensors"]["delivery"]["exited"], 0)
            self.assertEqual(compare(report, report)["delivery"]["drive_exits"], 0)
            for key, value in [("backend", "xpbd"), ("settling_suspect", True),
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

    def test_gpu_slot_semaphore(self):
        import os
        import threading
        import time

        from bean_simulation.dynamics import _gpu_slot

        # Unset env var is a no-op.
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop("BEANSIM_GPU_SLOTS", None)
            os.environ.pop("BEANSIM_GPU_SLOT_HELD", None)
            with _gpu_slot():
                pass

        # Planted invalid values are rejected.
        for bad in ("0", "-1", "abc", "1.5"):
            with self.subTest(bad=bad), patch.dict(os.environ, {"BEANSIM_GPU_SLOTS": bad, "BEANSIM_GPU_SLOT_HELD": ""}):
                with self.assertRaises(ValueError):
                    with _gpu_slot():
                        pass

        # Real flock semaphore caps concurrency to 2 and releases on exit.
        with tempfile.TemporaryDirectory() as tmp:
            env = {"BEANSIM_GPU_SLOTS": "2", "BEANSIM_GPU_SLOTS_DIR": tmp, "BEANSIM_GPU_SLOT_HELD": ""}
            with patch.dict(os.environ, env):
                entered = threading.Event()
                with _gpu_slot(), _gpu_slot():
                    def third():
                        with _gpu_slot():
                            entered.set()

                    t = threading.Thread(target=third)
                    t.start()
                    self.assertFalse(entered.wait(0.15))
                # Exiting the two outer slots lets the third acquire immediately.
                self.assertTrue(entered.wait(2.0))
                t.join(timeout=2.0)

                # Nested BEANSIM_GPU_SLOT_HELD=1 does not deadlock even with 1 slot held.
                with patch.dict(os.environ, {"BEANSIM_GPU_SLOTS": "1", "BEANSIM_GPU_SLOTS_DIR": tmp,
                                             "BEANSIM_GPU_SLOT_HELD": ""}):
                    with _gpu_slot():
                        with patch.dict(os.environ, {"BEANSIM_GPU_SLOT_HELD": "1"}):
                            with _gpu_slot():
                                pass
