# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np
from test_scene import fixture

from bean_simulation.replay import render
from bean_simulation.study import Study, compare, run, select_backend


class StudyTests(unittest.TestCase):
    def test_backend_policy(self):
        self.assertEqual(select_backend("auto", False, True, True), "deme")
        self.assertEqual(select_backend("auto", False, False, True), "cpu")
        for backend, moving in (("cpu", True), ("auto", True), ("deme", False)):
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
