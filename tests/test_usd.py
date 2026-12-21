# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np
from test_scene import Plate, fixture

from bean_simulation.cad import mesh
from bean_simulation.scene import Scene
from bean_simulation.study import Study, run
from bean_simulation.usd import contact_segments, export_run, export_scene


class OpenUSDTests(unittest.TestCase):
    def test_scene_export_and_identifier_sanitization(self):
        scene = Scene((-15, 15, -15, 15), 20)
        scene.wall("base-plate", *mesh([Plate()]))
        scene.sensor("top-release", (0, 0, 12), 20)
        with tempfile.TemporaryDirectory() as tmp:
            path = export_scene(scene, Path(tmp) / "scene.usda")
            text = path.read_text(encoding="utf-8")
            self.assertIn("#usda 1.0", text)
            self.assertIn('upAxis = "Z"', text)
            self.assertIn("metersPerUnit = 0.001", text)
            self.assertIn('def Mesh "base_plate"', text)
            self.assertIn('custom string beansim:name = "base-plate"', text)
            self.assertIn('def Mesh "top_release"', text)

    @unittest.skipUnless(importlib.util.find_spec("pybullet"), "install [cpu]")
    def test_run_export_hash_check_and_stride(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fixture().save(root / "scene.npz")
            study = Study(count=2, backend="cpu", settle_ms=0, drive_ms=40, hold_ms=10)
            run(root / "scene.npz", study, root / "trial")
            usd = export_run(root / "trial", stride=10, bean_shape="ellipsoid")
            text = usd.read_text(encoding="utf-8")
            self.assertIn('def PointInstancer "Beans"', text)
            self.assertIn("float3[] scales", text)
            self.assertIn("quath[] orientations", text)
            self.assertIn("50: [", text)
            with self.assertRaises(ValueError):
                export_run(root / "trial", stride=0)
            # Test 3D contact / multi-bean bridge force-chain overlay.
            with np.load(root / "trial/trace.npz") as tr:
                pos = tr["positions"]
            hits = [{} for _ in range(len(pos))]
            hits[10] = {((0, 1), "base"): 1.5}
            hits[20] = {(0, "base"): 0.3}
            cframes = contact_segments(pos, hits, obstacle_points={"base": (0.0, 0.0, 0.0)})
            usd_c = export_run(root / "trial", root / "contacts.usda", stride=10, contact_frames=cframes)
            ctext = usd_c.read_text(encoding="utf-8")
            self.assertIn('def BasisCurves "ForceChains"', ctext)
            self.assertIn("beansim:load_N.timeSamples", ctext)
            with self.assertRaises(ValueError):
                export_run(root / "trial", contact_frames=cframes[:-1])
            # Planted tampered trace archive must be rejected.
            (root / "trial/trace.npz").write_bytes(b"corrupt")
            with self.assertRaisesRegex(ValueError, "trace"):
                export_run(root / "trial")
