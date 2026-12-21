# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
from importlib.resources import files
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_scene import fixture


class CLI(unittest.TestCase):
    def command(self, *args, status=0):
        p = subprocess.run(["bean-simulation", *args], text=True, capture_output=True)
        self.assertEqual(p.returncode, status, p.stderr + p.stdout)
        return json.loads(p.stdout)

    def test_strict_and_invalid_scene(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "scene.npz"
            self.assertFalse(self.command("check", path, "--json", status=2)["ok"])
            scene = fixture()
            scene.sensor("tiny", (0, 0, 1), .1)
            scene.save(path)
            self.assertTrue(self.command("check", path)["ok"])
            self.assertFalse(self.command("check", path, "--strict", status=1)["ok"])

    def test_skill_install_no_overwrite_and_packaged_template(self):
        self.assertTrue(files("bean_simulation.templates").joinpath("replay.html").is_file())
        with tempfile.TemporaryDirectory() as d:
            self.command("skill", "install", d)
            path = Path(d) / "bean-simulation"
            for asset in (
                "SKILL.md",
                "agents/openai.yaml",
                "references/cad.md",
                "references/studies.md",
                "references/evidence.md",
                "references/visual-feedback.md",
                "references/guardrails.md",
                "LICENSE",
            ):
                self.assertTrue((path / asset).is_file())
            self.command("skill", "install", d, status=2)

    def test_usd_scene_cli(self):
        with tempfile.TemporaryDirectory() as d:
            scene_path = Path(d) / "scene.npz"
            fixture().save(scene_path)
            out = self.command("usd", scene_path)
            usd_path = Path(out["usd"])
            self.assertTrue(usd_path.is_file())
            text = usd_path.read_text(encoding="utf-8")
            self.assertIn("#usda 1.0", text)
            self.assertIn('upAxis = "Z"', text)
            self.assertIn("metersPerUnit = 0.001", text)
