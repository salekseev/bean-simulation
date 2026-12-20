# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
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

    def test_skill_install_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            self.command("skill", "install", d)
            path = Path(d) / "bean-simulation"
            for asset in ("SKILL.md", "agents/openai.yaml", "references/cad.md", "LICENSE"):
                self.assertTrue((path / asset).is_file())
            self.command("skill", "install", d, status=2)
