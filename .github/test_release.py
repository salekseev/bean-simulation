# SPDX-License-Identifier: MPL-2.0
import runpy
import unittest
from pathlib import Path

check = runpy.run_path(str(Path(__file__).with_name("check-release.py")))["check"]


class Releases(unittest.TestCase):
    def test_matching_stable_version(self):
        check("v0.1.0", {"name": "bean-simulation", "version": "0.1.0"}, {".": "0.1.0"})

    def test_bootstrap_prerelease_and_mismatches(self):
        for tag, version, recorded in (
            ("v0.1.0", "0.1.0", "0.0.0"),
            ("v0.1.0", "0.1.1", "0.1.0"),
            ("v0.1.0", "0.1.1", "0.1.1"),
            ("v0.1.0rc1", "0.1.0rc1", "0.1.0rc1"),
            ("v0.0.0", "0.0.0", "0.0.0"),
        ):
            with self.subTest(tag=tag, recorded=recorded), self.assertRaises(ValueError):
                check(tag, {"name": "bean-simulation", "version": version}, {".": recorded})


if __name__ == "__main__":
    unittest.main()
