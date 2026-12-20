# SPDX-License-Identifier: MPL-2.0
"""Only stable, manifest-managed versions may enter the PyPI build job."""
import json
import re
import sys
import tomllib
from pathlib import Path


def check(tag, project, manifest):
    if project["name"] != "bean-simulation":
        raise ValueError("unexpected package name")
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+", tag) or tag == "v0.0.0":
        raise ValueError("expected a stable vX.Y.Z release tag")
    if tag[1:] != manifest["."] or tag[1:] != project["version"]:
        raise ValueError("tag, release-please manifest and project version must agree")


if __name__ == "__main__":
    check(sys.argv[1], tomllib.loads(Path("pyproject.toml").read_text())["project"],
          json.loads(Path(".github/.release-please-manifest.json").read_text()))
