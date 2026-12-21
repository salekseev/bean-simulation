# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Self-contained two-view replay, without executing the study or loading a solver."""
from importlib.resources import files
import io
import json
from pathlib import Path

import numpy as np

from .scene import Scene
from .study import sha


def read_result(folder):
    folder = Path(folder)
    report = json.loads((folder / "result.json").read_text())
    if report["format"] != "beansim-study-1":
        raise ValueError("unknown report format")
    return report


def load_run(folder):
    """Load and hash-verify result.json, scene.npz and trace.npz from a run folder."""
    folder = Path(folder)
    report = read_result(folder)

    def checked(name):
        data = (folder / f"{name}.npz").read_bytes()
        if sha(data) != report[name + "_sha256"]:
            raise ValueError(f"{name} does not match result")
        return io.BytesIO(data)

    scene = Scene.load(checked("scene"))
    scene.validate()
    with np.load(checked("trace"), allow_pickle=False) as trace:
        positions = np.array(trace["positions"], copy=True)
        rotations = np.array(trace["rotations"], copy=True) if "rotations" in trace else None
    return report, scene, positions, rotations


def render(folder):
    folder = Path(folder)
    report, scene, positions, _ = load_run(folder)
    walls = {n: [v.round(5).tolist(), f.tolist(), p.tolist()] for n, (v, f, p) in scene.walls.items()}
    data = dict(walls=walls, positions=positions.round(4).tolist(), report=report,
                sensors=scene.summary()["sensors"])
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    template = files("bean_simulation.templates").joinpath("replay.html").read_text(encoding="utf-8")
    path = folder / "replay.html"
    path.write_text(template.replace("/*DATA*/", payload), encoding="utf-8")
    return path
