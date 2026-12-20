# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Versioned scene interchange. Wall vertices are local to a world-space pivot."""
import json
import re

import numpy as np

from . import RADIUS, population


def valid_mesh(v, f):
    if (v.ndim != 2 or v.shape[1] != 3 or not np.isfinite(v).all()
            or f.ndim != 2 or f.shape[1] != 3 or not len(f)
            or f.dtype.kind not in "iu" or f.min() < 0 or f.max() >= len(v)):
        return False
    a, b, c = v[f].transpose(1, 0, 2)
    return bool((np.linalg.norm(np.cross(b - a, c - a), axis=1) >= 1e-9).all())


class Scene:
    def __init__(self, feed, rim):
        self.feed = np.asarray(feed, dtype=float)
        self.rim = float(rim)
        self.walls = {}
        self.sensors = {}

    def _name(self, name):
        if (not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", name)
                or name in self.walls or name in self.sensors):
            raise ValueError(f"duplicate or invalid scene name: {name}")

    def wall(self, name, vertices, faces, pivot=(0, 0, 0)):
        self._name(name)
        self.walls[name] = (np.asarray(vertices, float), np.asarray(faces), np.asarray(pivot, float))

    def sensor(self, name, center, radius):
        """A horizontal disk measuring the first downward passage of each centroid."""
        self._name(name)
        self.sensors[name] = (np.asarray(center, float), float(radius))

    def fill(self, count, seed, scale=1.):
        return population(dict(feed=self.feed, rim=self.rim), count, seed, scale)

    def check(self):
        findings = []

        def issue(code, location, hint, severity="error"):
            findings.append(dict(severity=severity, code=code, location=location, hint=hint))

        if self.feed.shape != (4,) or not np.isfinite(self.feed).all() or not np.isfinite(self.rim):
            issue("bad_feed", "feed", "Supply finite xmin, xmax, ymin, ymax and rim Z in mm.")
        else:
            try:
                self.fill(1, 0)
            except ValueError:
                issue("bad_feed", "feed", "Check opening, axis order and nominal bean size.")
        if not self.walls:
            issue("missing_wall", "walls", "Export the collision surfaces.")
        for name, (v, f, pivot) in self.walls.items():
            if not valid_mesh(v, f):
                issue("invalid_mesh", name, "Re-export finite vertices and zero-based triangles.")
            if pivot.shape != (3,) or not np.isfinite(pivot).all():
                issue("bad_pivot", name, "Use XYZ world coordinates in mm.")
        if not self.sensors:
            issue("missing_sensor", "sensors", "Declare a downstream measurement disk.")
        for name, (center, radius) in self.sensors.items():
            if (center.shape != (3,) or not np.isfinite(center).all() or center[2] >= self.rim
                    or not np.isfinite(radius) or radius <= 0):
                issue("bad_sensor", name, "Use a positive disk below the feed rim.")
            elif radius < RADIUS:
                issue("small_disk", name, "Disk narrower than nominal bean thickness.", "warning")
        return findings

    def validate(self):
        for item in self.check():
            if item["severity"] == "error":
                raise ValueError(f"{item['location']}: {item['hint']}")

    def summary(self):
        return dict(format="beansim-1", units="mm", feed=self.feed.tolist(), rim=self.rim,
                    walls={name: dict(pivot=p.tolist(), triangles=len(f),
                                      bounds=[(v.min(0)+p).tolist(), (v.max(0)+p).tolist()])
                           for name, (v, f, p) in self.walls.items()},
                    sensors={n: [c.tolist(), r] for n, (c, r) in self.sensors.items()})

    def save(self, path):
        self.validate()
        arrays = {}
        for name, (v, f, _) in self.walls.items():
            arrays["v_" + name], arrays["f_" + name] = v, f
        np.savez_compressed(path, metadata=json.dumps(self.summary(), allow_nan=False), **arrays)

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as z:
            meta = json.loads(str(z["metadata"]))
            if meta["format"] != "beansim-1" or meta["units"] != "mm":
                raise ValueError("unsupported scene format or units")
            scene = cls(meta["feed"], meta["rim"])
            for name, wall in meta["walls"].items():
                scene.wall(name, z["v_" + name], z["f_" + name], wall["pivot"])
            for name, (center, radius) in meta["sensors"].items():
                scene.sensor(name, center, radius)
            return scene
