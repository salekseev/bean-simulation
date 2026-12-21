# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Versioned scene interchange. Wall vertices are local to a world-space pivot."""
import json
import re

import numpy as np

from . import RADIUS, population


def _face_double_areas(v, f):
    a, b, c = v[f].transpose(1, 0, 2)
    return np.linalg.norm(np.cross(b - a, c - a), axis=1)


def _point_to_tris_2d_sq(point, tris_xy):
    """Exact squared 2D distance from a point to each triangle in an (M, 3, 2) array."""
    a, b, c = tris_xy[:, 0], tris_xy[:, 1], tris_xy[:, 2]
    v0, v1, v2 = c - a, b - a, point - a
    d00 = np.einsum("ij,ij->i", v0, v0)
    d01 = np.einsum("ij,ij->i", v0, v1)
    d02 = np.einsum("ij,ij->i", v0, v2)
    d11 = np.einsum("ij,ij->i", v1, v1)
    d12 = np.einsum("ij,ij->i", v1, v2)
    denom = d00 * d11 - d01 * d01
    u = np.divide(d11 * d02 - d01 * d12, denom, out=np.full_like(denom, -1.0), where=np.abs(denom) > 1e-18)
    w = np.divide(d00 * d12 - d01 * d02, denom, out=np.full_like(denom, -1.0), where=np.abs(denom) > 1e-18)
    best = np.full(len(tris_xy), np.inf)
    for s0, s1 in ((a, b), (b, c), (c, a)):
        edge = s1 - s0
        elen2 = np.einsum("ij,ij->i", edge, edge)
        t = np.clip(np.divide(np.einsum("ij,ij->i", point - s0, edge), elen2,
                              out=np.zeros_like(elen2), where=elen2 > 1e-18), 0.0, 1.0)
        best = np.minimum(best, np.sum((s0 + t[:, None] * edge - point) ** 2, axis=1))
    best[(u >= 0) & (w >= 0) & (u + w <= 1)] = 0.0
    return best


def valid_mesh(v, f):
    if (v.ndim != 2 or v.shape[1] != 3 or not np.isfinite(v).all()
            or f.ndim != 2 or f.shape[1] != 3 or not len(f)
            or f.dtype.kind not in "iu" or f.min() < 0 or f.max() >= len(v)):
        return False
    return bool((_face_double_areas(v, f) >= 1e-9).all())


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

        feed_ok = False
        if self.feed.shape != (4,) or not np.isfinite(self.feed).all() or not np.isfinite(self.rim):
            issue("bad_feed", "feed", "Supply finite xmin, xmax, ymin, ymax and rim Z in mm.")
        else:
            try:
                self.fill(1, 0)
                feed_ok = True
            except ValueError:
                issue("bad_feed", "feed", "Check opening, axis order and nominal bean size.")
        if not self.walls:
            issue("missing_wall", "walls", "Export the collision surfaces.")
        good_walls = []
        for name, (v, f, pivot) in self.walls.items():
            mesh_ok = valid_mesh(v, f)
            pivot_ok = pivot.shape == (3,) and bool(np.isfinite(pivot).all())
            if not mesh_ok:
                issue("invalid_mesh", name, "Re-export finite vertices and zero-based triangles.")
            if not pivot_ok:
                issue("bad_pivot", name, "Use XYZ world coordinates in mm.")
            if mesh_ok and pivot_ok:
                good_walls.append((name, v, f, pivot))
        if good_walls:
            lo = np.min([v.min(0) + p for _, v, _, p in good_walls], axis=0)
            hi = np.max([v.max(0) + p for _, v, _, p in good_walls], axis=0)
            if float(np.max(hi - lo)) < 2 * RADIUS:
                issue("tiny_walls", "walls",
                      "Combined wall span is smaller than one bean; check mm vs m units.", "warning")
            if feed_ok:
                x0, x1, y0, y1 = self.feed
                if x1 < lo[0] or x0 > hi[0] or y1 < lo[1] or y0 > hi[1]:
                    issue("feed_outside_walls", "feed",
                          "Feed rectangle does not overlap wall XY bounds; check frame or pivots.", "warning")
        if not self.sensors:
            issue("missing_sensor", "sensors", "Declare a downstream measurement disk.")
        for name, (center, radius) in self.sensors.items():
            if (center.shape != (3,) or not np.isfinite(center).all() or center[2] >= self.rim
                    or not np.isfinite(radius) or radius <= 0):
                issue("bad_sensor", name, "Use a positive disk below the feed rim.")
            else:
                if radius < RADIUS:
                    issue("small_disk", name, "Disk narrower than nominal bean thickness.", "warning")
                inner = max(radius - 0.05, radius * 0.5)
                for wname, v, f, pivot in good_walls:
                    tris = v[f] + pivot
                    coplanar = np.all(np.abs(tris[:, :, 2] - center[2]) < 1e-3, axis=1)
                    if np.any(coplanar) and np.any(_point_to_tris_2d_sq(center[:2], tris[coplanar, :, :2]) < inner ** 2):
                        issue("capped_sensor", name,
                              f"Wall '{wname}' has coplanar triangles inside this sensor disk.", "warning")
                        break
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
