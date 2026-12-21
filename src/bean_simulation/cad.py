# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""CAD bridge. The caller supplies build123d shapes; importing needs only NumPy."""
import numpy as np

from .scene import _face_double_areas


def mesh(solids, pivot=(0, 0, 0), tolerance=.04, angle=.2):
    """Weld per-face vertices within each solid. Return pivot-local mm and triangles."""
    vertices, faces = [], []
    for shape in solids:
        vs, fs = shape.tessellate(tolerance, angle)
        v, index = np.unique(np.round([tuple(p) for p in vs], 6), axis=0, return_inverse=True)
        if not len(fs) or not np.isfinite(v).all():
            raise ValueError("empty or nonfinite CAD surface")
        f = index.reshape(-1)[fs]
        good = _face_double_areas(v, f) >= 1e-9
        if not good.any():
            raise ValueError("degenerate CAD surface")
        faces.append(f[good] + sum(map(len, vertices)))
        vertices.append(v)
    return np.vstack(vertices) - pivot, np.vstack(faces)
