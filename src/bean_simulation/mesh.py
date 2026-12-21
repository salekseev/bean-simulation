# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Rigid bean hypotheses for single grains and pours, in millimetres."""
import numpy as np

from . import OFFSETS, RADIUS


def pour_mesh(shape, scale=1., segments=32):
    """Match the nominal clump spans and local axes for the same seeded feed."""
    spans = (np.ptp(OFFSETS, axis=0) + 2 * RADIUS) * scale
    v, f, moments = bean_mesh(spans, shape, segments)
    # Rotate +90 degrees around Y, retaining winding and the paired principal axes.
    return v[:, ::-1] * [1, 1, -1], f, moments[::-1]


def bean_mesh(dimensions, shape="grooved", segments=32):
    """Return centroid-relative vertices, outward triangles and principal inertia per mass (mm²).

    The local axes are thickness, width, length. Both profiles are symmetric
    across Y and Z, so X/Y/Z remain principal axes even with the groove.
    """
    length, width, thick = dimensions
    if not length >= width >= thick > 0 or segments < 16 or segments % 4:
        raise ValueError("expected descending positive dimensions and a multiple of four segments >= 16")
    phi = np.arange(segments) * (2 * np.pi / segments)
    phi -= .18 * np.sin(2 * phi)  # concentrate samples across the central groove
    lat = np.linspace(-np.pi/2, np.pi/2, segments//2 + 1)[1:-1, None]
    x = np.cos(lat) * np.cos(phi)
    y = np.cos(lat) * np.sin(phi)
    z = np.broadcast_to(np.sin(lat), x.shape)
    if shape == "grooved":
        # Assumed flat-side profile, not a scan. Clip the -X dome at 45%
        # of its radius, indent the flat face along Z, tapering at both ends.
        cut = np.maximum(-x - .45, 0)
        x += cut * (1 + .30 * np.exp(-(y / .12)**2))
    elif shape != "ellipsoid":
        raise ValueError("unknown mesh profile")
    rings = np.stack((x, y, z), axis=-1).reshape(-1, 3)
    v = np.vstack(([0, 0, -1], rings, [0, 0, 1]))
    v *= np.array([thick, width, length]) / np.ptp(v, axis=0)

    # Reflect the diagonal on opposite halves of the surface to preserve symmetry.
    idx = np.arange(1, len(v) - 1).reshape(-1, segments)
    nxt = np.roll(idx, -1, axis=1)
    i, j = idx[:-1], nxt[:-1]
    k, m = i + segments, j + segments
    rows = np.arange(len(idx) - 1)[:, None] < (len(idx) - 1) // 2
    cols = np.arange(segments)[None, :] < segments // 2
    quad_a = np.stack((np.stack((i, j, m), axis=-1), np.stack((i, m, k), axis=-1)), axis=2)
    quad_b = np.stack((np.stack((i, j, k), axis=-1), np.stack((j, m, k), axis=-1)), axis=2)
    body = np.where((rows == cols)[:, :, None, None], quad_a, quad_b).reshape(-1, 3)
    south = np.column_stack((np.zeros(segments, int), nxt[0], idx[0]))
    north = np.column_stack((idx[-1], nxt[-1], np.full(segments, len(v) - 1, int)))
    f = np.vstack((south, body, north))

    # Signed tetrahedra with the origin. Uniform density, independent of total mass.
    det = np.linalg.det(v[f])
    v -= det @ v[f].sum(axis=1) / (4 * det.sum())
    tri = v[f]
    det = np.linalg.det(tri)
    mean_sq = det @ ((tri**2).sum(axis=1) + tri.sum(axis=1)**2) / (20 * det.sum())
    return v, f, mean_sq.sum() - mean_sq
