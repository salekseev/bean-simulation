# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Geometry and measurements in millimetres, grams, seconds and XYZW quaternions."""
import numpy as np

# Timemore's nominal five-sphere bean. Keep the clump inside a 5.25 mm bounding sphere.
OFFSETS = np.array([[-2.5, 0, 0], [0, 0, 0], [2.5, 0, 0], [0, 1, 0], [0, -1, 0]])
RADIUS = 2.75
MASS = 0.15


def inertia_x(scene, name):
    """Integrate y²+z² over signed tetrahedra from the hinge to each face. Solid PLA estimate."""
    triangles = scene[name][scene[name + "_faces"]] * 1e-3
    volume = np.linalg.det(triangles) / 6
    yz = triangles[:, :, 1:]
    moment = ((yz ** 2).sum(axis=1) + yz.sum(axis=1) ** 2).sum(axis=1) / 20
    return float(1240 * (volume @ moment))


def population(scene, count, seed, scale=1.0):
    """Jittered rain above the open hopper. Bounding spheres clear even before setting rotations."""
    rng = np.random.default_rng(seed)
    radius = (RADIUS + np.linalg.norm(OFFSETS, axis=1).max()) * scale
    pitch = 2 * radius + 1.0
    x0, x1, y0, y1 = scene["feed"]
    # Inscribed rectangle of the hopper opening, in CAD coordinates.
    x, y = np.meshgrid(np.arange(x0 + pitch / 2, x1 - pitch / 2, pitch),
                       np.arange(y0 + pitch / 2, y1 - pitch / 2, pitch))
    layer = np.c_[x.ravel(), y.ravel()]
    if not len(layer):
        raise ValueError("beans too large for the feed opening")
    xyz = np.empty((count, 3))
    for i in range(0, count, len(layer)):
        chunk = xyz[i:i + len(layer)]
        chunk[:, :2] = rng.permutation(layer)[:len(chunk)]
        chunk[:, 2] = scene["rim"] + pitch * (0.5 + i // len(layer))
    xyz += rng.uniform(-0.4, 0.4, xyz.shape)
    q = rng.normal(size=(count, 4))
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    return xyz, q


def arrivals(old, new, past, outlet, radius):
    """First downward centroid crossing, interpolated to the nozzle plane and clipped to its disk."""
    dz = old[:, 2] - new[:, 2]
    a = np.divide(old[:, 2] - outlet[2], dz, out=np.zeros_like(dz), where=dz > 0)
    xy = old[:, :2] + a[:, None] * (new[:, :2] - old[:, :2])
    return (~past & (old[:, 2] >= outlet[2]) & (new[:, 2] < outlet[2])
            & (np.linalg.norm(xy - outlet[:2], axis=1) <= radius))


def sphere_centers(positions, rotations, offsets):
    """World coordinates for a batch of identical clumps, including empty frames."""
    v = rotations[:, None, :3]
    return (np.asarray(positions)[:, None] + offsets
            + 2 * np.cross(v, np.cross(v, offsets) + rotations[:, None, 3:] * offsets))


def clump(dimensions, shape="cross"):
    """Local axes are thickness, width, length. Dimensions and returned radius are in mm."""
    length, width, thick = dimensions
    if not length >= width >= thick > 0:
        raise ValueError("expected descending positive bean dimensions")
    a, b = (length - thick) / 2, (width - thick) / 2
    if shape == "cross":
        return np.array([[0, 0, 0], [0, 0, a], [0, 0, -a], [0, -b, 0], [0, b, 0]]), thick / 2
    if shape != "shoulders":
        raise ValueError("unknown clump shape")
    # Extra spheres fill the scallops between the four tips. Slight taper toward
    # one end is an assumed shape perturbation, preserving the three caliper spans.
    angle = np.arange(12) * np.pi / 6
    y = b * np.cos(angle) * (1 - .15 * np.sin(angle))
    ring = np.c_[np.zeros_like(y), y, a * np.sin(angle)]
    return np.vstack([[0, 0, 0], ring]), thick / 2
