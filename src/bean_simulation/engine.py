# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Bean parameters and DEME adapter. Importing it needs only NumPy. Solver lengths and masses use SI."""
import math

import numpy as np

MM = 1e-3
BEAN_MU = .45
RESTITUTION = .35
ROLLING = .05
XPBD_MIN_MOVING_WALL_GAP = 1e-5


def xpbd_wall_mu(pair_mu):
    """XPBD averages sliding coefficients. Hardware pairs are disabled."""
    wall_mu = 2 * pair_mu - BEAN_MU
    if wall_mu < 0:
        raise ValueError(f"XPBD bean-wall friction must be at least {BEAN_MU / 2}")
    return wall_mu


def _xpbd_origin(xyz):
    """Bean-centred recentring origin (mm) so FP32 Newton coordinates stay near zero."""
    pts = np.asarray(xyz, dtype=float)
    if pts.ndim != 2 or pts.shape[0] < 1 or pts.shape[1] != 3 or not np.isfinite(pts).all():
        raise ValueError("expected finite bean positions shaped (N >= 1, 3)")
    return 0.5 * (pts.min(axis=0) + pts.max(axis=0))


def _xpbd_wall_frame(vertices, pivot, drive, centre):
    """Return (local_vertices_mm, local_pivot_mm) centred near zero without altering wall motion."""
    v = np.asarray(vertices, dtype=float)
    p = np.asarray(pivot, dtype=float)
    c = np.asarray(centre, dtype=float)
    if not drive:
        return v + (p - c), np.zeros(3, dtype=float)
    if "rpm" in drive:
        return v, p - c
    v_mid = 0.5 * (v.min(axis=0) + v.max(axis=0))
    return v - v_mid, (p + v_mid) - c


def _xpbd_moving_wall_gap(vertices, drive, dt):
    """Contact detection gap (m) for a wall; nonzero only on moving walls to prevent receding-step dropouts."""
    if not drive:
        return 0.0
    if type(dt) not in (float, int) or not math.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt must be positive and finite")
    if "rpm" in drive:
        v = np.asarray(vertices, dtype=float)
        r_yz = float(np.linalg.norm(v[:, 1:], axis=1).max()) * MM
        v_max = abs(float(drive["rpm"])) * math.pi / 30.0 * r_yz
    else:
        amp_m = float(np.linalg.norm(np.asarray(drive.get("amplitude_mm", (0.0, 0.0, 0.0)), dtype=float))) * MM
        v_max = 2.0 * math.pi * abs(float(drive.get("hz", 0.0))) * amp_m
    return max(XPBD_MIN_MOVING_WALL_GAP, 2.0 * v_max * float(dt))


def _validate_xpbd_contact_matching(contact_matching, pos_threshold):
    if contact_matching not in ("disabled", "latest", "sticky"):
        raise ValueError(f"contact_matching must be 'disabled', 'latest' or 'sticky', got {contact_matching!r}")
    if (type(pos_threshold) not in (float, int) or not math.isfinite(pos_threshold)
            or pos_threshold < 0.0):
        raise ValueError("contact_matching_pos_threshold must be a finite nonnegative number (metres)")


def materials(s, mu=.35, wall_restitution=RESTITUTION):
    # Nominal pair parameters and softened beans. DEME uses SI.
    bean = s.LoadMaterial(dict(E=1e7, nu=0.3, CoR=RESTITUTION, mu=BEAN_MU, Crr=ROLLING))
    wall = s.LoadMaterial(dict(E=3.5e9, nu=0.35, CoR=wall_restitution, mu=mu, Crr=ROLLING))
    for prop, val in (("mu", mu), ("Crr", ROLLING), ("CoR", wall_restitution)):
        s.SetMaterialPropertyPair(prop, bean, wall, val)
    return bean, wall


def grain_inertia(offsets, radius, mass_g):
    """Approximate principal inertia by the enclosing ellipsoid."""
    mass = mass_g * 1e-3
    a, b, c = (radius + np.abs(offsets).max(axis=0)) * MM
    return mass / 5 * np.array([b*b + c*c, a*a + c*c, a*a + b*b])


def load_grain(s, bean, offsets, radius, mass_g):
    mass = mass_g * 1e-3
    moi = grain_inertia(offsets, radius, mass_g)
    return s.LoadClumpType(mass, moi.tolist(), [float(radius * MM)] * len(offsets), (offsets * MM).tolist(), bean)


def _write_obj(path, vertices, faces):
    with path.open("w") as f:
        np.savetxt(f, vertices * MM, fmt="v %.9f %.9f %.9f")
        np.savetxt(f, faces + 1, fmt="f %d %d %d")


def _template(solver, material, path, vertices, faces):
    """Load pivot-relative mm vertices and zero-based faces. The caller constrains the axes."""
    v = np.asarray(vertices, dtype=float)
    f = np.asarray(faces)
    _write_obj(path, v, f)
    template = solver.LoadMeshType(str(path), material)
    template.SplitIntoConvexPatches(15.0)
    ids = np.asarray(template.GetPatchIDs())
    if len(ids) != len(f):
        raise RuntimeError(f"DEME returned {len(ids)} patch IDs for {len(f)} triangles")
    # DEME 3.2.0 only reads patch materials from the first GetNumPatches() triangles
    # (APIPrivate.cpp:932); reorder faces so every patch appears in that prefix.
    _, first = np.unique(ids, return_index=True)
    if len(ids) and int(first.max()) >= len(first):
        order = np.concatenate((first, np.setdiff1d(np.arange(len(ids)), first)))
        _write_obj(path, v, f[order])
        template = solver.LoadMeshType(str(path), material)
        template.SetPatchIDs(ids[order].tolist())
    return template


def add_mesh(solver, material, path, vertices, faces, origin, family, inertia=1.):
    """Hardware wall with one allowed rotation axis and its inertia in kg m²."""
    template = _template(solver, material, path, vertices, faces)
    obj = solver.AddMeshFromTemplate(template, (np.asarray(origin) * MM).tolist())
    obj.SetFamily(family)
    obj.SetContactRadius(0.)  # hardware remains a wall even when watertight
    obj.SetMass(1.0)
    obj.SetMOI([inertia] * 3)
    return solver.Track(obj)
