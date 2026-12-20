# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Bean parameters and DEME adapter. Importing it needs only NumPy. Solver lengths and masses use SI."""
import numpy as np

MM = 1e-3
BEAN_MU = .45
RESTITUTION = .35
ROLLING = .05


def xpbd_wall_mu(pair_mu):
    """XPBD averages sliding coefficients. Hardware pairs are disabled."""
    wall_mu = 2 * pair_mu - BEAN_MU
    if wall_mu < 0:
        raise ValueError(f"XPBD bean-wall friction must be at least {BEAN_MU / 2}")
    return wall_mu


def materials(s, mu=.35, wall_restitution=RESTITUTION):
    # Timemore nominal pair parameters and softened beans. DEME uses SI.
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


def _template(solver, material, path, vertices, faces):
    """Load pivot-relative mm vertices and zero-based faces. The caller constrains the axes."""
    with path.open("w") as f:
        np.savetxt(f, vertices * MM, fmt="v %.9f %.9f %.9f")
        np.savetxt(f, faces + 1, fmt="f %d %d %d")
    template = solver.LoadMeshType(str(path), material)
    template.SplitIntoConvexPatches(15.0)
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


def add_mesh_grain(solver, material, path, geometry, origin, family, mass_g, orientation):
    """Load bean_mesh output at a center in mm with a local-to-world XYZW rotation."""
    return add_mesh_grains(solver, material, path, geometry, [origin], family, mass_g, [orientation])[0]


def add_mesh_grains(solver, material, path, geometry, origins, family, mass_g, orientations):
    """Instantiate one independent owner per pose from a single prepared mesh."""
    vertices, faces, moments = geometry
    template = _template(solver, material, path, vertices, faces)
    mass = mass_g * 1e-3
    template.SetMass(mass)
    template.SetMOI((moments * mass * MM**2).tolist())
    grains = []
    for origin, orientation in zip(np.asarray(origins) * MM, orientations, strict=True):
        obj = solver.AddMeshFromTemplate(template, origin.tolist())
        obj.SetFamily(family)
        obj.SetInitQuat(list(orientation))
        grains.append(solver.Track(obj))
    return grains


def contact_pairs(solver):
    """DEME owner pairs and global force on A in N. Exclude unloaded candidate pairs."""
    info = solver.GetContactDetailedInfo(1e-6)
    return zip(info.GetAOwner(), info.GetBOwner(), info.GetForceA(), strict=True)
