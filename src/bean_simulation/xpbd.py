# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Optional Newton CUDA solver for rigid clump pours. Device motion belongs to the caller."""
import math

import newton
import numpy as np
import warp as wp

from .engine import BEAN_MU, MM, RESTITUTION, ROLLING, grain_inertia


def material(mu, radius):
    """Use a rolling lever arm proportional to the sphere radius in metres."""
    return newton.ModelBuilder.ShapeConfig(
        density=0., mu=mu, margin=0., gap=0., collision_filter_parent=False,
        friction_mode=newton.ShapeFrictionMode.SLIDING_ROLLING, mu_rolling=ROLLING*radius*MM,
        mu_torsional=0., restitution=RESTITUTION)


def add_clumps(builder, positions, rotations, offsets, radius, mass_g):
    """Add one free body per XYZW pose. Overlapping spheres contribute no extra mass."""
    cfg = material(BEAN_MU, radius)
    inertia = wp.mat33(np.diag(grain_inertia(offsets, radius, mass_g)).ravel().tolist())
    shifts = [wp.transform(wp.vec3(*(offset*MM)), wp.quat_identity()) for offset in offsets]
    for pos, quat in zip(positions, rotations, strict=True):
        pose = wp.transform(wp.vec3(*(pos*MM)), wp.quat(*quat))
        body = builder.add_body(xform=pose, mass=mass_g*.001, inertia=inertia, lock_inertia=True)
        for shift in shifts:
            builder.add_shape_sphere(body, xform=shift, radius=radius*MM, cfg=cfg)


@wp.kernel
def _record_contact_counts(counts: wp.array[int], peak: wp.array[int]):
    # Newton 1.9 contact_counters contains the rigid count and reduction overflow in slots 0 and 2.
    peak[0] = wp.max(peak[0], counts[0])
    peak[1] = peak[1] | counts[2]


def samples(model, *, dt, duration, iterations, before, after):
    """Run the caller's CUDA controls around each step. Yield SI transforms and peak contacts every ms."""
    steps = round(.001/dt)
    if steps < 2 or steps % 2 or not math.isclose(steps*dt, .001):
        raise ValueError("need an even number of substeps per millisecond")
    pipeline = newton.CollisionPipeline(model, broad_phase="sap", rigid_contact_max=16384,
                                        soft_contact_max=0, max_triangle_pairs=262144, shape_pairs_max=131072)
    contacts = pipeline.contacts()
    peak = wp.zeros(2, dtype=wp.int32, device=model.device)
    solver = newton.solvers.SolverXPBD(model, iterations=iterations, enable_restitution=True)
    state, other = model.state(), model.state()
    control = model.control()

    def step(src, dst):
        before(src, control)
        pipeline.collide(src, contacts)
        solver.step(src, dst, control, contacts, dt)
        after(dst, control)
        wp.launch(_record_contact_counts, dim=1, inputs=[contacts.contact_counters, peak])

    # Warm up with two actual steps. The captured pair returns the result to the same state buffer.
    step(state, other)
    step(other, state)
    with wp.ScopedCapture(device=model.device) as capture:
        step(state, other)
        step(other, state)
    for i in range(round(duration*1000)):
        for _ in range(steps//2 - (i == 0)):
            wp.capture_launch(capture.graph)
        count, overflow = peak.numpy()
        if overflow or count >= contacts.rigid_contact_max:
            raise RuntimeError("XPBD contact capacity reached")
        pose = state.body_q.numpy()
        if not np.isfinite(pose).all():
            raise RuntimeError("nonfinite XPBD pose")
        yield pose, int(count)
