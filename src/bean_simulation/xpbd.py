# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Optional Newton CUDA XPBD stepping loop. The caller builds the model and drives the device."""
import math

import newton
import numpy as np
import warp as wp


from .engine import (
    BEAN_MU,
    MM,
    RESTITUTION,
    ROLLING,
    _validate_xpbd_contact_matching,
    _xpbd_moving_wall_gap,
    _xpbd_origin,
    _xpbd_wall_frame,
    grain_inertia,
    xpbd_wall_mu,
)


@wp.kernel
def _record_contact_counts(counts: wp.array[int], peak: wp.array[int]):
    # Newton 1.9 contact_counters contains the rigid count and reduction overflow in slots 0 and 2.
    peak[0] = wp.max(peak[0], counts[0])
    peak[1] = peak[1] | counts[2]


@wp.kernel
def _record_pipeline_overflow(
    counts: wp.array[int],
    max_contacts: int,
    broad_phase_count: wp.array[int],
    max_broad_phase: int,
    triangle_count: wp.array[int],
    max_triangle: int,
    peak: wp.array[int],
):
    # Latch peak rigid contacts and any rigid/reduction/broad-phase/triangle-pair overflow.
    peak[0] = wp.max(peak[0], counts[0])
    ovf = counts[2]
    if counts[0] >= max_contacts:
        ovf = 1
    if broad_phase_count[0] > max_broad_phase:
        ovf = 1
    if triangle_count[0] > max_triangle:
        ovf = 1
    peak[1] = peak[1] | ovf


def _substeps(dt):
    steps = round(.001 / dt)
    if steps < 2 or steps % 2 or not math.isclose(steps * dt, .001):
        raise ValueError("need an even number of substeps per millisecond")
    return steps


def _capture_pair(device, step, state, other):
    # Warm up with two actual steps. The captured pair returns the result to the same state buffer.
    step(state, other)
    step(other, state)
    with wp.ScopedCapture(device=device) as capture:
        step(state, other)
        step(other, state)
    return capture.graph


def _pipeline_overflow_inputs(pipeline, contacts, peak, device):
    zero = wp.zeros(1, dtype=wp.int32, device=device)
    np_phase = pipeline.narrow_phase
    tri_count = np_phase.triangle_pairs_count if np_phase.triangle_pairs_count is not None else zero
    tri_max = int(np_phase.max_triangle_pairs) if np_phase.triangle_pairs_count is not None else 0
    return [
        contacts.contact_counters,
        int(contacts.rigid_contact_max),
        pipeline.broad_phase_pair_count,
        int(pipeline.shape_pairs_max),
        tri_count,
        tri_max,
        peak,
    ]


def samples(model, *, dt, duration, iterations, before, after,
            rigid_contact_max=16384, max_triangle_pairs=262144, shape_pairs_max=131072,
            enable_restitution=False, contact_matching="disabled",
            contact_matching_pos_threshold=5e-4):
    """Run the caller's CUDA controls around each step. Yield SI transforms and peak contacts every ms.

    Build caller-owned models near the origin to avoid FP32 resting creep. Set
    ``contact_matching="sticky"`` to persist contact witnesses across steps (experimental in Newton 1.9).
    """
    _validate_xpbd_contact_matching(contact_matching, contact_matching_pos_threshold)
    steps = _substeps(dt)
    pipeline = newton.CollisionPipeline(
        model, broad_phase="sap", rigid_contact_max=rigid_contact_max,
        soft_contact_max=0, max_triangle_pairs=max_triangle_pairs,
        shape_pairs_max=shape_pairs_max, verify_buffers=False,
        contact_matching=contact_matching,
        contact_matching_pos_threshold=float(contact_matching_pos_threshold),
    )
    contacts = pipeline.contacts()
    peak = wp.zeros(2, dtype=wp.int32, device=model.device)
    overflow_inputs = _pipeline_overflow_inputs(pipeline, contacts, peak, model.device)
    solver = newton.solvers.SolverXPBD(model, iterations=iterations, enable_restitution=bool(enable_restitution))
    state, other = model.state(), model.state()
    control = model.control()

    def step(src, dst):
        before(src, control)
        pipeline.collide(src, contacts)
        solver.step(src, dst, control, contacts, dt)
        after(dst, control)
        wp.launch(_record_pipeline_overflow, dim=1, inputs=overflow_inputs)

    graph = _capture_pair(model.device, step, state, other)
    for i in range(round(duration * 1000)):
        for _ in range(steps // 2 - (i == 0)):
            wp.capture_launch(graph)
        count, overflow = peak.numpy()
        if overflow or count >= contacts.rigid_contact_max:
            raise RuntimeError("XPBD contact capacity reached")
        pose = state.body_q.numpy()
        if not np.isfinite(pose).all():
            raise RuntimeError("nonfinite XPBD pose")
        yield pose, int(count)


@wp.kernel
def _drive_kinematic_walls(
    step: wp.array[int],
    dt: float,
    start: float,
    stop: float,
    pivots: wp.array[wp.vec3],
    amps: wp.array[wp.vec3],
    omegas: wp.array[float],
    rpms: wp.array[float],
    body_q: wp.array[wp.transform],
    body_qd: wp.array[wp.spatial_vector],
):
    i = wp.tid()
    t = float(step[0]) * dt
    active = t >= start and t < stop
    elapsed = wp.clamp(t - start, 0.0, stop - start)
    pivot = pivots[i]
    omega_rot = rpms[i]
    if omega_rot != 0.0:
        angle = omega_rot * elapsed
        rot = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), angle)
        body_q[i] = wp.transform(pivot, rot)
        wx = omega_rot if active else 0.0
        body_qd[i] = wp.spatial_vector(0.0, 0.0, 0.0, wx, 0.0, 0.0)
    else:
        w = omegas[i]
        phase = w * elapsed
        amp = amps[i]
        factor = (1.0 - wp.cos(phase)) if active else 0.0
        vfactor = (w * wp.sin(phase)) if active else 0.0
        body_q[i] = wp.transform(pivot + amp * factor, wp.quat_identity())
        v = amp * vfactor
        body_qd[i] = wp.spatial_vector(v[0], v[1], v[2], 0.0, 0.0, 0.0)


@wp.kernel
def _advance_step(step: wp.array[int]):
    step[0] += 1


def pour(scene, study, xyz, q, beans, *, iterations=4,
         enable_restitution=False, contact_matching="disabled",
         contact_matching_pos_threshold=5e-4):
    """Run a study pour on Newton CUDA XPBD, yielding (N, 3) bean centroids in mm every ms.

    Recentres walls and initial bean poses on the initial bean midpoint so FP32 solver coordinates
    stay near zero. Uses inelastic contacts (``enable_restitution=False``) and a speed-sized contact
    gap on moving walls only so receding kinematic walls neither drop contacts nor corrupt Coulomb
    friction through Newton 1.9's post-friction restitution pass.
    """
    _validate_xpbd_contact_matching(contact_matching, contact_matching_pos_threshold)
    wall_mu = xpbd_wall_mu(study.mu)
    centre = _xpbd_origin(xyz)
    wp.config.log_level = wp.LOG_WARNING
    builder = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))

    mean_radius = float(np.mean([b.thickness_mm / 2.0 for b in beans]))
    wall_cfg_kwargs = dict(
        density=0.0, mu=wall_mu, margin=0.0, collision_filter_parent=False,
        friction_mode=newton.ShapeFrictionMode.SLIDING_ROLLING,
        mu_rolling=ROLLING * mean_radius * MM, mu_torsional=0.0, restitution=study.wall_restitution,
    )
    static_wall_cfg = newton.ModelBuilder.ShapeConfig(gap=0.0, **wall_cfg_kwargs)

    # Place kinematic moving walls first so bean body indices start cleanly at n_moving.
    moving_specs = []
    hardware_shapes = []
    ordered_walls = sorted(scene.walls.items(), key=lambda item: 0 if study.motion.get(item[0]) else 1)
    for name, (v, f, pivot) in ordered_walls:
        drive = study.motion.get(name, {})
        v_local, pivot_local = _xpbd_wall_frame(v, pivot, drive, centre)
        mount = wp.transform(wp.vec3(*(pivot_local * MM)), wp.quat_identity())
        if drive:
            body = builder.add_body(xform=mount, is_kinematic=True)
            moving_specs.append((
                pivot_local * MM,
                np.asarray(drive.get("amplitude_mm", (0.0, 0.0, 0.0)), dtype=float) * MM,
                2.0 * math.pi * float(drive.get("hz", 0.0)),
                float(drive.get("rpm", 0.0)) * math.pi / 30.0,
            ))
            shape_xform = wp.transform_identity()
            wall_cfg = newton.ModelBuilder.ShapeConfig(
                gap=_xpbd_moving_wall_gap(v_local, drive, study.dt), **wall_cfg_kwargs,
            )
        else:
            body = -1
            shape_xform = mount
            wall_cfg = static_wall_cfg
        mesh = newton.Mesh(np.asarray(v_local * MM, dtype="f"), f.astype("i").ravel(), compute_inertia=False)
        shape = builder.add_shape_mesh(body, xform=shape_xform, mesh=mesh, cfg=wall_cfg)
        for other in hardware_shapes:
            builder.add_shape_collision_filter_pair(other, shape)
        hardware_shapes.append(shape)

    clump_cache = {}
    for pos, rot, bean in zip(xyz, q, beans, strict=True):
        cached = clump_cache.get(bean)
        if cached is None:
            offsets, radius = bean.geometry()
            cfg = newton.ModelBuilder.ShapeConfig(
                density=0.0, mu=BEAN_MU, margin=0.0, gap=0.0, collision_filter_parent=False,
                friction_mode=newton.ShapeFrictionMode.SLIDING_ROLLING,
                mu_rolling=ROLLING * radius * MM, mu_torsional=0.0, restitution=RESTITUTION,
            )
            inertia = wp.mat33(np.diag(grain_inertia(offsets, radius, bean.mass_g)).ravel().tolist())
            shifts = [wp.transform(wp.vec3(*(off * MM)), wp.quat_identity()) for off in offsets]
            cached = (cfg, inertia, shifts, float(radius * MM), float(bean.mass_g * 0.001))
            clump_cache[bean] = cached
        cfg, inertia, shifts, r_m, mass_kg = cached
        pose = wp.transform(wp.vec3(*((pos - centre) * MM)), wp.quat(*rot))
        body = builder.add_body(xform=pose, mass=mass_kg, inertia=inertia, lock_inertia=True)
        for shift in shifts:
            builder.add_shape_sphere(body, xform=shift, radius=r_m, cfg=cfg)

    model = builder.finalize(device="cuda:0")
    n_moving = len(moving_specs)
    if n_moving:
        step = wp.zeros(1, dtype=wp.int32, device=model.device)
        pivots = wp.array([s[0] for s in moving_specs], dtype=wp.vec3, device=model.device)
        amps = wp.array([s[1] for s in moving_specs], dtype=wp.vec3, device=model.device)
        omegas = wp.array([s[2] for s in moving_specs], dtype=wp.float32, device=model.device)
        rpms = wp.array([s[3] for s in moving_specs], dtype=wp.float32, device=model.device)

        def before(state, _control):
            wp.launch(_drive_kinematic_walls, dim=n_moving, inputs=[
                step, study.dt, study.start, study.stop, pivots, amps, omegas, rpms,
                state.body_q, state.body_qd,
            ])

        def after(_state, _control):
            wp.launch(_advance_step, dim=1, inputs=[step])
    else:
        def before(_state, _control):
            pass

        def after(_state, _control):
            pass

    contact_cap = max(16384, 32 * len(beans))
    stream = samples(
        model, dt=study.dt, duration=study.duration_ms / 1000.0,
        iterations=iterations, before=before, after=after,
        rigid_contact_max=contact_cap,
        enable_restitution=enable_restitution,
        contact_matching=contact_matching,
        contact_matching_pos_threshold=contact_matching_pos_threshold,
    )
    for pose, _ in stream:
        yield np.asarray(pose[n_moving:, :3], dtype=float) / MM + centre
