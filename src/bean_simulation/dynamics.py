# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Five-sphere pours sampled every millisecond. No hardware-to-hardware contacts."""
from importlib.metadata import version
import math
from math import cos, pi, sqrt
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .engine import BEAN_MU, MM, RESTITUTION, _template, grain_inertia, load_grain, materials


def _configure_deme_cache():
    """Reuse compiled DEME CUDA kernels across runs unless the caller overrides the env var."""
    if "DEME_PERSISTENT_JITIFY_CACHE" in os.environ:
        return
    try:
        cache_dir = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "bean-simulation"
        cache_dir.mkdir(parents=True, exist_ok=True)
        os.environ["DEME_PERSISTENT_JITIFY_CACHE"] = str(cache_dir / f"deme-jit-{version('deme')}.bin")
    except OSError:
        pass


def _scene_bounds(scene, motion, xyz):
    """Tight swept world bounds (mm) for initial beans, moving walls and sensors, plus a sink plane."""
    low = xyz.min(0) - 15.0
    high = xyz.max(0) + 15.0
    wall_min_z = math.inf
    for name, (v, _, pivot) in scene.walls.items():
        drive = motion.get(name, {})
        if "rpm" in drive:
            r_yz = float(np.linalg.norm(v[:, 1:], axis=1).max())
            w_lo = pivot + np.array([float(v[:, 0].min()), -r_yz, -r_yz])
            w_hi = pivot + np.array([float(v[:, 0].max()), r_yz, r_yz])
        else:
            amp = 2.0 * np.abs(drive.get("amplitude_mm", 0.0))
            w_lo = pivot + v.min(0) - amp
            w_hi = pivot + v.max(0) + amp
        wall_min_z = min(wall_min_z, float(w_lo[2]))
        low = np.minimum(low, w_lo)
        high = np.maximum(high, w_hi)
    sensor_min_z = math.inf
    for center, radius in scene.sensors.values():
        sensor_min_z = min(sensor_min_z, float(center[2]))
        low = np.minimum(low, center - np.array([radius, radius, 0.0]))
        high = np.maximum(high, center + np.array([radius, radius, 0.0]))
    sink_z = min(wall_min_z, sensor_min_z) - 20.0
    low[2] = min(low[2], sink_z)
    return low, high, sink_z


def _check_wall_motion(name, track, drive, origin_mm, t, start, stop):
    """Verify moving walls track their prescribed pose rather than wrapping or stalling."""
    elapsed = min(max(t - start, 0.0), stop - start)
    actual_mm = np.asarray(track.Pos(), dtype=float) / MM
    if not np.isfinite(actual_mm).all():
        raise RuntimeError(f"{name}: nonfinite wall position at {t:.3f} s")
    if "rpm" in drive:
        if float(np.max(np.abs(actual_mm - origin_mm))) > 0.05:
            raise RuntimeError(f"{name}: rotating wall drifted from pivot at {t:.3f} s")
        qx, qy, qz, qw = track.OriQ()
        if not np.isfinite([qx, qy, qz, qw]).all():
            raise RuntimeError(f"{name}: nonfinite wall orientation at {t:.3f} s")
        expected = drive["rpm"] * pi / 30.0 * elapsed
        actual = 2.0 * math.atan2(qx, qw)
        err = abs((actual - expected + pi) % (2.0 * pi) - pi)
        if err > math.radians(0.5) or math.hypot(qy, qz) > 0.01:
            raise RuntimeError(f"{name}: prescribed rotation missed by {math.degrees(err):.2f} deg at {t:.3f} s")
    else:
        omega = 2.0 * pi * drive["hz"]
        expected_mm = origin_mm + np.asarray(drive["amplitude_mm"], dtype=float) * (1.0 - cos(omega * elapsed))
        err = float(np.max(np.abs(actual_mm - expected_mm)))
        if err > 0.05:
            raise RuntimeError(f"{name}: prescribed translation missed by {err:.3f} mm at {t:.3f} s")


def cpu(scene, study, xyz, q, beans):
    import pybullet as pb

    client = pb.connect(pb.DIRECT)
    if client < 0:
        raise RuntimeError("cannot open PyBullet DIRECT")
    ctx = dict(physicsClientId=client)
    try:
        # mm, g, s. Bullet multiplies the per-body friction and restitution.
        pb.setGravity(0, 0, -9810, **ctx)
        pb.setPhysicsEngineParameter(fixedTimeStep=study.dt, numSolverIterations=30, **ctx)
        for v, f, pivot in scene.walls.values():
            shape = pb.createCollisionShape(pb.GEOM_MESH, vertices=(v + pivot).tolist(),
                                            indices=f.ravel().tolist(),
                                            flags=pb.GEOM_FORCE_CONCAVE_TRIMESH, **ctx)
            if shape < 0:
                raise RuntimeError("failed to create wall")
            wall = pb.createMultiBody(0, shape, **ctx)
            pb.changeDynamics(wall, -1, lateralFriction=study.mu / sqrt(BEAN_MU),
                              restitution=study.wall_restitution / sqrt(RESTITUTION), **ctx)
        shapes = {}
        ids = []
        for p, rot, bean in zip(xyz, q, beans, strict=True):
            if bean not in shapes:
                offsets, radius = bean.geometry()
                shapes[bean] = pb.createCollisionShapeArray(
                    [pb.GEOM_SPHERE] * len(offsets), radii=[radius] * len(offsets),
                    collisionFramePositions=offsets.tolist(), **ctx)
                if shapes[bean] < 0:
                    raise RuntimeError("failed to create bean")
            # Reduced coordinates clamp the base speed to 100 world units/s,
            # which in this mm world corrupts even the first 40 ms of a drop.
            body = pb.createMultiBody(bean.mass_g, shapes[bean], basePosition=p.tolist(),
                                      baseOrientation=rot.tolist(), useMaximalCoordinates=True, **ctx)
            pb.changeDynamics(body, -1, lateralFriction=sqrt(BEAN_MU), restitution=sqrt(RESTITUTION),
                              rollingFriction=.05, linearDamping=0., **ctx)
            ids.append(body)
        substeps = round(.001 / study.dt)
        for _ in range(study.duration_ms):
            for _ in range(substeps):
                pb.stepSimulation(**ctx)
            yield np.array([pb.getBasePositionAndOrientation(i, **ctx)[0] for i in ids])
    finally:
        pb.disconnect(client)


def prescribe(s, family, motion, start, stop, origin=(0., 0., 0.)):
    if not motion:
        s.SetFamilyFixed(family)
        return
    active = f"(t >= {start} && t < {stop})"
    if "rpm" in motion:
        s.SetFamilyPrescribedLinVel(family, "0", "0", "0")
        s.SetFamilyPrescribedAngVel(family, f"({active} ? {motion['rpm'] * pi / 30} : 0.)", "0", "0")
    else:
        omega = 2 * pi * motion["hz"]
        phase = f"({omega} * (t - {start}))"
        amplitudes = np.asarray(motion["amplitude_mm"]) * MM
        s.SetFamilyPrescribedPosition(family, *[
            f"({o} + ({active} ? {a} * (1 - cos{phase}) : 0.))"
            for o, a in zip(origin, amplitudes, strict=True)])
        s.SetFamilyPrescribedLinVel(family, *[
            f"({active} ? {a * omega} * sin{phase} : 0.)" for a in amplitudes])
        s.SetFamilyPrescribedAngVel(family, "0", "0", "0")


def xpbd(scene, study, xyz, q, beans):
    from . import xpbd as xpbd_solver

    yield from xpbd_solver.pour(scene, study, xyz, q, beans)


def _deme_batch_chunk(scene, study, runs):
    """Run K independent seeded copies of a scene tiled on an XY grid inside one DEME solver."""
    _configure_deme_cache()
    import deme as de

    k_runs = len(runs)
    free, gone = 1, 2
    s = de.DEMSolver(1)
    s.SetVerbosity("ERROR")
    material, wall_mat = materials(s, study.mu, study.wall_restitution)

    all_xyz = np.vstack([r[0] for r in runs])
    low, high, sink_z = _scene_bounds(scene, study.motion, all_xyz)
    shift = 0.5 * (low + high)
    span_x = float(high[0] - low[0]) + 100.0
    span_y = float(high[1] - low[1]) + 100.0
    cols = math.ceil(math.sqrt(k_runs))
    rows = math.ceil(k_runs / cols)
    tile_offsets = [
        np.array([((k % cols) - (cols - 1) / 2.0) * span_x,
                  ((k // cols) - (rows - 1) / 2.0) * span_y, 0.0])
        for k in range(k_runs)
    ]

    unique_beans = list(dict.fromkeys(b for _, _, beans in runs for b in beans))
    templates = {b: load_grain(s, material, *b.geometry(), b.mass_g) for b in unique_beans}
    clump_templates = [templates[b] for _, _, beans in runs for b in beans]
    placed_xyz = np.vstack([((xyz + offset - shift) * MM) for (xyz, _, _), offset in zip(runs, tile_offsets, strict=True)])
    all_q = np.vstack([q for _, q, _ in runs])
    counts = [len(xyz) for xyz, _, _ in runs]
    slices = []
    cursor = 0
    for count in counts:
        slices.append(slice(cursor, cursor + count))
        cursor += count

    batch = s.AddClumps(clump_templates, placed_xyz.tolist())
    batch.SetFamily(free)
    grains = s.Track(batch)
    s.SetFamilyFixed(gone)
    s.DisableContactBetweenFamilies(gone, free)
    s.DisableContactBetweenFamilies(gone, gone)

    wall_families = []
    startup_checks = []
    moving = []
    next_family = 3
    with TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        for wall_idx, (name, (v, f, pivot)) in enumerate(scene.walls.items()):
            drive = study.motion.get(name, {})
            is_trans = bool(drive) and "rpm" not in drive
            template = _template(s, wall_mat, tmp_dir / f"wall_{wall_idx}.obj", v, f)
            shared_family = None if is_trans else next_family
            if shared_family is not None:
                prescribe(s, shared_family, drive, study.start, study.stop)
                wall_families.append(shared_family)
                next_family += 1
            for k, offset in enumerate(tile_offsets):
                origin_mm = pivot + offset - shift
                fam = next_family if is_trans else shared_family
                if is_trans:
                    prescribe(s, fam, drive, study.start, study.stop, origin_mm * MM)
                    wall_families.append(fam)
                    next_family += 1
                obj = s.AddMeshFromTemplate(template, (origin_mm * MM).tolist())
                obj.SetFamily(fam)
                obj.SetContactRadius(0.0)
                obj.SetMass(1.0)
                obj.SetMOI([1.0, 1.0, 1.0])
                track = s.Track(obj)
                startup_checks.append((name, track, v, pivot + offset))
                if drive:
                    moving.append((name, track, drive, origin_mm))
        for idx, fam in enumerate(wall_families):
            s.DisableContactBetweenFamilies(fam, gone)
            for other in wall_families[:idx + 1]:
                s.DisableContactBetweenFamilies(fam, other)

        grid_lo = low + np.min(tile_offsets, axis=0) - shift - 50.0
        grid_hi = high + np.max(tile_offsets, axis=0) - shift + 50.0
        s.InstructBoxDomainDimension(*np.stack((grid_lo * MM, grid_hi * MM), axis=1).tolist())
        s.SetGravitationalAcceleration([0, 0, -9.81])
        s.SetTimeStepSize(study.dt)
        max_drop_m = max(0.0, float(high[2] - sink_z) * MM)
        max_vel = max(5.0, 1.5 * sqrt(2.0 * 9.81 * max_drop_m))
        s.SetMaxVelocity(max_vel)
        s.SetErrorOutVelocity(max(30.0, 2.0 * max_vel))
        # Fixed ~3x bean-length bins prevent DEME from shrinking bins across long CAD wall triangles.
        max_bean_len = max(b.length_mm for b in unique_beans)
        s.SetInitBinSize(max(0.0315, 3.0 * max_bean_len * MM))
        s.DisableAdaptiveBinSize()
        s.SetMeshParticlesLowPoly(True)
        s.SetCDUpdateFreq(20)
        s.Initialize()

        first = grains.GetOwnerID()
        all_beans = [b for _, _, beans in runs for b in beans]
        masses = [b.mass_g * 0.001 for b in all_beans]
        moments = [grain_inertia(*b.geometry(), b.mass_g) for b in all_beans]
        if (not np.allclose(s.GetOwnerMass(first, len(all_beans)), masses, rtol=1e-5, atol=0)
                or not np.allclose(s.GetOwnerMOI(first, len(all_beans)), moments, rtol=1e-5, atol=0)
                or not np.allclose(s.GetOwnerPosition(first, len(all_beans)), placed_xyz, atol=1e-6, rtol=0)):
            raise RuntimeError("DEME bean order, mass, inertia or placement differs from the requested lot")
        s.SetOwnerOriQ(first, all_q.tolist())
        for name, track, v, world_pivot in startup_checks:
            if not np.allclose(np.asarray(track.GetMeshNodesGlobal()) / MM + shift, v + world_pivot, rtol=0, atol=0.001):
                raise RuntimeError(f"{name}: solver geometry differs from scene")

        deactivated = np.zeros(len(all_beans), dtype=bool)
        for step in range(1, study.duration_ms + 1):
            s.DoDynamicsThenSync(0.001 - study.dt / 2)
            t = step / 1000
            if abs(s.GetSimTime() - t) > study.dt / 2:
                raise RuntimeError("DEME time drift")
            for name, track, drive, origin_mm in moving:
                _check_wall_motion(name, track, drive, origin_mm, t, study.start, study.stop)
            raw = np.asarray(s.GetOwnerPosition(first, len(all_beans))).reshape(-1, 3) / MM + shift
            fallen = ~deactivated & (raw[:, 2] < sink_z)
            if np.any(fallen):
                for idx in np.flatnonzero(fallen):
                    s.SetOwnerFamily(first + int(idx), gone)
                deactivated |= fallen
            yield [raw[sl] - offset for sl, offset in zip(slices, tile_offsets, strict=True)]


def deme_batch(scene, study, runs):
    """Run K independent seeded pours on DEME, chunking automatically within DEME's family limit."""
    if not runs:
        return []
    n_trans = sum(1 for name in scene.walls if study.motion.get(name) and "rpm" not in study.motion[name])
    n_shared = len(scene.walls) - n_trans
    max_chunk = len(runs) if not n_trans else max(1, (238 - n_shared) // n_trans)
    if len(runs) <= max_chunk:
        traces = [[xyz] for xyz, _, _ in runs]
        for step_frames in _deme_batch_chunk(scene, study, runs):
            for trace, frame in zip(traces, step_frames, strict=True):
                trace.append(frame)
        return traces
    results = []
    for i in range(0, len(runs), max_chunk):
        chunk = runs[i:i + max_chunk]
        traces = [[xyz] for xyz, _, _ in chunk]
        for step_frames in _deme_batch_chunk(scene, study, chunk):
            for trace, frame in zip(traces, step_frames, strict=True):
                trace.append(frame)
        results.extend(traces)
    return results


def deme(scene, study, xyz, q, beans):
    for frames in _deme_batch_chunk(scene, study, [(xyz, q, beans)]):
        yield frames[0]
