# SPDX-License-Identifier: MPL-2.0
"""Nominal five-sphere pours sampled every millisecond. No hardware contacts."""
from math import pi, sqrt
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from . import MASS, OFFSETS, RADIUS
from .engine import BEAN_MU, MM, RESTITUTION, add_mesh, load_grain, materials


def cpu(scene, study, xyz, q):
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
                              restitution=sqrt(RESTITUTION), **ctx)
        bean = pb.createCollisionShapeArray([pb.GEOM_SPHERE] * len(OFFSETS),
                                            radii=[RADIUS] * len(OFFSETS),
                                            collisionFramePositions=OFFSETS.tolist(), **ctx)
        if bean < 0:
            raise RuntimeError("failed to create bean")
        ids = []
        for p, rot in zip(xyz, q, strict=True):
            # Reduced coordinates clamp the base speed to 100 world units/s,
            # which in this mm world corrupts even the first 40 ms of a drop.
            body = pb.createMultiBody(MASS, bean, basePosition=p.tolist(),
                                      baseOrientation=rot.tolist(), useMaximalCoordinates=True, **ctx)
            pb.changeDynamics(body, -1, lateralFriction=sqrt(BEAN_MU), restitution=sqrt(RESTITUTION),
                              rollingFriction=.05, linearDamping=0., **ctx)
            ids.append(body)
        for _ in range(study.duration_ms):
            for _ in range(round(.001 / study.dt)):
                pb.stepSimulation(**ctx)
            yield np.array([pb.getBasePositionAndOrientation(i, **ctx)[0] for i in ids])
    finally:
        pb.disconnect(client)


def prescribe(s, family, motion, start, stop):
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
            f"({active} ? {a} * (1 - cos{phase}) : 0.)" for a in amplitudes])
        s.SetFamilyPrescribedLinVel(family, *[
            f"({active} ? {a * omega} * sin{phase} : 0.)" for a in amplitudes])
        s.SetFamilyPrescribedAngVel(family, "0", "0", "0")


def deme(scene, study, xyz, q):
    import deme as de

    s = de.DEMSolver(1)
    s.SetVerbosity("ERROR")
    bean, wall = materials(s, study.mu)
    batch = s.AddClumps(load_grain(s, bean, OFFSETS, RADIUS, MASS), (xyz * MM).tolist())
    batch.SetFamily(1)
    grains = s.Track(batch)
    # Include the origin, the full rotational sweep and the ballistic fall.
    low, high = np.minimum(xyz.min(0), 0), np.maximum(xyz.max(0), 0)
    low[2] -= 4905 * (study.duration_ms / 1000)**2
    trackers = {}
    with TemporaryDirectory() as tmp:
        for family, (name, (v, f, pivot)) in enumerate(scene.walls.items(), 2):
            trackers[name] = add_mesh(s, wall, Path(tmp) / f"{family}.obj", v, f, pivot, family)
            motion = study.motion.get(name, {})
            prescribe(s, family, motion, study.start, study.stop)
            reach = np.linalg.norm(v, axis=1).max() + 2 * np.abs(motion.get("amplitude_mm", 0))
            low, high = np.minimum(low, pivot - reach), np.maximum(high, pivot + reach)
            for other in range(2, family + 1):
                s.DisableContactBetweenFamilies(family, other)
        s.InstructBoxDomainDimension(*np.stack(((low - 50)*MM, (high + 50)*MM), axis=1).tolist())
        s.SetGravitationalAcceleration([0, 0, -9.81])
        s.SetTimeStepSize(study.dt)
        s.SetMaxVelocity(max(5., .01 * study.duration_ms))
        s.SetErrorOutVelocity(30.)
        s.SetInitBinSize(.02)
        s.SetMeshParticlesLowPoly(True)
        s.DisableAdaptiveUpdateFreq()
        s.SetCDUpdateFreq(5)
        s.Initialize()
        first = grains.GetOwnerID()
        s.SetOwnerOriQ(first, q.tolist())
        for name, track in trackers.items():
            v, _, pivot = scene.walls[name]
            if not np.allclose(np.asarray(track.GetMeshNodesGlobal()) / MM, v+pivot, rtol=0, atol=.001):
                raise RuntimeError(f"{name}: solver geometry differs from scene")
        for step in range(1, study.duration_ms + 1):
            s.DoDynamicsThenSync(.001 - study.dt/2)
            if abs(s.GetSimTime() - step/1000) > study.dt/2:
                raise RuntimeError("DEME time drift")
            yield np.asarray(s.GetOwnerPosition(first, len(xyz))).reshape(-1, 3) / MM
