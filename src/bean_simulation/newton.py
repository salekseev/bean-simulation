# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Optional Newton CUDA backend for one free mesh grain near an X-axis hinge."""
import math

import newton
import numpy as np
import warp as wp

from .engine import MM
from .xpbd import _capture_pair, _pipeline_overflow_inputs, _record_pipeline_overflow, _substeps


@wp.kernel
def _drive(index: wp.array[int], dt: float, ramp: float, speed: float, limit: float, gain: float,
           velocity: wp.array[float], effort: wp.array[float]):
    target = speed * wp.clamp(float(index[0]) * dt / ramp, 0.0, 1.0)
    # Feedforward effort bypasses the actuator's own clamp.
    effort[0] = wp.clamp((target - velocity[0]) * gain, -limit, limit)


@wp.kernel
def _finish(index: wp.array[int], overflow: wp.array[int], q: wp.array[float], qd: wp.array[float],
            pose: wp.array[wp.transform], twist: wp.array[wp.spatial_vector]):
    # Restore the locked hinge during settling, including its last step.
    if index[0] < 0:
        q[0] = 0.0
        qd[0] = 0.0
        pose[0] = wp.transform_identity()
        twist[0] = wp.spatial_vector()
    index[0] += 1
    # A model built outside begin_world reports in the final (global) slot.
    index[1] = index[1] | overflow[0] | overflow[overflow.shape[0]-1]


class Hinge:
    """Pivot-relative triangle meshes in mm. The driver is shape 0, then walls, then the grain."""

    def __init__(self, driver, walls, inertia, grain, position, rotation, mass_g, mu):
        vertices, faces, moments = grain
        self.inertia = inertia  # kg m² about X
        builder = newton.ModelBuilder(gravity=(0., 0., -9.81))
        newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
        # Convert the assumed rolling coefficient to a resisting lever arm.
        volume = np.linalg.det(vertices[faces]).sum() / 6
        radius = MM * np.cbrt(3*volume / (4*np.pi))
        cfg = builder.ShapeConfig(density=0., mu=mu, margin=0., gap=0., collision_filter_parent=False,
                                  ke=2500., kd=2., friction_mode=newton.ShapeFrictionMode.SLIDING_ROLLING,
                                  mu_rolling=float(.05*radius), mu_torsional=0.)

        def mesh(body, data):
            v, f = data
            shape = newton.Mesh(np.asarray(v*MM, dtype='f'), f.astype('i').ravel(), compute_inertia=False)
            return builder.add_shape_mesh(body, mesh=shape, cfg=cfg)

        def diagonal(values):
            return wp.mat33(np.diag(values).ravel().tolist())

        # The hinge fixes translation. Only the axial inertia enters the drive.
        wheel = builder.add_link(mass=1., inertia=diagonal([inertia]*3), lock_inertia=True)
        joint = builder.add_joint_revolute(-1, wheel, axis=newton.Axis.X, collision_filter_parent=False)
        builder.add_articulation([joint])
        moving = mesh(wheel, driver)
        for wall in walls:
            builder.add_shape_collision_filter_pair(moving, mesh(-1, wall))
        mass = mass_g * .001
        transform = wp.transform(wp.vec3(*(np.asarray(position)*MM)), wp.quat(*rotation))
        body = builder.add_body(mass=mass, inertia=diagonal(moments * mass * MM**2),
                                xform=transform, lock_inertia=True)
        self.grain = mesh(body, (vertices, faces))
        self.model = builder.finalize(device="cuda:0")
        # Newton 1.9 SOLREF_MODE_FORCE_SPACE. Without this the solver can treat
        # ke and kd as acceleration gains instead of N/m and N s/m.
        self.model.mujoco.solref_mode.fill_(0)

    def samples(self, *, dt, settle, ramp, rpm, limit, duration):
        """Yield angle (degrees), resisting torque (N mm), XYZ in mm + XYZW and force pairs every ms."""
        steps = _substeps(dt)
        model = self.model
        solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, integrator="implicitfast",
                                            nconmax=128, njmax=1600)
        pipeline = newton.CollisionPipeline(model, broad_phase="explicit", rigid_contact_max=128,
                                            soft_contact_max=0, verify_buffers=False)
        contacts = pipeline.contacts()
        pipe_peak = wp.zeros(2, dtype=wp.int32, device=model.device)
        overflow_inputs = _pipeline_overflow_inputs(pipeline, contacts, pipe_peak, model.device)
        kinds = solver.ObservableKind
        obs = solver.observables(kinds={kinds.CONTACT_F, kinds.QFRC_CONSTRAINT, kinds.OVERFLOW},
                                 contacts=contacts)
        state, other = model.state(), model.state()
        control = model.control()
        index = wp.array([-round(settle/dt), 0], dtype=wp.int32, device=model.device)

        def step(src, dst):
            # 0.4 ms speed response, evaluated every substep.
            wp.launch(_drive, dim=1, inputs=[index, dt, ramp, math.radians(6*rpm), limit*.001,
                                             self.inertia/.0004, src.joint_qd, control.joint_f])
            pipeline.collide(src, contacts)
            wp.launch(_record_pipeline_overflow, dim=1, inputs=overflow_inputs)
            solver.step(src, dst, control, contacts, dt, observables=obs)
            wp.launch(_finish, dim=1, inputs=[index, obs.overflow, dst.joint_q, dst.joint_qd,
                                              dst.body_q, dst.body_qd])

        graph = _capture_pair(model.device, step, state, other)
        for i in range(round((settle+duration)*1000)):
            for _ in range(steps//2 - (i == 0)):
                wp.capture_launch(graph)
            if index.numpy()[1] or pipe_peak.numpy()[1]:
                raise RuntimeError("Newton contact or solver buffer overflow")
            angle = math.degrees(state.joint_q.numpy()[0])
            torque = -float(obs.qfrc_constraint.numpy()[0])*1000
            pose = state.body_q.numpy()[1]
            pose[:3] /= MM
            count = int(contacts.rigid_contact_count.numpy()[0])
            if count:
                a = contacts.rigid_contact_shape0.numpy()[:count]
                b = contacts.rigid_contact_shape1.numpy()[:count]
                force = obs.contact_f.numpy()[:count, :3]
                if not np.isfinite(force).all():
                    raise RuntimeError("nonfinite Newton state or force")
                pairs = list(zip(a.tolist(), b.tolist(), force, strict=True))
            else:
                pairs = []
            if not np.isfinite([angle, torque, *pose]).all():
                raise RuntimeError("nonfinite Newton state or force")
            yield angle, torque, pose, pairs
