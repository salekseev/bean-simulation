# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""CUDA GPU regression tests for Newton XPBD (#14 and #15).

Kept outside test_*.py discovery so NumPy-only CI runs `unittest discover -s tests`
with zero skipped tests. Run on a CUDA host with `[newton]` (and `[deme]` for matched
DEME controls):

    uv run --no-sync python -m unittest tests/gpu_xpbd.py -v
"""
from types import SimpleNamespace
import unittest

import numpy as np

from bean_simulation import dynamics
from bean_simulation.measurements import Bean, NOMINAL
from bean_simulation.scene import Scene
from bean_simulation.study import available

BOX_FACES = np.array([
    [0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
    [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3],
])
FLAT = Bean(12.0, 12.0, 2.0, 0.15)


def _coulomb_plate_travel_mm(x_mm, z_mm, hz, mu, seconds=1.0, dt=2e-6):
    """Point mass with Coulomb friction on a vibrating level plate (|z| w^2 < g)."""
    g, w = 9810.0, 2.0 * np.pi * hz
    assert abs(z_mm) * w * w < g
    x = v = 0.0
    for i in range(int((seconds + 0.25) / dt)):
        t = i * dt
        on = t < seconds
        plate_v = x_mm * w * np.sin(w * (t + dt)) if on else 0.0
        normal = g + (z_mm * w * w * np.cos(w * (t + 0.5 * dt)) if on else 0.0)
        slip = v - plate_v
        limit = mu * normal * dt
        v = plate_v if abs(slip) <= limit else v - np.sign(slip) * limit
        x += v * dt
    return x


def _tilted_plate_creep_mm_s(offset_mm, *, sensor_z=-60.0, bake_offset_in_vertices=False, **xpbd_kwargs):
    """Issue #14 reproduction: 25 isolated beans on a 10-deg static plate; return median slide in 3rd second."""
    at = np.array([float(offset_mm), 0.0, 0.0])
    a = np.radians(10.0)
    turn = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
    corners = np.array([[x, y, z] for x in (-100, 100) for y in (-100, 100) for z in (-5, 0)], float)
    scene = Scene([-100, 100, -100, 100], 10.0)
    if bake_offset_in_vertices:
        scene.wall("plate", corners @ turn.T + at, BOX_FACES, (0.0, 0.0, 0.0))
    else:
        scene.wall("plate", corners @ turn.T, BOX_FACES, at)
    scene.sensor("below", at + np.array([0.0, 0.0, sensor_z]), 20.0)

    grid = np.array([[x, y, 6.0] for x in range(-60, 61, 30) for y in range(-60, 61, 30)], float)
    yaw = np.random.default_rng(1).uniform(0.0, np.pi, len(grid))
    q = np.stack([
        np.sin(a / 2.0) * np.sin(yaw),
        np.sin(a / 2.0) * np.cos(yaw),
        np.cos(a / 2.0) * np.sin(yaw),
        np.cos(a / 2.0) * np.cos(yaw),
    ], axis=1)
    study = SimpleNamespace(
        dt=25e-6, duration_ms=3000, mu=0.35, wall_restitution=0.35,
        motion={}, start=1.0, stop=1.001,
    )
    p = np.array(list(dynamics.xpbd(scene, study, grid @ turn.T + at, q, [NOMINAL] * len(grid), **xpbd_kwargs)))
    slid = ((p[2999] - p[1999]) @ turn)[:, 0]
    return float(np.median(slid))


def _closed_funnel_pile_speed_mm_s(n=150, seed=8, seconds=4, **xpbd_kwargs):
    """Issue #14 pile reproduction: closed 60-deg square funnel; return 3-4 s median speed (mm/s)."""
    scene = Scene([-40, 40, -40, 40], 55.0)
    floor = np.array([[x, y, z] for x in (-17, 17) for y in (-17, 17) for z in (-5, 0)], float)
    scene.wall("floor", floor, BOX_FACES)
    wall = np.array([
        [r + t, side * (r + 5), z]
        for t in (0, 5)
        for side in (-1, 1)
        for z, r in ((0, 12), (80, 12 + 80 / np.tan(np.radians(60))))
    ], float)
    for i, (c, s) in enumerate([(1, 0), (0, 1), (-1, 0), (0, -1)]):
        scene.wall(f"wall{i}", wall @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]), BOX_FACES)
    scene.sensor("below", [0.0, 0.0, -40.0], 20.0)

    xyz, q = scene.fill(n, seed)
    study = SimpleNamespace(
        dt=25e-6, duration_ms=1000 * seconds, mu=0.35, wall_restitution=0.35,
        motion={}, start=1.0, stop=1.001,
    )
    p = np.array(list(dynamics.xpbd(scene, study, xyz, q, [NOMINAL] * n, **xpbd_kwargs)))
    v = np.linalg.norm(p[1000 * (seconds - 1) + 999] - p[1000 * (seconds - 1) - 1], axis=1)
    return float(np.median(v))


def _vibrating_plate_medians(x_mm, z_mm, mu, *, enable_restitution=False, **xpbd_kwargs):
    """Issue #15 level-plate reproduction; return (nominal_bean_mm, flat_clump_mm) over 1 s drive."""
    box = np.array([[x, y, z] for x in (-200, 200) for y in (-100, 100) for z in (-5, 0)], float)
    scene = Scene([-100, 100, -100, 100], 10.0)
    scene.wall("plate", box, BOX_FACES)
    scene.sensor("below", [0.0, 0.0, -60.0], 20.0)
    xyz = np.array([
        [x + side, y, height]
        for side, height in ((-75, 3.0), (75, 1.01))
        for x in (-30, 0, 30)
        for y in (-30, 0, 30)
    ], float)
    beans = [NOMINAL] * 9 + [FLAT] * 9
    yaw = np.random.default_rng(1).uniform(0.0, np.pi, len(beans))
    q = np.stack([0.0 * yaw, 0.0 * yaw, np.sin(yaw / 2.0), np.cos(yaw / 2.0)], axis=1)
    study = SimpleNamespace(
        dt=25e-6, duration_ms=1400, mu=mu, wall_restitution=0.35, start=0.15, stop=1.15,
        motion={"plate": {"hz": 50, "amplitude_mm": [x_mm, 0.0, z_mm]}},
    )
    p = np.array(list(dynamics.xpbd(scene, study, xyz, q, beans,
                                    enable_restitution=enable_restitution, **xpbd_kwargs)))
    moved = p[1299, :, 0] - p[149, :, 0]
    return float(np.median(moved[:9])), float(np.median(moved[9:]))


def _chute_mean_travel_mm(backend, z_mm, seeds=(1, 2, 3), **kwargs):
    """Issue #15 tray reproduction from examples/vibrating_chute.py."""
    corners = [(-20, 20), (-20, 0), (20, 0), (20, 20)]
    vertices = np.array([(x, y, z + rise) for y, rise in ((-45, 0), (45, 15)) for x, z in corners], float)
    faces = np.array([f for i in range(3) for f in ((i, i + 1, i + 5), (i, i + 5, i + 4))])
    scene = Scene((-15, 15, 12, 42), 40.0)
    scene.wall("tray", vertices, faces)
    scene.sensor("exit", (0.0, -50.0, -5.0), 35.0)
    xyz = np.array([[x, y, 15.0 / 90.0 * (y + 45.0) + 4.0] for x in (-9, 0, 9) for y in (12, 24, 36)], float)
    study = SimpleNamespace(
        dt=25e-6, duration_ms=450, mu=0.45, wall_restitution=0.35, start=0.1, stop=0.4,
        motion={"tray": {"hz": 100, "amplitude_mm": [0.0, -0.1, z_mm]}},
    )
    runs = []
    for seed in seeds:
        yaw = np.random.default_rng(seed).uniform(0.0, np.pi, len(xyz))
        q = np.stack([0.0 * yaw, 0.0 * yaw, np.sin(yaw / 2.0), np.cos(yaw / 2.0)], axis=1)
        runs.append((xyz, q, [NOMINAL] * len(xyz)))
    if backend == "deme":
        traces = dynamics.deme_batch(scene, study, runs)
        medians = [float(np.median(np.asarray(tr)[400, :, 1] - np.asarray(tr)[100, :, 1])) for tr in traces]
        return float(np.mean(medians)), medians
    medians = []
    for pos, q, beans in runs:
        p = np.array(list(dynamics.xpbd(scene, study, pos, q, beans, **kwargs)))
        medians.append(float(np.median(p[399, :, 1] - p[99, :, 1])))
    return float(np.mean(medians)), medians


@unittest.skipUnless(available()["cuda"] and available()["xpbd"], "requires CUDA and [newton]")
class XPBDGpuRegressions(unittest.TestCase):
    def test_issue14_recentering_invariance(self):
        at_origin = _tilted_plate_creep_mm_s(0.0)
        at_1m = _tilted_plate_creep_mm_s(1000.0)
        with_far_sensor = _tilted_plate_creep_mm_s(0.0, sensor_z=-1000.0)
        baked_1m = _tilted_plate_creep_mm_s(1000.0, bake_offset_in_vertices=True)
        for label, value in (("1m pivot", at_1m), ("far sensor", with_far_sensor), ("1m baked", baked_1m)):
            with self.subTest(case=label):
                self.assertAlmostEqual(value, at_origin, delta=0.025)

    def test_issue14_sticky_contact_matching_stops_resting_pile(self):
        sticky_speed = _closed_funnel_pile_speed_mm_s(contact_matching="sticky")
        self.assertLess(sticky_speed, 0.01)
        # Planted invalid mode rejected before launching kernels.
        with self.assertRaises(ValueError):
            _tilted_plate_creep_mm_s(0.0, contact_matching="bogus")

    def test_issue15_vibrating_level_plate_matches_coulomb(self):
        cases = (
            (0.15, 0.08, 0.45, 2.0),
            (0.15, -0.08, 0.45, 2.0),
            (0.05, 0.03, 0.45, 0.35),
            (0.15, 0.0, 0.45, 0.25),
            (0.15, 0.08, 0.35, 2.0),
        )
        for x_mm, z_mm, mu, tol in cases:
            with self.subTest(x_mm=x_mm, z_mm=z_mm, mu=mu):
                calc = _coulomb_plate_travel_mm(x_mm, z_mm, 50.0, mu)
                bean_mm, flat_mm = _vibrating_plate_medians(x_mm, z_mm, mu)
                self.assertAlmostEqual(flat_mm, calc, delta=tol)
                if abs(calc) > 5.0:
                    self.assertEqual(np.sign(bean_mm), np.sign(calc))
                    self.assertGreater(abs(bean_mm), 0.65 * abs(calc))
        # Planted counterexample: re-enabling Newton 1.9's post-friction restitution pass degrades flat travel.
        _, bad_flat = _vibrating_plate_medians(0.15, 0.08, 0.45, enable_restitution=True)
        self.assertLess(bad_flat, _coulomb_plate_travel_mm(0.15, 0.08, 50.0, 0.45) - 3.0)

    def test_issue15_chute_matches_deme(self):
        if not available()["deme"]:
            self.skipTest("requires [deme] for matched control")
        for z_mm in (0.1, 0.05):
            with self.subTest(z_mm=z_mm):
                xpbd_mean, _ = _chute_mean_travel_mm("xpbd", z_mm)
                deme_mean, _ = _chute_mean_travel_mm("deme", z_mm)
                self.assertAlmostEqual(xpbd_mean, deme_mean, delta=4.5)

    def test_static_slope_coulomb_nonregression(self):
        for deg in (27.0, 35.0):
            with self.subTest(deg=deg):
                a = np.radians(deg)
                turn = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
                corners = np.array([[x, y, z] for x in (-100, 300) for y in (-100, 100) for z in (-5, 0)], float)
                scene = Scene([-100, 100, -100, 100], 10.0)
                scene.wall("slope", corners @ turn.T, BOX_FACES)
                scene.sensor("below", [0.0, 0.0, -200.0], 20.0)
                grid = np.array([[x, y, 1.02] for x in (-30, 0, 30) for y in (-30, 0, 30)], float)
                yaw = np.random.default_rng(1).uniform(0.0, np.pi, len(grid))
                q = np.stack([
                    np.sin(a / 2.0) * np.sin(yaw),
                    np.sin(a / 2.0) * np.cos(yaw),
                    np.cos(a / 2.0) * np.sin(yaw),
                    np.cos(a / 2.0) * np.cos(yaw),
                ], axis=1)
                study = SimpleNamespace(
                    dt=25e-6, duration_ms=350, mu=0.45, wall_restitution=0.35,
                    motion={}, start=0.05, stop=0.35,
                )
                p = np.array(list(dynamics.xpbd(scene, study, grid @ turn.T, q, [FLAT] * len(grid))))
                # Measure slide over 0.3 s starting from t=0.05 s: delta_x = v0*T + 0.5*a_s*T^2
                v0 = ((p[50] - p[49]) @ turn)[:, 0] / 0.001
                slid = ((p[349] - p[49]) @ turn)[:, 0]
                a_slide = 9810.0 * (np.sin(a) - 0.45 * np.cos(a))
                expected = float(np.median(v0 * 0.3 + 0.5 * a_slide * 0.3 ** 2))
                self.assertAlmostEqual(float(np.median(slid)), expected, delta=3.0)


if __name__ == "__main__":
    unittest.main()
