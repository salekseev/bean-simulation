# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""First-passage measurements for nominal and measured bean populations."""
import numpy as np


def settling_gain_mm(initial_mean_z, old, new, dt, masses=None):
    """Change in mean height plus translation energy as equivalent fall height.

    For beans initially at rest, with positions in mm, dt in seconds and
    Earth gravity. Use the mass-weighted initial height for a mixed lot.
    Omitted rotation and dissipation make a large positive gain suspicious.
    """
    speed_sq = np.sum(((new - old) * .001 / dt)**2, axis=1)
    height = (old[:, 2] + new[:, 2]) / 2
    return float(np.average(height + speed_sq * 1000 / (2 * 9.81), weights=masses) - initial_mean_z)


def settling_anomalies(positions, dt, masses=None):
    """Detect population energy rises and single-bean kicks across settling frames (T, N, 3) in mm.

    Catches step-to-step energy injections after dissipation and single rogue beans
    that would be diluted in the population mean of settling_gain_mm().
    """
    pos = np.asarray(positions, dtype=float)
    if pos.ndim != 3 or pos.shape[0] < 2 or pos.shape[1] < 1 or pos.shape[2] != 3 or not np.isfinite(pos).all():
        raise ValueError("expected finite positions shaped (frames >= 2, beans >= 1, 3)")
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be positive and finite")
    if masses is not None:
        w = np.asarray(masses, dtype=float)
        if w.shape != (pos.shape[1],) or not np.isfinite(w).all() or np.any(w <= 0):
            raise ValueError("masses must be positive finite weights matching bean count")
    else:
        w = None
    speed_sq = np.sum(((pos[1:] - pos[:-1]) * 0.001 / dt) ** 2, axis=2)
    height = 0.5 * (pos[:-1, :, 2] + pos[1:, :, 2])
    energy_mm = height + speed_sq * (1000.0 / (2.0 * 9.81))
    pop_e = np.average(energy_mm, axis=1, weights=w)
    init_mean_z = float(np.average(pos[0, :, 2], weights=w))
    step_gains = np.concatenate(([pop_e[0] - init_mean_z], np.diff(pop_e)))
    bean_gains = energy_mm - float(pos[0, :, 2].max())
    worst_step, worst_bean = divmod(int(np.argmax(bean_gains)), pos.shape[1])
    return dict(
        mean_gain_mm=float(np.max(pop_e - init_mean_z)),
        max_step_gain_mm=float(np.max(step_gains)),
        max_bean_gain_mm=float(bean_gains[worst_step, worst_bean]),
        max_speed_m_s=float(np.sqrt(np.max(speed_sq))),
        worst_bean_id=int(worst_bean),
        worst_step=int(worst_step + 1),
    )


def check_containment(points, exits, z_plane):
    """Raise ValueError if any non-exited bean centroid falls below z_plane (mm)."""
    pts = np.asarray(points, dtype=float)
    ex = np.asarray(exits, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3 or ex.shape != (len(pts),):
        raise ValueError("expected (N, 3) points and length-N exits")
    spilled = np.flatnonzero((pts[:, 2] < z_plane) & ~np.isfinite(ex))
    if len(spilled):
        raise ValueError(f"bean(s) fell below containment plane {z_plane} mm outside sensor: {spilled.tolist()}")


def in_flight(upstream, downstream, stop):
    """Attribute downstream crossings against an upstream boundary at phase stop (seconds).

    Separates beans already in flight at stop from true post-stop leaks and flags
    any downstream arrival that skipped the upstream sensor.
    """
    up = np.asarray(upstream, dtype=float).round(6)
    down = np.asarray(downstream, dtype=float).round(6)
    if (up.ndim != 1 or down.shape != up.shape or not np.isfinite(stop) or stop < 0
            or np.isinf(up).any() or np.isinf(down).any()
            or np.any(up[np.isfinite(up)] < 0) or np.any(down[np.isfinite(down)] < 0)):
        raise ValueError("expected matching nonnegative-or-NaN crossing arrays and nonnegative stop")
    cutoff = round(float(stop), 6)
    up_ok = np.isfinite(up)
    down_ok = np.isfinite(down)
    drive = up_ok & down_ok & (up <= cutoff) & (down <= cutoff)
    flight = up_ok & down_ok & (up <= cutoff) & (down > cutoff)
    leaked = up_ok & (up > cutoff)
    leaked_delivered = leaked & down_ok
    stranded = up_ok & ~down_ok
    unexplained = ~up_ok & down_ok
    return dict(
        drive_delivered_ids=np.flatnonzero(drive).tolist(),
        in_flight_delivered_ids=np.flatnonzero(flight).tolist(),
        post_stop_leak_ids=np.flatnonzero(leaked).tolist(),
        post_stop_delivered_ids=np.flatnonzero(leaked_delivered).tolist(),
        stranded_between_ids=np.flatnonzero(stranded).tolist(),
        unexplained_delivery_ids=np.flatnonzero(unexplained).tolist(),
    )


def discharge(exits, start, stop, mass_g):
    """Summarize sampled first crossings in seconds by bean ID. NaN means retained.

    mass_g is a positive scalar or a vector in original bean ID order.
    Phase boundaries belong to the preceding phase. Round to microseconds to
    keep floating-point noise out of comparisons on the millisecond sample grid.
    """
    times = np.asarray(exits, dtype=float).round(6)
    if times.ndim != 1 or np.isinf(times).any() or np.any(times < 0):
        raise ValueError("expected one nonnegative time or NaN per bean")
    masses = np.asarray(mass_g, float)
    if (not 0 <= start <= stop < np.inf or masses.shape not in ((), times.shape)
            or not np.isfinite(masses).all() or np.any(masses <= 0)):
        raise ValueError("invalid phase times or bean mass")
    ids = np.flatnonzero(np.isfinite(times))
    ids = ids[np.argsort(times[ids], kind="stable")]
    t = times[ids]
    before, through = np.searchsorted(t, np.round([start, stop], 6), side="right").tolist()
    n = len(t)
    late = n - through
    delivered = float(masses[ids].sum() if masses.ndim else n * masses)
    late_g = float(masses[ids[through:]].sum() if masses.ndim else late * masses)
    return dict(exited=n, retained=len(times) - n, delivered_g=delivered,
                pre_run_exits=before, drive_exits=through - before, post_stop_exits=late,
                post_stop_g=late_g, last_late_s=round(float(t[-1] - stop), 6) if late else None,
                min_interval_s=round(float(np.diff(t).min()), 6) if n > 1 else None,
                arrival_ids=ids.tolist(), arrival_s=t.tolist())
