# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""First-passage measurements for a population of equal-mass beans."""
import numpy as np


def settling_gain_mm(initial_mean_z, old, new, dt):
    """Change in mean height plus translation energy as equivalent fall height.

    For equal masses initially at rest, with positions in mm, dt in seconds
    and Earth gravity. Compare consecutive frames during passive settling.
    Omitted rotation and dissipation make a large positive gain suspicious.
    """
    speed_sq = np.sum(((new - old) * .001 / dt)**2, axis=1)
    height = (old[:, 2] + new[:, 2]) / 2
    return float(np.mean(height + speed_sq * 1000 / (2 * 9.81)) - initial_mean_z)


def discharge(exits, start, stop, mass_g):
    """Summarize sampled first crossings in seconds by bean ID. NaN means retained.

    Phase boundaries belong to the preceding phase. Round to microseconds to
    keep floating-point noise out of comparisons on the millisecond sample grid.
    """
    times = np.asarray(exits, dtype=float).round(6)
    if times.ndim != 1 or np.isinf(times).any() or np.any(times < 0):
        raise ValueError("expected one nonnegative time or NaN per bean")
    if not (0 <= start <= stop < np.inf and 0 < mass_g < np.inf):
        raise ValueError("invalid phase times or bean mass")
    ids = np.flatnonzero(np.isfinite(times))
    ids = ids[np.argsort(times[ids], kind="stable")]
    t = times[ids]
    before, through = np.searchsorted(t, np.round([start, stop], 6), side="right").tolist()
    n = len(t)
    late = n - through
    return dict(exited=n, retained=len(times) - n, delivered_g=n * mass_g,
                pre_run_exits=before, drive_exits=through - before, post_stop_exits=late,
                post_stop_g=late * mass_g, last_late_s=round(float(t[-1] - stop), 6) if late else None,
                min_interval_s=round(float(np.diff(t).min()), 6) if n > 1 else None,
                arrival_ids=ids.tolist(), arrival_s=t.tolist())
