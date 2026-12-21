# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Identify pinches and multi-bean arches from loaded contact pairs and measured motion."""
import math

import numpy as np


def _norm(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _dot(u, v):
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]


def opposed(pairs, driver, obstacles, *, min_load=1e-6):
    """Map (grain owner, obstacle owner) to the smaller opposing load in N.

    Each row is (owner A, owner B, global force on A). Sum the sphere forces on
    each side before testing opposition. Ignore unloaded pairs and hardware-to-hardware pairs.
    """
    obs = obstacles if isinstance(obstacles, (set, frozenset, dict)) else set(obstacles)
    forces = {}
    for a, b, force in pairs:
        a_hw = a == driver or a in obs
        b_hw = b == driver or b in obs
        if a_hw == b_hw:
            continue
        fx, fy, fz = float(force[0]), float(force[1]), float(force[2])
        if a_hw:
            grain, hw = b, a
            fx, fy, fz = -fx, -fy, -fz
        else:
            grain, hw = a, b
        loads = forces.setdefault(grain, {})
        acc = loads.get(hw)
        if acc is None:
            loads[hw] = [fx, fy, fz]
        else:
            acc[0] += fx
            acc[1] += fy
            acc[2] += fz
    hits = {}
    for grain, loads in forces.items():
        moving = loads.pop(driver, None)
        if moving is None:
            continue
        mnorm = _norm(moving)
        if mnorm <= min_load:
            continue
        for wall, fixed in loads.items():
            if _dot(moving, fixed) < 0.0:
                load = min(mnorm, _norm(fixed))
                if load > min_load:
                    hits[grain, wall] = load
    return hits


def bridges(pairs, driver, obstacles, *, max_hops=3, min_load=1e-6):
    """Map ((grain_1, ..., grain_k), obstacle) to the bottleneck compressive load in N.

    Follows loaded force chains driver -> g_1 -> ... -> g_k -> obstacle (1 <= k <= max_hops)
    where every grain along the chain is compressed between its predecessor and successor
    (incoming and opposing forces have negative dot product). Reduces to opposed() at max_hops=1.
    """
    if type(max_hops) is not int or max_hops < 1:
        raise ValueError("max_hops must be a positive integer")
    obs = obstacles if isinstance(obstacles, (set, frozenset, dict)) else set(obstacles)
    loads = {}

    def add(owner, other, fx, fy, fz):
        row = loads.setdefault(owner, {})
        acc = row.get(other)
        if acc is None:
            row[other] = [fx, fy, fz]
        else:
            acc[0] += fx
            acc[1] += fy
            acc[2] += fz

    for a, b, force in pairs:
        if a == b:
            continue
        a_hw = a == driver or a in obs
        b_hw = b == driver or b in obs
        if a_hw and b_hw:
            continue
        fx, fy, fz = float(force[0]), float(force[1]), float(force[2])
        if not a_hw:
            add(a, b, fx, fy, fz)
        if not b_hw:
            add(b, a, -fx, -fy, -fz)

    hits = {}

    def search(chain, incoming, bottleneck):
        grain = chain[-1]
        row = loads[grain]
        for wall in obs:
            fixed = row.get(wall)
            if fixed is not None and _dot(incoming, fixed) < 0.0:
                load = min(bottleneck, _norm(fixed))
                if load > min_load:
                    key = (chain, wall)
                    if load > hits.get(key, 0.0):
                        hits[key] = load
        if len(chain) >= max_hops:
            return
        for nxt, f_nxt_on_grain in row.items():
            if nxt == driver or nxt in obs or nxt in chain:
                continue
            if _dot(incoming, f_nxt_on_grain) < 0.0:
                next_load = min(bottleneck, _norm(f_nxt_on_grain))
                if next_load > min_load:
                    search((*chain, nxt), (-f_nxt_on_grain[0], -f_nxt_on_grain[1], -f_nxt_on_grain[2]), next_load)

    for grain, row in loads.items():
        moving = row.get(driver)
        if moving is None:
            continue
        mnorm = _norm(moving)
        if mnorm > min_load:
            search((grain,), moving, mnorm)
    return hits


def pinch_events(times, angle, command, torque, contacts, *, max_gap_s=0.0):
    """One event per uninterrupted pair during a drive, with angles in degrees.

    Suspect a wedge only after 100 ms of opposing load, positive mean resistance
    and less than 10% of requested motion in the same window. Optional max_gap_s
    bridges brief contact-chatter dropouts up to that duration.
    """
    if max_gap_s < 0 or not math.isfinite(max_gap_s):
        raise ValueError("max_gap_s must be finite and nonnegative")
    times = np.asarray(times, dtype=float)
    angle = np.asarray(angle, dtype=float)
    command = np.asarray(command, dtype=float)
    torque = np.asarray(torque, dtype=float)
    torque_cs = np.concatenate(([0.0], np.cumsum(torque)))
    events = []
    # key -> [start_idx, last_seen_idx, peak_load_N]
    active = {}

    def close(key, start, end, peak_load):
        # A single sampled impulse still matters if the drive was advancing.
        if command[end] <= command[max(0, start - 1)]:
            return
        wedge = False
        k = start
        for j in range(start, end + 1):
            cutoff = times[j] - 0.1 + 1e-9
            while k < j and times[k + 1] <= cutoff:
                k += 1
            if times[k] > cutoff:
                continue
            demand = command[j] - command[k]
            if demand > 0 and angle[j] - angle[k] < 0.1 * demand and torque_cs[j + 1] - torque_cs[k] > 0:
                wedge = True
                break
        next_idx = end + 1
        events.append(dict(bean=key[0], obstacle=key[1], start_s=float(times[start]), end_s=float(times[end]),
                           start_deg=float(angle[start]), end_deg=float(angle[end]),
                           peak_load_N=float(peak_load),
                           unloaded_during_drive=bool(next_idx < len(times) and command[next_idx] > command[end]),
                           peak_Nmm=float(torque[start:next_idx].max()), wedge=wedge))

    n = len(contacts)
    for i, hits in enumerate([*contacts, {}]):
        at_end = i == n
        expired = [
            key for key, (_, last, _) in active.items()
            if at_end or (key not in hits and times[i] - times[last] > max_gap_s + 1e-12)
        ]
        for key in expired:
            start, last, peak_load = active.pop(key)
            close(key, start, last, peak_load)
        for key, load in hits.items():
            entry = active.get(key)
            if entry is None:
                active[key] = [i, i, load]
            else:
                entry[1] = i
                if load > entry[2]:
                    entry[2] = load
    return events
