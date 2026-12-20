# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Identify pinches from loaded contact pairs and measured motion. Diagnostic thresholds only."""
import numpy as np


def opposed(pairs, driver, obstacles):
    """Map (grain owner, obstacle owner) to the smaller opposing load in N.

    Each row is (owner A, owner B, global force on A). Sum the sphere forces on
    each side before testing opposition. Ignore unloaded broad-phase pairs.
    """
    forces = {}
    for a, b, force in pairs:
        if a == driver or a in obstacles:
            a, b, force = b, a, -np.asarray(force)
        if b == driver or b in obstacles:
            loads = forces.setdefault(a, {})
            loads[b] = loads.get(b, np.zeros(3)) + force
    hits = {}
    for grain, loads in forces.items():
        if driver not in loads:
            continue
        moving = loads.pop(driver)
        for wall, fixed in loads.items():
            load = float(min(np.linalg.norm(moving), np.linalg.norm(fixed)))
            if load > 1e-6 and moving @ fixed < 0:
                hits[grain, wall] = load
    return hits


def pinch_events(times, angle, command, torque, contacts):
    """One event per uninterrupted pair during a drive, with angles in degrees.

    Suspect a wedge only after 100 ms of opposing load, positive mean resistance
    and less than 10% of requested motion in the same window.
    """
    events = []
    active = {}
    for i, hits in enumerate([*contacts, {}]):
        for key in active.keys() - hits.keys():
            start = active.pop(key)
            end = i - 1
            span = slice(start, i)
            t = times[span]
            # A single sampled impulse still matters if the drive was advancing.
            if command[end] <= command[max(0, start - 1)]:
                continue
            wedge = False
            for j in range(start, i):
                k = start + np.searchsorted(t, times[j] - .1 + 1e-9, side="right") - 1
                if k < start:
                    continue
                demand = command[j] - command[k]
                if (demand > 0 and angle[j] - angle[k] < .1 * demand
                        and torque[k:j + 1].mean() > 0):
                    wedge = True
                    break
            events.append(dict(bean=key[0], obstacle=key[1], start_s=float(t[0]), end_s=float(t[-1]),
                               start_deg=float(angle[start]), end_deg=float(angle[end]),
                               peak_load_N=max(row[key] for row in contacts[span]),
                               unloaded_during_drive=bool(i < len(times) and command[i] > command[end]),
                               peak_Nmm=float(torque[span].max()), wedge=wedge))
        for key in hits:
            active.setdefault(key, i)
    return events
