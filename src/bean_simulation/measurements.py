# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Empirical clump dimensions and independent bean/wall experiments."""
import csv
import hashlib
import io
import math
from dataclasses import dataclass
from pathlib import Path
from statistics import median

import numpy as np

from . import MASS, OFFSETS, RADIUS


@dataclass(frozen=True)
class Bean:
    length_mm: float
    width_mm: float
    thickness_mm: float
    mass_g: float

    def geometry(self):
        """Same XYZ long/width/thickness frame as the nominal pour, not a coupon."""
        x = (self.length_mm - self.thickness_mm) / 2
        y = (self.width_mm - self.thickness_mm) / 2
        return np.array([[-x, 0, 0], [0, 0, 0], [x, 0, 0], [0, y, 0], [0, -y, 0]]), self.thickness_mm / 2


NOMINAL = Bean(*(np.ptp(OFFSETS, axis=0) + 2*RADIUS), MASS)


def _rows(path, header):
    data = Path(path).read_bytes()
    reader = csv.reader(io.StringIO(data.decode("utf-8-sig")))
    if next(reader, None) != header:
        raise ValueError(f"expected CSV columns: {','.join(header)}")
    rows = []
    for row in reader:
        if not row:
            continue
        if len(row) != len(header):
            raise ValueError(f"wrong column count at line {reader.line_num}")
        values = [float(x) if x.strip() else None for x in row]
        if any(x is not None and not math.isfinite(x) for x in values):
            raise ValueError(f"nonfinite measurement at line {reader.line_num}")
        rows.append(values)
    if not rows:
        raise ValueError("no measurement rows")
    return rows, hashlib.sha256(data).hexdigest()


def sample_lot(path, count, seed):
    """Resample intact rows with replacement, independently of the pose RNG."""
    rows, digest = _rows(path, ["length_mm", "width_mm", "thickness_mm", "mass_g"])
    beans = []
    for length, width, thick, mass in rows:
        if (None in (length, width, thick, mass) or not length >= width >= thick > 0
                or mass <= 0 or length >= 3 * thick):
            raise ValueError("need length >= width >= thickness > 0, length < 3*thickness and mass > 0")
        beans.append(Bean(length, width, thick, mass))
    rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(1,)))
    return [beans[i] for i in rng.integers(len(beans), size=count)], digest


def calibrate(path):
    """Estimate wall sliding friction and normal restitution, not rolling or grain pairs."""
    rows, digest = _rows(path, ["slide_deg", "drop_mm", "rebound_mm"])
    sliding, bounce = [], []
    for angle, drop, rebound in rows:
        if angle is not None:
            if not 0 <= angle < 90:
                raise ValueError("steady slide inclination must be in [0, 90) degrees")
            sliding.append(math.tan(math.radians(angle)))
        if drop is not None or rebound is not None:
            if drop is None or rebound is None or drop <= 0 or not 0 <= rebound <= drop:
                raise ValueError("expected positive drop and rebound between zero and drop height")
            bounce.append(math.sqrt(rebound / drop))
        if angle is None and drop is None:
            raise ValueError("empty bench trial")
    if not sliding or not bounce:
        raise ValueError("need both steady sliding and bounce trials")
    return dict(sha256=digest, slide_trials=len(sliding), bounce_trials=len(bounce),
                mu=median(sliding), wall_restitution=median(bounce))
