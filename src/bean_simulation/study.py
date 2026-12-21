# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Run matched pours. Solver errors never trigger a different contact law."""
import ctypes
import hashlib
import io
import json
import math
import time
from dataclasses import asdict, dataclass, field
from importlib.metadata import version
from importlib.util import find_spec
from pathlib import Path

import numpy as np

from . import arrivals, dynamics
from .engine import RESTITUTION, xpbd_wall_mu
from .flow import discharge, settling_gain_mm
from .measurements import NOMINAL, calibrate, sample_lot
from .scene import Scene


def available():
    cuda = False
    try:
        driver = ctypes.CDLL("libcuda.so.1")
        n = ctypes.c_int()
        cuda = driver.cuInit(0) == 0 and driver.cuDeviceGetCount(ctypes.byref(n)) == 0 and n.value > 0
    except (OSError, AttributeError):
        pass
    xpbd = find_spec("newton") is not None and find_spec("warp") is not None
    return dict(cuda=cuda, deme=find_spec("deme") is not None,
                cpu=find_spec("pybullet") is not None, xpbd=xpbd,
                newton=xpbd and find_spec("mujoco_warp") is not None)


def select_backend(request, moving, gpu, cpu, xpbd=False):
    if request == "xpbd":
        if xpbd:
            return "xpbd"
        raise ValueError("need [xpbd] and CUDA for XPBD runs")
    if request in ("auto", "deme") and gpu:
        return "deme"
    if request in ("auto", "cpu") and cpu and not moving:
        return "cpu"
    raise ValueError("need [deme] and CUDA for GPU or moving scenes; [cpu] supports static walls only")


def number(v):
    return type(v) in (float, int) and math.isfinite(v)


@dataclass
class Study:
    count: int = 12
    seed: int = 8
    backend: str = "auto"
    settle_ms: int = 0
    drive_ms: int = 250
    hold_ms: int = 100
    mu: float | None = None
    dt: float | None = None
    motion: dict = field(default_factory=dict)
    wall_restitution: float | None = None

    @property
    def start(self):
        return self.settle_ms / 1000

    @property
    def stop(self):
        return (self.settle_ms + self.drive_ms) / 1000

    @property
    def duration_ms(self):
        return self.settle_ms + self.drive_ms + self.hold_ms

    def validate(self, scene):
        scene.validate()
        if any(type(x) is not int or x < 0 for x in (
                self.count, self.seed, self.settle_ms, self.drive_ms, self.hold_ms)
               ) or not self.count or not self.drive_ms:
            raise ValueError("use positive count and drive_ms; nonnegative integer seed and times")
        if (self.mu is not None and (not number(self.mu) or self.mu < 0)
                or self.backend not in ("auto", "deme", "cpu", "xpbd")):
            raise ValueError("invalid friction or backend")
        if self.wall_restitution is not None and (
                not number(self.wall_restitution) or not 0 <= self.wall_restitution <= 1):
            raise ValueError("wall_restitution must be between 0 and 1")
        if self.dt is not None and self.dt not in (12.5e-6, 25e-6, .0005):
            raise ValueError("unsupported timestep (seconds)")
        if not isinstance(self.motion, dict):
            raise ValueError("motion must map wall names to drives")
        for name, drive in self.motion.items():
            if name not in scene.walls or not isinstance(drive, dict):
                raise ValueError(f"unknown wall or invalid drive: {name}")
            if set(drive) == {"rpm"} and number(drive["rpm"]):
                continue
            if set(drive) == {"hz", "amplitude_mm"}:
                hz, a = drive["hz"], drive["amplitude_mm"]
                if (number(hz) and hz > 0 and float(hz*self.drive_ms/1000).is_integer()
                        and isinstance(a, (list, tuple)) and len(a) == 3 and all(map(number, a))):
                    continue
            raise ValueError("use rpm about X or whole cycles of hz and XYZ amplitude_mm")


def sha(data):
    return hashlib.sha256(data).hexdigest()


def _resolve_materials(study, calibration):
    bench = None
    mu = .35 if study.mu is None else study.mu
    cor = RESTITUTION if study.wall_restitution is None else study.wall_restitution
    if calibration is not None:
        if study.mu is not None or study.wall_restitution is not None:
            raise ValueError("do not override mu or wall_restitution with a calibration file")
        bench = calibrate(calibration)
        mu, cor = bench["mu"], bench["wall_restitution"]
    return mu, cor, bench


def _prepare_seed(scene, study, lot):
    sample = None
    if lot is None:
        beans = [NOMINAL] * study.count
    else:
        beans, digest = sample_lot(lot, study.count, study.seed)
        sample = dict(sha256=digest, beans=[asdict(b) for b in beans])
    masses = np.array([b.mass_g for b in beans])
    # Independently jittered poses must clear even the largest rotated clump.
    scale = max(b.length_mm for b in beans) / NOMINAL.length_mm
    pos, q = scene.fill(study.count, study.seed, scale)
    return beans, sample, masses, pos, q


def _resolve_backend(study, mu, cor):
    caps = available()
    backend = select_backend(
        study.backend, bool(study.motion),
        caps["cuda"] and caps["deme"], caps["cpu"],
        caps["cuda"] and caps["xpbd"],
    )
    dt = study.dt or (25e-6 if backend in ("deme", "xpbd") else .0005)
    if backend in ("deme", "xpbd") and dt > 25e-6:
        raise ValueError(f"use 12.5 or 25 microseconds for {backend.upper()}")
    if backend == "xpbd":
        xpbd_wall_mu(mu)
    resolved = Study(**{**asdict(study), "backend": backend, "dt": dt,
                        "mu": mu, "wall_restitution": cor})
    return backend, resolved


def _finalize_run(out, archive, scene, study, resolved, backend, bench, sample, masses, pos, q, frames, elapsed_s):
    if len(frames) != resolved.duration_ms + 1:
        raise RuntimeError("incomplete solver trace")
    times = {name: np.full(resolved.count, np.nan) for name in scene.sensors}
    gain = 0.0
    initial_z = np.average(pos[:, 2], weights=masses)
    for step in range(1, len(frames)):
        prev, new = frames[step - 1], frames[step]
        if new.shape != pos.shape or not np.isfinite(new).all():
            raise RuntimeError(f"invalid positions at {step} ms")
        if step <= resolved.settle_ms:
            gain = max(gain, settling_gain_mm(initial_z, prev, new, .001, masses))
        for name, (center, radius) in scene.sensors.items():
            hit = arrivals(prev, new, np.isfinite(times[name]), center, radius)
            times[name][hit] = step / 1000
    out.mkdir(parents=True)
    (out / "scene.npz").write_bytes(archive)
    trace = out / "trace.npz"
    np.savez_compressed(trace, positions=frames)
    solver_pkg = {"deme": "deme", "xpbd": "newton", "cpu": "pybullet"}[backend]
    report = dict(format="beansim-study-1", backend=backend, requested=study.backend,
                  fallback=study.backend == "auto" and backend == "cpu",
                  solver_version=version(solver_pkg),
                  package_version=version("bean-simulation"), parameters=asdict(resolved),
                  lot=sample, calibration=bench, initial_mass_g=float(masses.sum()),
                  boundaries=scene.summary()["sensors"],
                  scene_sha256=sha(archive), trace_sha256=sha(trace.read_bytes()),
                  initial_sha256=sha(pos.tobytes() + q.tobytes()),
                  settling_gain_mm=gain if resolved.settle_ms else None, settling_suspect=gain > 1.,
                  elapsed_s=elapsed_s, findings=scene.check(),
                  sensors={n: discharge(t, resolved.start, resolved.stop, masses) for n, t in times.items()})
    (out / "result.json").write_text(json.dumps(report, allow_nan=False, indent=2) + "\n")
    return report


def run(path, study, out, *, lot=None, calibration=None):
    begin = time.monotonic()
    out = Path(out)
    if out.exists():
        raise FileExistsError(f"use a fresh output folder: {out}")
    archive = Path(path).read_bytes()
    scene = Scene.load(io.BytesIO(archive))
    study.validate(scene)
    mu, cor, bench = _resolve_materials(study, calibration)
    beans, sample, masses, pos, q = _prepare_seed(scene, study, lot)
    backend, resolved = _resolve_backend(study, mu, cor)
    solver = {"deme": dynamics.deme, "xpbd": dynamics.xpbd, "cpu": dynamics.cpu}[backend]
    frames = [pos]
    for step, new in enumerate(solver(scene, resolved, pos, q, beans), 1):
        if new.shape != pos.shape or not np.isfinite(new).all():
            raise RuntimeError(f"invalid positions at {step} ms")
        frames.append(new)
    return _finalize_run(out, archive, scene, study, resolved, backend, bench, sample, masses,
                         pos, q, frames, time.monotonic() - begin)


def run_batch(path, study, seeds, out, *, lot=None, calibration=None):
    """Run multiple matched seeds, batching DEME spatially on one GPU when possible."""
    seeds = list(seeds)
    out = Path(out)
    if not seeds or len(set(seeds)) != len(seeds) or any(type(s) is not int or s < 0 for s in seeds) or out.exists():
        raise ValueError("use unique nonnegative seeds and a fresh directory")
    archive = Path(path).read_bytes()
    scene = Scene.load(io.BytesIO(archive))
    study.validate(scene)
    mu, cor, bench = _resolve_materials(study, calibration)
    backend, base_resolved = _resolve_backend(study, mu, cor)
    if backend != "deme" or len(seeds) == 1:
        return {seed: run(path, Study(**{**asdict(study), "seed": seed}), out / str(seed),
                          lot=lot, calibration=calibration)
                for seed in seeds}
    begin = time.monotonic()
    prepared = []
    for seed in seeds:
        seed_study = Study(**{**asdict(study), "seed": seed})
        seed_resolved = Study(**{**asdict(base_resolved), "seed": seed})
        beans, sample, masses, pos, q = _prepare_seed(scene, seed_study, lot)
        prepared.append((seed, seed_study, seed_resolved, beans, sample, masses, pos, q))
    traces = dynamics.deme_batch(scene, base_resolved, [(pos, q, beans) for *_, beans, _, _, pos, q in prepared])
    elapsed = time.monotonic() - begin
    return {
        seed: _finalize_run(out / str(seed), archive, scene, seed_study, seed_resolved,
                            backend, bench, sample, masses, pos, q, frames, elapsed)
        for (seed, seed_study, seed_resolved, _beans, sample, masses, pos, q), frames
        in zip(prepared, traces, strict=True)
    }


def compare(a, b):
    """Candidate minus baseline. Only the device geometry may differ."""
    if a["settling_suspect"] or b["settling_suspect"]:
        raise ValueError("suspect settling: inspect and repeat with a smaller timestep")
    for key in ("lot", "calibration"):
        if a.get(key) != b.get(key):
            raise ValueError(f"unmatched {key}")
    for key in ("format", "backend", "solver_version", "package_version", "parameters",
                "initial_sha256", "boundaries"):
        if a[key] != b[key]:
            raise ValueError(f"unmatched {key}")
    if a["sensors"].keys() != b["sensors"].keys():
        raise ValueError("unmatched sensor names")
    return {name: {key: b["sensors"][name][key] - values[key]
                   for key in ("pre_run_exits", "drive_exits", "post_stop_exits", "retained")}
            for name, values in a["sensors"].items()}
