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

from . import MASS, arrivals, dynamics
from .flow import discharge, settling_gain_mm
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


def select_backend(request, moving, gpu, cpu):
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
    mu: float = .35
    dt: float | None = None
    motion: dict = field(default_factory=dict)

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
        if not number(self.mu) or self.mu < 0 or self.backend not in ("auto", "deme", "cpu"):
            raise ValueError("invalid friction or backend")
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


def run(path, study, out):
    begin = time.monotonic()
    out = Path(out)
    if out.exists():
        raise FileExistsError(f"use a fresh output folder: {out}")
    archive = Path(path).read_bytes()
    scene = Scene.load(io.BytesIO(archive))
    study.validate(scene)
    caps = available()
    backend = select_backend(study.backend, bool(study.motion), caps["cuda"] and caps["deme"], caps["cpu"])
    dt = study.dt or (25e-6 if backend == "deme" else .0005)
    if backend == "deme" and dt > 25e-6:
        raise ValueError("use 12.5 or 25 microseconds for DEME")
    resolved = Study(**{**asdict(study), "backend": backend, "dt": dt})
    pos, q = scene.fill(study.count, study.seed)
    frames = [pos]
    times = {name: np.full(study.count, np.nan) for name in scene.sensors}
    gain = 0.
    solver = dynamics.deme if backend == "deme" else dynamics.cpu
    for step, new in enumerate(solver(scene, resolved, pos, q), 1):
        if new.shape != pos.shape or not np.isfinite(new).all():
            raise RuntimeError(f"invalid positions at {step} ms")
        if step <= study.settle_ms:
            gain = max(gain, settling_gain_mm(pos[:, 2].mean(), frames[-1], new, .001))
        for name, (center, radius) in scene.sensors.items():
            hit = arrivals(frames[-1], new, np.isfinite(times[name]), center, radius)
            times[name][hit] = step / 1000
        frames.append(new)
    if len(frames) != study.duration_ms + 1:
        raise RuntimeError("incomplete solver trace")
    out.mkdir(parents=True)
    (out / "scene.npz").write_bytes(archive)
    trace = out / "trace.npz"
    np.savez_compressed(trace, positions=frames)
    report = dict(format="beansim-study-1", backend=backend, requested=study.backend,
                  fallback=study.backend == "auto" and backend == "cpu",
                  solver_version=version("deme" if backend == "deme" else "pybullet"),
                  package_version=version("bean-simulation"), parameters=asdict(resolved),
                  boundaries=scene.summary()["sensors"],
                  scene_sha256=sha(archive), trace_sha256=sha(trace.read_bytes()),
                  initial_sha256=sha(pos.tobytes() + q.tobytes()),
                  settling_gain_mm=gain if study.settle_ms else None, settling_suspect=gain > 1.,
                  elapsed_s=time.monotonic() - begin, findings=scene.check(),
                  sensors={n: discharge(t, study.start, study.stop, MASS) for n, t in times.items()})
    (out / "result.json").write_text(json.dumps(report, allow_nan=False, indent=2) + "\n")
    return report


def compare(a, b):
    """Candidate minus baseline. Only the device geometry may differ."""
    if a["settling_suspect"] or b["settling_suspect"]:
        raise ValueError("suspect settling: inspect and repeat with a smaller timestep")
    for key in ("format", "backend", "solver_version", "package_version", "parameters",
                "initial_sha256", "boundaries"):
        if a[key] != b[key]:
            raise ValueError(f"unmatched {key}")
    if a["sensors"].keys() != b["sensors"].keys():
        raise ValueError("unmatched sensor names")
    return {name: {key: b["sensors"][name][key] - values[key]
                   for key in ("pre_run_exits", "drive_exits", "post_stop_exits", "retained")}
            for name, values in a["sensors"].items()}
