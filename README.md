<!-- SPDX-License-Identifier: MPL-2.0 -->
# Bean Simulation

[![Test](https://github.com/salekseev/bean-simulation/actions/workflows/test.yml/badge.svg)](https://github.com/salekseev/bean-simulation/actions/workflows/test.yml)
[![PyPI](https://img.shields.io/pypi/v/bean-simulation)](https://pypi.org/project/bean-simulation/)
[![Python](https://img.shields.io/pypi/pyversions/bean-simulation)](https://pypi.org/project/bean-simulation/)
[![License](https://img.shields.io/badge/license-MPL--2.0%20%2B%20MIT-blue)](https://github.com/salekseev/bean-simulation/blob/main/LICENSE)

Study coffee bean flow through CAD hoppers, grinder inlets, rotary feeders
and vibrating chutes. Export collision meshes and measurement disks from a
CAD model, pour seeded beans on a GPU solver (DEME or Newton XPBD), and
compare when each bean first crosses each disk in two design variants.
Units are mm, g and s, +Z up, with XYZW rotations.

> **Model limits.** The nominal 10.5 × 7.5 × 5.5 mm, 0.15 g bean, its
> friction and its soft contact stiffness are hypotheses, not measurements.
> Calibrate on your beans and wall material before using a result for
> design acceptance.

## Install

```sh
uv tool install --python 3.12 'bean-simulation[deme]'
bean-simulation doctor
```

| Extra | Adds | Needs |
|---|---|---|
| none | scene checks, calibration, comparison, replay, OpenUSD export | NumPy |
| `deme` | DEME GPU pours, static and moving walls (default) | Linux, Python 3.12, NVIDIA driver for CUDA 12.8 |
| `newton` | Newton, Warp and MuJoCo Warp for `--backend xpbd` pours, `bean_simulation.xpbd` and `bean_simulation.newton` | Python 3.11+, CUDA |

In another uv project, use `uv add --python 3.12 'bean-simulation[deme]'`.
`doctor` checks that modules and drivers are present, not numerical
stability. Run DEME from the installed tool or a synced project: a temporary
`uv run --with` overlay can miss DEME's JIT kernel sources.

## Quickstart

The examples live in the repository.

```sh
git clone https://github.com/salekseev/bean-simulation.git && cd bean-simulation
uv sync --python 3.12 --extra deme
uv run --no-sync python examples/hopper.py
uv run --no-sync bean-simulation check hopper.npz --strict
uv run --no-sync bean-simulation run hopper.npz --seeds 8 9 --out runs/baseline
uv run --no-sync bean-simulation replay runs/baseline/8
```

Open `runs/baseline/8/replay.html` locally. It shows commanded wall motion
and measured centroid paths, not contact forces. Moving walls:

```sh
uv run --no-sync python examples/vibrating_chute.py
uv run --no-sync bean-simulation run chute.npz --study examples/vibration.json --out runs/tray
cad run --with "$PWD" examples/rotary_feeder.py   # needs text-to-cad
uv run --no-sync bean-simulation run rotary.npz --study examples/rotary.json --out runs/rotor
```

## Commands

Each command prints JSON and exits 1 on a failed check, 2 on an error.

| Command | Does |
|---|---|
| `doctor` | Report the version and which solvers and CUDA driver are present. |
| `inspect SCENE` | Validate a scene archive and summarize its walls and sensors. |
| `check SCENE [--strict]` | List scene findings. `--strict` also fails on warnings. |
| `run SCENE --out DIR` | Pour beans. Takes `--study`, `--seeds`, `--backend`, `--lot`, `--calibration`. |
| `compare BASE CANDIDATE` | Candidate minus baseline first-crossing counts for matched runs. |
| `replay RUN` | Check the archive hashes and write a self-contained `replay.html`. |
| `usd SOURCE` | Export a `.npz` scene or hash-verified run folder to OpenUSD (`.usda`) for Omniverse / `usdview`. |
| `calibrate CSV` | Estimate wall friction and restitution from bench trials. |
| `skill install DIR` | Copy the agent skill into `DIR/bean-simulation`. |

`--backend auto` selects DEME on CUDA. Use `--backend xpbd` deliberately
for fast GPU bulk screening (requires `[newton]` and wall friction `mu >= 0.225`).
XPBD screening runs inelastic contacts (`wall_restitution` applies when confirming
on DEME) and resting beans can creep slowly after motion stops, so confirm
`post_stop_exits`, `retained` and bounce-sensitive behavior on `--backend deme`.
Passing multiple `--seeds` on DEME automatically batches them spatially on one
GPU while writing identical per-seed run folders. Prefer `--seeds` batching over
spawning many separate single-seed DEME processes; on Linux, set
`BEANSIM_GPU_SLOTS=N` to cap concurrent GPU solver processes across scripts via
POSIX `flock`. The result records the solver,
and a failure never retries on another one.
A run folder holds `scene.npz`, `trace.npz` (centroids every 1 ms) and
`result.json`. A `--study` JSON sets phase lengths, timestep, friction and
prescribed wall `motion`. Read the
[scene contract](https://github.com/salekseev/bean-simulation/blob/main/skills/bean-simulation/references/cad.md)
and the [study guide](https://github.com/salekseev/bean-simulation/blob/main/skills/bean-simulation/references/studies.md).

## Measured lots and wall calibration

Without these files every bean is nominal. The example CSVs are synthetic
test fixtures, not measurements.

```sh
uv run --no-sync bean-simulation calibrate examples/synthetic-wall.csv
uv run --no-sync bean-simulation run hopper.npz --lot examples/synthetic-lot.csv \
  --calibration examples/synthetic-wall.csv --seeds 8 9 --out runs/mixed
```

- `--lot` resamples whole `length_mm,width_mm,thickness_mm,mass_g` rows,
  which need length ≥ width ≥ thickness > 0 and length < 3 × thickness.
  Results embed the sampled rows, so **sharing a result shares them**.
- `--calibration` reads `slide_deg,drop_mm,rebound_mm`: slopes of steady,
  non-rolling slides at constant speed (not breakaway), and separate drops
  with the first rebound of the centre of mass, without spin. It fits
  median wall friction and restitution only; don't also set `mu` or
  `wall_restitution`. Validate on separately measured discharge and loose
  release trials, not on the calibration trials.

## Python adapters and OpenUSD

Device studies build on `bean_simulation.scene`, `cad`, `mesh` (grooved and
ellipsoid beans), `flow` (`discharge`, `settling_anomalies`, `check_containment`,
`in_flight`), `contacts` (`opposed`, multi-bean `bridges`, `pinch_events`) and
`usd` (`export_scene`, `export_run`, `contact_segments` writing `upAxis = "Z"`,
`metersPerUnit = 0.001` `.usda` stages with optional `BasisCurves` force-chain
overlays for Omniverse Realtime Viewer / `ovrtx`, Newton `ViewerUSD`/`ViewerRTX`,
or Blender). With CUDA, `xpbd.samples` steps a caller-built Newton model and
`newton.Hinge` drives one mesh bean against a hinged part (`newton.Hinge` is a
Python adapter, not a CLI backend). Read the
[evidence limits](https://github.com/salekseev/bean-simulation/blob/main/skills/bean-simulation/references/evidence.md)
before calling a pinch or shape effect real.

## Agent skill

`uvx bean-simulation skill install .agents/skills` installs the MIT-licensed
[skill](https://github.com/salekseev/bean-simulation/blob/main/skills/bean-simulation/SKILL.md)
where Cursor and the [Grok Build Agents Window](https://docs.grok.com/build/agents-window/skills#skill-directories)
find it. It refuses to overwrite an existing skill.

## Contributing

See [CONTRIBUTING](https://github.com/salekseev/bean-simulation/blob/main/CONTRIBUTING.md).
Coding agents start from [AGENTS.md](https://github.com/salekseev/bean-simulation/blob/main/AGENTS.md).

## Provenance

Originally extracted by the copyright holder from the Doser BeanSim library
at revision `5061dcf1ecd790e7219b541d3e85d241dd6cef17`. This standalone
implementation is licensed under [MPL-2.0](https://github.com/salekseev/bean-simulation/blob/main/LICENSE); prior distributions
keep their original terms. No device models or solver binaries are bundled.
