<!-- SPDX-License-Identifier: MPL-2.0 -->
# Bean Simulation

Study coffee bean flow through CAD geometry. The distribution is
`bean-simulation`; Python code uses `import bean_simulation`.

The NumPy core builds five-sphere and mesh beans, places seeded fills and
measures first crossings and opposed loads. The nominal 10.5 × 7.5 × 5.5 mm,
0.15 g bean, friction and soft contact stiffness are hypotheses, not measurements.
Calibrate on your beans and wall material before using a result for design acceptance.
Coordinates are millimetres, grams, seconds, +Z up and XYZW rotations.

## Install with uv

From the repository root, use [uv](https://docs.astral.sh/uv/) to install
the CLI in an isolated tool environment. DEME needs Linux, Python 3.12
and an NVIDIA driver supporting CUDA 12.8. PyBullet may require a C++ build.

```sh
uv tool install --python 3.12 '.[deme,cpu]'
bean-simulation doctor
```

Use `.[deme]` for GPU only, `.[cpu]` for static CPU pours, or `.` for
analysis without dynamics. For a one-off check without installing a tool,
run `uvx --from . bean-simulation check scene.npz --strict`.

## First pour from a checkout

For examples and Python imports, use a project environment instead of the
isolated tool. No activation or global install is needed. On a CPU-only
machine, omit `--extra deme`. `--no-sync` reuses the selected extras.

```sh
uv sync --python 3.12 --extra deme --extra cpu
uv run --no-sync bean-simulation doctor
uv run --no-sync python examples/hopper.py
uv run --no-sync bean-simulation inspect hopper.npz
uv run --no-sync bean-simulation check hopper.npz --strict --json
uv run --no-sync bean-simulation run hopper.npz --seeds 8 9 --out runs/baseline
uv run --no-sync bean-simulation replay runs/baseline/8
```

Open the resulting HTML locally. In another uv project, use
`uv add --python 3.12 '/absolute/path/to/bean-simulation[deme,cpu]'` to import the library.
Auto prefers DEME; only **static** walls can fall back to PyBullet. The
result records this choice. Use `--backend deme` to require GPU or
`--backend cpu` for an independent control. Solver failures never retry
on a different backend. Doctor checks module and driver presence, not
numerical stability.

For CUDA, use `uv sync` and `uv run --no-sync`, or the installed tool.
In a temporary `uv run --with` overlay DEME 3.2.0 can find its Python
module but miss its JIT kernel sources. A failed GPU run is not a CPU trial.

## Measured lots and wall calibration

Omit both files for the nominal model. The example CSVs below are **synthetic
test fixtures**, not measurements. Replace them with your own bench records.

```sh
uv run --no-sync bean-simulation calibrate examples/synthetic-wall.csv
uv run --no-sync bean-simulation run hopper.npz --lot examples/synthetic-lot.csv \
  --calibration examples/synthetic-wall.csv --seeds 8 9 --out runs/mixed
```

`--lot` resamples whole `length_mm,width_mm,thickness_mm,mass_g` rows with
replacement. Keep each bean's mass paired with its three measured spans.
The symmetric five-sphere cross must remain connected: length ≥ width ≥
thickness > 0, length < 3 × thickness. This model cannot reproduce a groove.
The largest sampled bean sets feed spacing. Reports store the input hash
and sampled rows in ID order; **sharing a result or replay shares these rows**.
Mass totals and the settling diagnostic use individual masses.

`--calibration` reads `slide_deg,drop_mm,rebound_mm` with separate rows
for steady, non-rolling slides and normal bounces. Use the actual wall
finish. Record the slope from horizontal at constant sliding speed, not
the breakaway angle. Measure vertical drop and first rebound of the center
of mass from the contact height; reject trials involving spin. The estimates
are median `tan(angle)` and median `sqrt(rebound/drop)`. The command reports
sample counts and a file hash. It does not fit rolling resistance, stiffness
or bean-to-bean contacts. Do not combine it with `mu` or `wall_restitution`
overrides. Keep a separate measured discharge and loose release trial for
validation; agreement on the calibration trials alone is not validation.

## Move the hardware

```sh
uv run --no-sync python examples/vibrating_chute.py
uv run --no-sync bean-simulation run chute.npz --study examples/vibration.json --out runs/tray
cad run --with "$PWD" examples/rotary_feeder.py
uv run --no-sync bean-simulation run rotary.npz --study examples/rotary.json --out runs/rotor
```

The last example uses [text-to-cad](https://github.com/earthtojake/text-to-cad).
Build geometry in the CAD environment, then run dynamics in the solver
environment. The illustrative meshes are independent of any device repository.
Read the [scene contract](skills/bean-simulation/references/cad.md) and
[study guide](skills/bean-simulation/references/studies.md).

## Compare and inspect

Use `uv run --no-sync bean-simulation compare runs/baseline/8 runs/candidate/8` for candidate minus
baseline first-crossing counts. Match seed, sensor disks, starting poses,
solver and timing. Each fresh directory contains `scene.npz`, `trace.npz`
and `result.json`. Sensor counts are independent, not a sum. A retained
centroid might have missed the disk, still be falling or be trapped.
The replay checks both archive hashes; its projections show commanded
motion and measured centroid paths, not contact forces.

`Study` accepts `count`, `seed`, `mu`, `backend`, `dt` (seconds),
`settle_ms`, `drive_ms`, `hold_ms` and `motion`. Static walls remain
fixed; moving walls are prescribed, not torque limited. Samples are 1 ms
apart. The settling warning uses an assumed 1 mm equivalent energy rise
during passive settling only; `null` means no such window.

## Optional Newton adapters

For Python 3.11+ device adapters, choose one extra:

- `uv sync --python 3.12 --extra xpbd` installs Newton and Warp for
  `bean_simulation.xpbd` bulk screening, without MuJoCo.
- `uv sync --python 3.12 --extra newton` includes XPBD **and** MuJoCo Warp
  for `bean_simulation.newton.Hinge` single-mesh contact controls.

Include `--extra deme` or `--extra cpu` in the same sync to keep those
solvers. `doctor` reports the two Newton capabilities separately. Both are
Python adapters, not CLI backends. Read the [evidence limits](skills/bean-simulation/references/evidence.md).

## Install the agent skill

From the target project root, use the installed CLI or run
`uvx --from /absolute/path/to/bean-simulation bean-simulation skill install .agents/skills`
to install the [MIT skill](skills/bean-simulation/SKILL.md). Cursor and the
[Grok Build Agents Window](https://docs.grok.com/build/agents-window/skills#skill-directories)
discover skills in `.agents/skills/`. The installer refuses to overwrite an existing skill.

## Provenance

Originally extracted by the copyright holder from the Doser BeanSim library
at revision `5061dcf1ecd790e7219b541d3e85d241dd6cef17`. This standalone
implementation is licensed under [MPL-2.0](LICENSE); prior distributions
keep their original terms. No device models or solver binaries are bundled.
