<!-- SPDX-License-Identifier: MPL-2.0 -->
# Bean Simulation

Study coffee bean flow through CAD geometry. The distribution is
`bean-simulation`; Python code continues to use `import beansim`.

The NumPy core builds five-sphere and mesh beans, places seeded fills and
measures first crossings and opposed loads. The nominal 10.5 × 7.5 × 5.5 mm,
0.15 g bean, friction and soft contact stiffness are hypotheses, not measurements.
Calibrate on your beans and wall material before using a result for design acceptance.
Coordinates are millimetres, grams, seconds, +Z up and XYZW rotations.

## First pour

From a checkout, in a fresh virtual environment (Linux, CPython 3.12 and
an NVIDIA driver supporting CUDA 12.8 for DEME):

```sh
python -m pip install '.[deme,cpu]'
beansim doctor
python examples/hopper.py
beansim inspect hopper.npz
beansim check hopper.npz --strict --json
beansim run hopper.npz --seeds 8 9 --out runs/baseline
beansim replay runs/baseline/8
```

Open the resulting HTML locally. Use `.[deme]` for GPU only, `.[cpu]` for
PyBullet (may require a C++ build), or `.` for analysis without dynamics.
Auto prefers DEME; only **static** walls can fall back to PyBullet. The
result records this choice. Use `--backend deme` to require GPU or
`--backend cpu` for an independent control. Solver failures never retry
on a different backend. Doctor checks module and driver presence, not
numerical stability.

## Move the hardware

```sh
python examples/vibrating_chute.py
beansim run chute.npz --study examples/vibration.json --out runs/tray
cad run --with "$PWD" examples/rotary_feeder.py
beansim run rotary.npz --study examples/rotary.json --out runs/rotor
```

The last example uses [text-to-cad](https://github.com/earthtojake/text-to-cad).
Build geometry in the CAD environment, then run dynamics in the solver
environment. The illustrative meshes are independent of any device repository.
Read the [scene contract](skills/bean-simulation/references/cad.md) and
[study guide](skills/bean-simulation/references/studies.md).

## Compare and inspect

Use `beansim compare runs/baseline/8 runs/candidate/8` for candidate minus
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

The CLI uses nominal clumps. For custom experiments see `beansim.mesh`,
`beansim.engine`, `beansim.flow` and `beansim.contacts`. The optional
`.[newton]` extra supplies `beansim.xpbd` (bulk screening) and
`beansim.newton.Hinge` (single-mesh contact control) for Python adapters,
not interchangeable CLI backends. Read the [evidence limits](skills/bean-simulation/references/evidence.md).

## Install the agent skill

`beansim skill install .agents/skills` copies the [MIT skill](skills/bean-simulation/SKILL.md)
into the selected project. For Cursor use `.cursor/skills` instead.
Installation is explicit and refuses to overwrite an existing skill.

## Provenance

Originally extracted by the copyright holder from the Doser BeanSim library
at revision `5061dcf1ecd790e7219b541d3e85d241dd6cef17`. This standalone
implementation is licensed under [MPL-2.0](LICENSE); prior distributions
keep their original terms. No device models or solver binaries are bundled.
