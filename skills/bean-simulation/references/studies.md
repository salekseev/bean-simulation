<!-- SPDX-License-Identifier: MIT -->
# Matched studies

Install `bean-simulation[deme]` from PyPI with Python 3.12 on Linux with a
CUDA 12.8 capable driver (add `,newton` for `--backend xpbd` screening and the
MuJoCo coupon adapter). In a consumer project use its locked dependencies
instead. The commands below assume a synced project; with `uv tool install`,
drop the `uv run --no-sync` prefix. NumPy alone supports checking, calibration,
report comparison, replay and OpenUSD export.
`doctor` detects availability, not numerical health. Use `[newton]` for fast
GPU bulk screening (`--backend xpbd`, requiring `mu >= 0.225`), `bean_simulation.xpbd`
and the MuJoCo coupon adapter (`bean_simulation.newton`). XPBD pours run
inelastic contacts (`wall_restitution` is preserved in `result.json` for DEME
confirmation) and resting beans can creep slowly after motion stops, so always
confirm finalists, `post_stop_exits`, `retained` and bounce-sensitive outcomes
on `--backend deme`. `--backend auto` always
selects DEME and never silently substitutes XPBD. Multiple `--seeds` on DEME
batch spatially on one GPU while writing separate per-seed folders.

## Measured lots and wall calibration

If supplied, give both variants the same `--lot beans.csv` (one bean per
`length_mm,width_mm,thickness_mm,mass_g` row) and `--calibration wall.csv`
(`slide_deg,drop_mm,rebound_mm`). Run `uv run --no-sync bean-simulation
calibrate wall.csv` first. Use constant-speed non-rolling slides and separate
normal bounce trials, not angle of repose. Do not mix explicit `mu` or
`wall_restitution` with a calibration file. Do not invent missing measurements.
Results embed sampled rows; obtain permission before sharing them.

## Study JSON and escalation (XPBD → DEME)

Use a JSON study, for example
`{"count":12,"settle_ms":100,"drive_ms":300,"hold_ms":200,"motion":{"wheel":{"rpm":20}}}`.
An empty motion map is a gravity pour. A wall can instead take
`{"hz":100,"amplitude_mm":[0,-0.1,0.1]}` for whole cycles of prescribed
translation. Both commands are estimates until measured.

```sh
# Fast bulk screening across candidates with Newton XPBD ([newton] extra, mu >= 0.225)
uv run --no-sync bean-simulation run cand.npz --study bulk.json --backend xpbd --seeds 8 9 --out runs/screen

# Confirm finalists with DEME (multiple --seeds batch spatially on one GPU)
uv run --no-sync bean-simulation run base.npz --study study.json --backend deme --seeds 8 9 10 11 --out runs/base
uv run --no-sync bean-simulation run cand.npz --study study.json --backend deme --seeds 8 9 10 11 --out runs/cand
uv run --no-sync bean-simulation compare runs/base/8 runs/cand/8
uv run --no-sync bean-simulation replay runs/cand/8
uv run --no-sync bean-simulation usd runs/cand/8 --stride 5
```

`usd` writes a Z-up, millimetre-scale OpenUSD (`.usda`) stage with
`PointInstancer` beans and time-sampled walls for 3D section planes, X-ray
inspection and picking in Omniverse Realtime Viewer (`ovrtx`), `usdview` or
Blender, without adding USD runtime dependencies.

Read `result.json` rather than parsing solver logs. Compare each seed
separately; keep the starting poses, sensors, solver and all non-design
parameters fixed. A repeated seed fixes placement, not GPU ordering. Repeat
questionable DEME runs at 25 and 12.5 microseconds (`dt` in seconds).
Never rank designs from runs flagged `settling_suspect`.

## GPU batching and concurrency

Single small pours (tens to hundreds of beans) leave a modern GPU largely idle
and become launch- and sync-bound when many separate processes share one device.

- **Batch seeds in one solver first:** pass all seeds to one `bean-simulation
  run --seeds ...` (`dynamics.deme_batch`) call instead of spawning parallel
  single-seed DEME processes.
- **Screen wide sweeps on `--backend xpbd`**, then confirm finalists with
  batched DEME.
- **Cap separate concurrent GPU processes:** check `nvidia-smi` before launching
  parallel GPU workers. Without CUDA MPS, keep separate DEME processes to 1–2;
  with CUDA MPS, 2–4 is typically the sweet spot because each DEME process spins
  two busy host threads (`dT` and `kT`). On Linux, set `BEANSIM_GPU_SLOTS=N` to
  enforce an OS-level `flock` slot cap across `bean-simulation` processes.
