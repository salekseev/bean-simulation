---
name: bean-simulation
description: Investigate coffee bean flow through CAD hoppers, grinder inlets, rotary feeders and vibrating chutes. Use for bean retention, pinches, bridging, late discharge, matched variant studies, calibration, replay and OpenUSD/Omniverse 3D visual feedback. Use the cad skill to change physical parts.
license: MIT
metadata:
  repository: salekseev/bean-simulation
---

# Coffee flow from CAD

Bean Simulation studies granular coffee flow from CAD collision geometry using
GPU solvers (**DEME** by default for Hertz–Mindlin contact fidelity; **Newton
XPBD** for fast bulk screening), plus a NumPy-only core for scene auditing,
calibration, report comparison, HTML replay and OpenUSD (`.usda`) export.
Units are **mm, g, seconds, +Z up** and **XYZW** quaternions.

- **Geometry belongs to the CAD model.** Export collision walls, pivots and
  sensor disks from the assembly-pose CAD model into a `beansim-1` `.npz`
  archive. Never edit a scene archive by hand; fix the CAD or export script and
  regenerate.
- **Keep physical datums and acceptance rules in the consumer project.** Find
  the project's device adapter and checks first before writing a new runner.

## Start with the task

| Task | Start with | Reference |
|---|---|---|
| **Export collision meshes & sensors from CAD** | Export script beside the model using `bean_simulation.cad.mesh` and `Scene`, then `inspect` and `check --strict` | [CAD export](references/cad.md) |
| **Audit a scene before simulating** | `bean-simulation inspect scene.npz`, `check scene.npz --strict --json`, and `usd scene.npz` for 3D check | [CAD export](references/cad.md), [Visual feedback](references/visual-feedback.md) |
| **Run matched baseline vs candidate pours** | Paired seeds with `--backend deme --seeds ...` (batched on GPU), then `compare` | [Matched studies](references/studies.md) |
| **Screen large fills or geometry sweeps fast** | `--backend xpbd` (`[newton]` extra, `mu >= 0.225`), then confirm finalists with DEME | [Matched studies](references/studies.md) |
| **Use measured bean lots or bench friction/rebound** | `bean-simulation calibrate wall.csv`, then `--lot beans.csv --calibration wall.csv` | [Matched studies](references/studies.md#measured-lots-and-wall-calibration) |
| **Separate in-flight arrivals from post-stop leaks** | Upstream + downstream sensors, then `bean_simulation.flow.in_flight` | [Evidence & contacts](references/evidence.md) |
| **Diagnose pinches, wedges, multi-bean arches or energy spikes** | Device adapter with `contacts.opposed`, `contacts.bridges`, `contacts.pinch_events` and `flow.settling_anomalies` | [Evidence & contacts](references/evidence.md) |
| **Get a visual feedback loop & inspect in 2D / 3D / Omniverse** | `replay` (2-view HTML), `usd` (Z-up mm OpenUSD `.usda` + optional force-chain overlays), CAD snapshots | [Visual feedback](references/visual-feedback.md) |
| **Check a change & write the engineering report** | Change-to-check matrix, planted counterexamples, study ledger and report template | [Guardrails](references/guardrails.md) |

## Setup

Prefer `uv run --no-sync bean-simulation doctor` inside a synced project, or
install the CLI tool with GPU DEME (add `,newton` for `--backend xpbd` and the
MuJoCo coupon adapter):

```sh
uv tool install --python 3.12 'bean-simulation[deme]'
uv tool install --python 3.12 'bean-simulation[deme,newton]'
bean-simulation doctor
```

Use `bean_simulation` for Python imports. NumPy alone runs `doctor`, `inspect`,
`check`, `calibrate`, `compare`, `replay` and `usd`. Run DEME from the
installed tool or a synced project (avoid temporary `uv run --with` overlays,
which can miss DEME's JIT kernel sources).

## Workflow at a glance

```sh
# 1. Export collision scene from CAD and verify geometry
cad run --with bean-simulation export.py
bean-simulation inspect scene.npz
bean-simulation check scene.npz --strict --json
bean-simulation usd scene.npz                          # optional 3D geometry check

# 2. Run matched multi-seed pours (DEME batches --seeds on one GPU)
bean-simulation run base.npz --study study.json --seeds 8 9 10 11 --out runs/base
bean-simulation run cand.npz --study study.json --seeds 8 9 10 11 --out runs/cand

# 3. Compare, replay and export to OpenUSD for 3D visual feedback
bean-simulation compare runs/base/8 runs/cand/8
bean-simulation replay runs/cand/8
bean-simulation usd runs/cand/8 --stride 5
```

## Check each change

| Change | Check it with |
|---|---|
| **CAD part or export script** | Re-run export, `inspect`, `check --strict --json`, snapshot CAD section (`cad model snapshot`), and inspect `usd scene.npz` for missing surfaces, offset pivots or capped outlets. |
| **Study parameters, motion or timestep** | Run matched seed(s) against baseline; verify `settling_suspect` is `false`, inspect `flow.settling_anomalies` on large fills, and repeat questionable DEME runs at `dt = 12.5e-6` vs `25e-6`. |
| **Measured lot or wall calibration CSV** | Run `calibrate wall.csv` first; confirm no explicit `mu`/`wall_restitution` override; validate on separate discharge trials, not the calibration trials. |
| **Fast XPBD sweep (`--backend xpbd`)** | Confirm `mu >= 0.225`, repeat across seeds, and re-run finalists, suspected blockages, `retained`/`post_stop_exits` or bounce-sensitive cases on `--backend deme` before concluding (XPBD screening is inelastic and resting beans can creep after stop). |
| **Pinch, bridge or shape investigation** | Pair a planted positive control (compressed grain / 2-bean arch) with a loose negative control; compare grooved vs ellipsoid meshes before clumps; inspect 3D `usd` force-chain overlay. |

- `check` exits `1` on findings (`--strict` fails on warnings too) and `2` on
  unreadable/invalid invocations. A clean check is a guardrail, not proof of
  flow performance.
- Never use static walls to represent a moving mechanism, never tweak friction
  just to pass a control, and never rank designs from `settling_suspect` runs.
- **Do not oversubscribe one GPU with many separate DEME processes.** Prefer
  spatial batching (`--seeds` / `dynamics.deme_batch`) over parallel single-seed
  runs, check `nvidia-smi` before spawning concurrent GPU workers, and cap
  separate concurrent processes (e.g. via `BEANSIM_GPU_SLOTS=N` or CUDA MPS).
- If CUDA is unavailable, run the scene checks, calibration/comparison/replay
  checks and name every skipped solver run explicitly.

## Show the simulation (visual feedback loop)

Always close the loop visually after exporting geometry or completing a pour—do
not rely on aggregate counts alone:

1. **Inspect geometry before pouring:** use the `cad` skill (`cad model snapshot`
   with `--display xray` or a section clip) or `bean-simulation usd scene.npz`
   to confirm pivots, feed clearance and uncapped outlets.
2. **Inspect flow after pouring:** run `bean-simulation replay RUN` for fast
   2-view scrubbing (`X/Z` + `Y/Z`, selected bean path, sensor crossings) and
   `bean-simulation usd RUN --stride 5` for true 3D inspection (section planes,
   X-ray walls, prim picking and optional `/World/Contacts/ForceChains` overlays
   in Omniverse Realtime Viewer `ovrtx`, `usdview` or Blender).
3. **Present to the person:** open `replay.html` or diagnostic plots in the
   app's preview pane when available, or link the absolute paths to `result.json`,
   `replay.html` and `replay.usda`. Never treat 2D projected overlaps as proof
   of contact. See [Visual feedback](references/visual-feedback.md).

## Report

Finish every study with the structured summary in
[Guardrails](references/guardrails.md#the-report): the engineering question,
scene and trace SHA-256 hashes, actual solver/version, assumed vs measured
inputs, seeds, timestep, phase windows, crossings/retention/anomalies, checks
run and skipped, links to result folders and replays, and the next
discriminating bench test—not a claim of physical acceptance.
