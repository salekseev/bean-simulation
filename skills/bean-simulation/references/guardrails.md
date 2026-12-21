<!-- SPDX-FileCopyrightText: 2026 Stas Alekseev -->
<!-- SPDX-License-Identifier: MIT -->
# Simulation guardrails and report shape

Agents are strong at structuring export scripts, running matched sweeps,
automating diagnostics and formatting comparisons, and weak at silently
inferring physical datums, contact parameters or spatial frames. Route those
weaknesses into explicit checks, controls, ledgers and reports.

## What agents must never infer silently

- **Bean dimensions, mass or friction:** never invent lot measurements,
  sliding angles or rebound heights; use nominal assumptions explicitly labelled
  as hypotheses until measured via `--lot` and `--calibration`.
- **Pivot coordinates, rotation axes or sign conventions:** derive pivots and
  motion directions from the CAD model's coordinate frame (`+Z` up, mm, right-hand
  rule about `+X` for `rpm`), never from visual impression.
- **Mesh units or print-pose orientation:** always export assembly-pose solids
  in mm; a ~1000× scale error (`tiny_walls`) or un-welded faces corrupts
  contacts silently if unchecked.
- **Motor torque limits, spring rates, vibration amplitude or coast-down:**
  prescribed `rpm` and `hz`/`amplitude_mm` are kinematic estimates until
  measured on hardware.
- **Contact or jam conclusions from 2D overlaps or single seeds:** a repeated
  seed fixes starting poses, not GPU contact ordering; single-seed counts cannot
  rank close CAD variants.

## Required mitigation rules

1. **Every physical number has a source:** CAD datum, bench CSV (`--lot` /
   `--calibration`), documented nominal hypothesis, or an explicit assumption
   named in the report.
2. **Never tune friction to pass a control:** if a planted jam or flow control
   disagrees with expectations, inspect placement, seat clearance, timestep,
   mesh resolution and contact law first.
3. **Always pair positive and negative controls** for new checks or jam
   detectors (e.g., a capped sensor vs an open annular rim; a compressed 2-bean
   arch vs a loose gap or orthogonal gravity pile).
4. **Check numerical health before interpreting flow:** discard or re-run at
   `dt = 12.5e-6` any run flagged `settling_suspect`, any large fill with
   per-bean kicks in `flow.settling_anomalies`, or any solver overflow.
5. **Fix the owning source:** fix CAD geometry in the CAD model, export bugs in
   the export script, and study parameters in the study JSON—never patch a
   `.npz` archive or `result.json` by hand.

## Study ledger checklist

Before presenting a design comparison, verify every row has a recorded source:

| Item | Required evidence |
|---|---|
| Scene identity | `scene_sha256`, CAD commit/revision, omitted parts or simplifications |
| Frame & units | mm, g, s, +Z up, XYZW; verified `inspect` bounds and `check --strict` |
| Moving-wall pose & sign | Pivot coordinates, positive direction verified in CAD snapshot / replay |
| Population & contact inputs | Nominal hypothesis vs measured `--lot` / `--calibration` CSV SHA-256 |
| Solver & numerical controls | Actual `backend`, `solver_version`, `dt`, `settle_ms`/`drive_ms`/`hold_ms`, seeds |
| Health & containment | `settling_gain_mm`, `settling_suspect`, `settling_anomalies` (large fills), `check_containment` |
| Visual confirmation | `replay.html` and/or `.usda` inspected for retained/late/pinched bean IDs |

## The report

Never simply state "the simulation passed" or "the hopper clears." End every
study with a compact, auditable summary:

```text
Question: Does widening the throat by 1.5 mm reduce late post-stop exits?
Scenes:
- baseline: runs/base (scene_sha256=<hash>, CAD rev <sha>)
- candidate: runs/cand (scene_sha256=<hash>, CAD rev <sha>)
Solver & settings: deme 3.2.0, dt=25e-6 s, seeds 8..11 (batched), settle=400 ms / drive=600 ms / hold=200 ms
Inputs:
- Measured: --lot beans.csv (sha256=...), --calibration wall.csv (sha256=...)
- Assumed: 100 Hz / [0, -0.1, 0.1] mm prescribed tray stroke, rigid clumps, Crr=0.05
Observations:
- release -> delivery (compare candidate - baseline across seeds 8..11): drive_exits +3, post_stop_exits -2, retained -1
- in_flight: 1 post-stop arrival was already in flight at stop; 0 unexplained deliveries
- settling_gain_mm <= 0.002 mm, settling_suspect=false, max_speed=1.1 m/s
Visual artifacts:
- Replay: runs/cand/8/replay.html (inspected retained ID 42)
- OpenUSD: runs/cand/8/replay.usda
Checks run / skipped:
- bean-simulation check --strict: passed on both scenes
- Timestep sensitivity at 12.5 us: skipped (pending finalist selection)
Next discriminating bench test:
- Run 10 weighed fills with high-speed video at the lip to measure actual post-stop trickle and tray coast-down.
```
